"""Pure perception/geometry for real targets; no Habitat transforms or motion IO."""
from dataclasses import dataclass
import math

import numpy as np
from PIL import Image, ImageDraw

from vlm.real_world_target import target_text, detector_text


@dataclass(frozen=True)
class SearchTarget:
    description: str
    detector_query: str

    def __post_init__(self):
        object.__setattr__(self, 'description', target_text(self.description))
        object.__setattr__(self, 'detector_query', detector_text(self.detector_query))

    @classmethod
    def resolve(cls, description, reviewer, query=None):
        description = target_text(description)
        if query is None:
            query = reviewer.resolve_target(description)['answer']['detector_text']
        return cls(description, query)


def evidence_images(rgb, box):
    """Keep context for relational descriptions; explicitly mark the same object."""
    image = Image.fromarray(rgb)
    crop = image.crop(box)
    crop.thumbnail((256, 256))
    scene = image.copy()
    ImageDraw.Draw(scene).rectangle(box, outline=(255, 0, 255), width=max(2, rgb.shape[1] // 160))
    scene.thumbnail((256, 256))
    return [np.asarray(crop), np.asarray(scene)]


class TargetPerception:
    def __init__(self, target, detector, segmentor, reviewer, max_candidates=3):
        if type(max_candidates) is not int or not 1 <= max_candidates <= 10:
            raise ValueError('max_candidates must be in [1,10]')
        self.target, self.detector, self.segmentor, self.reviewer = target, detector, segmentor, reviewer
        self.max_candidates = max_candidates

    def detect(self, rgb):
        if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
            raise ValueError('Expected uint8 RGB image')
        proposals = self.detector.predict(rgb, caption=self.target.detector_query + '.',
                                          box_threshold=0.4, text_threshold=0.25)
        if not len(proposals.boxes) == len(proposals.logits) == len(proposals.phrases):
            raise ValueError('Inconsistent detector arrays')
        height, width = rgb.shape[:2]
        matches, audit = [], []
        candidates = sorted(range(len(proposals.logits)), key=lambda i: -float(proposals.logits[i]))
        for index in candidates[:self.max_candidates]:
            score = float(proposals.logits[index])
            raw = np.asarray(proposals.boxes[index], dtype=float)
            if raw.shape != (4,) or not np.isfinite(raw).all() or not math.isfinite(score) or not 0 <= score <= 1:
                raise ValueError('Invalid detector box/score')
            if score < 0.4:
                continue
            # GroundingDINO returns token phrases, not necessarily the complete
            # query. Do not drop a valid chair box just because the query is longer.
            x1, y1, x2, y2 = np.clip(raw, 0, 1) * [width, height, width, height]
            box = (int(x1), int(y1), min(width, math.ceil(x2)), min(height, math.ceil(y2)))
            if box[2] <= box[0] or box[3] <= box[1]:
                continue
            evidence = evidence_images(rgb, box)
            reply = self.reviewer.review_images(evidence, self.target.description)
            answer = reply['answer']
            confidence = answer['target_confidence']
            if type(confidence) not in (float, int) or not math.isfinite(confidence) or not 0 <= confidence <= 1:
                raise ValueError('Invalid full-description confidence')
            audit.append({'box': box, 'detector_score': score,
                          'detector_phrase': str(proposals.phrases[index]), 'review': reply})
            # A high relative score never releases an uncertain/rejected object.
            if (reply['decision'] != 'confirmed' or answer['decision'] != 'confirmed'
                    or answer['quality'] != 'adequate'):
                continue
            mask = np.asarray(self.segmentor.segment_bbox(rgb, list(box)))
            if mask.shape != (height, width):
                raise ValueError('SAM mask must align with the original RGB image')
            mask = mask.astype(bool)
            # Restrict the segmentation to the verified candidate box.
            clipped = np.zeros_like(mask)
            clipped[box[1]:box[3], box[0]:box[2]] = mask[box[1]:box[3], box[0]:box[2]]
            if clipped.any():
                matches.append({'mask': clipped, 'confidence': min(score, confidence), 'box': box})
        return matches, audit


def depth_metres(depth, encoding):
    if encoding == '16UC1' and depth.dtype == np.uint16:
        return depth.astype(np.float32) * 0.001
    if encoding == '32FC1' and depth.dtype == np.float32:
        return depth.copy()
    raise ValueError('Aligned depth must be 16UC1 millimetres or 32FC1 metres')


def rectify_rgbd(rgb, depth, intrinsic, distortion):
    """Use one pinhole geometry for detector masks and the existing depth mapper."""
    k = np.asarray(intrinsic, dtype=float).reshape(3, 3)
    d = np.asarray(distortion, dtype=float)
    if (rgb.shape[:2] != depth.shape or d.ndim != 1 or len(d) not in (0, 4, 5, 8, 12, 14)
            or not np.isfinite(d).all()):
        raise ValueError('Invalid aligned RGB-D distortion calibration')
    if not np.any(d):
        return rgb, depth
    import cv2
    height, width = depth.shape
    mx, my = cv2.initUndistortRectifyMap(k, d, None, k, (width, height), cv2.CV_32FC1)
    return (cv2.remap(rgb, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT),
            cv2.remap(depth, mx, my, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT))


def quaternion_matrix(quaternion):
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q) - 1) > 1e-3:
        raise ValueError('Invalid calibrated camera rotation quaternion')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def mask_points(depth, mask, intrinsic, rotation, translation, distortion=()):
    k = np.asarray(intrinsic, dtype=float).reshape(3, 3)
    t = np.asarray(translation, dtype=float)
    r = np.asarray(rotation, dtype=float)
    if (mask.shape != depth.shape or not np.isfinite(k).all() or k[0, 0] <= 0 or k[1, 1] <= 0
            or not np.allclose(k[2], [0, 0, 1]) or k[0, 1] != 0 or k[1, 0] != 0
            or t.shape != (3,) or r.shape != (3, 3) or not np.isfinite(t).all()
            or not np.isfinite(r).all() or not np.allclose(r.T @ r, np.eye(3), atol=1e-4)
            or not np.isclose(np.linalg.det(r), 1, atol=1e-4)):
        raise ValueError('Invalid RGB-D alignment, intrinsics or camera transform')
    valid = mask & np.isfinite(depth) & (depth >= 0.15) & (depth <= 4.9)
    ys, xs = np.nonzero(valid)
    stride = max(1, math.ceil(len(xs) / 4000))
    xs, ys = xs[::stride], ys[::stride]
    z = depth[ys, xs]
    pixels = np.column_stack((xs, ys)).astype(float)
    if len(distortion) and np.any(distortion):
        import cv2
        rays = cv2.undistortPoints(pixels.reshape(-1, 1, 2), k, np.asarray(distortion)).reshape(-1, 2) if len(xs) else pixels
    else:
        rays = (pixels - k[:2, 2]) / [k[0, 0], k[1, 1]]
    camera = np.column_stack((rays[:, 0] * z, rays[:, 1] * z, z))
    return (camera @ r.T + t).astype(np.float32)
