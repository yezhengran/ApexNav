"""Physical RGB-D adapter for the SAME Q8-C2 reviewer used by ObjectNav.

No ROS, Habitat, network or motion at import time. Mapper IDs, not image-space
matching, own objects. Observations are metres and explicit optical-to-world TF.
"""
from dataclasses import dataclass
import ast
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from PIL import Image, ImageDraw

from vlm.active_view import crop_target
from vlm.crop_pose_review import CropPoseTargetReviewer
from vlm.framing_review import framing_distance
from .target_perception import SearchTarget, mask_points


ALIASES = {'椅子': 'chair', '沙发': 'couch', '床': 'bed', '电视': 'tv',
           '马桶': 'toilet', '盆栽': 'potted plant', 'plant': 'potted plant',
           'sofa': 'couch', 'television': 'tv'}


def target_policy(description, query, category=None, threshold=None):
    target = SearchTarget(description, query)
    values, alternatives, rooms = {}, {}, {}
    source = Path(__file__).resolve().parents[1] / 'llm/answers/llm_answer_hm3d.txt'
    for line in source.read_text().splitlines():
        key, value = line.split(':', 1)
        record = ast.literal_eval(value)
        values[key] = float(record[-2])
        alternatives[key] = record[:-2]
        rooms[key] = record[-1]
    noun = ALIASES.get(target.description.lower(), target.description.lower())
    if category is None and noun in values:
        category = noun
    if category is not None and category not in values:
        raise ValueError('Unknown reference category')
    fusion = values.get(category, .5) if threshold is None else threshold
    if type(fusion) not in (int, float) or not math.isfinite(fusion) or not 0 < fusion <= 1:
        raise ValueError('Fusion threshold must be in (0,1]')
    # Exact nouns preserve the six-class prompt and plant decision policy.
    # Descriptions retain ALL constraints, never collapse to the detector noun.
    room = rooms.get(category, 'everywhere')
    noun_query = category if noun == category else target.detector_query
    scene_prompt = (f'Seems like there is a {room} or a {noun_query} ahead?' if room != 'everywhere'
                    else f'Seems like there is a {noun_query} ahead?')
    return dict(target=target, category=category, threshold=float(fusion), scene_prompt=scene_prompt,
                review_label=category if noun == category else target.description,
                description_mode=noun != category, distractors=alternatives.get(category, []))


@dataclass
class WorldFrame:
    rgb: np.ndarray
    depth: np.ndarray
    intrinsic: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray
    base_pose: np.ndarray  # world x/y/yaw from environmental localization
    stamp: float

    def validate(self):
        if self.rgb.dtype != np.uint8 or self.rgb.ndim != 3 or self.rgb.shape[2] != 3:
            raise ValueError('Expected RGB8')
        if (self.depth.shape != self.rgb.shape[:2] or self.depth.dtype != np.float32 or
                np.asarray(self.base_pose).shape != (3,) or not np.isfinite(self.base_pose).all() or
                not math.isfinite(self.stamp) or self.stamp <= 0):
            raise ValueError('Invalid metric depth, localization or capture time')
        mask_points(self.depth, np.zeros(self.depth.shape, bool), self.intrinsic,
                    self.rotation, self.translation)
        k = np.asarray(self.intrinsic).reshape(3, 3)
        if not (0 < k[0, 2] < self.rgb.shape[1] and 0 < k[1, 2] < self.rgb.shape[0]):
            raise ValueError('Principal point outside image')
        return self


def proposals(rgb, query, detector, segmentor, distractors=()):
    """Publish detections BEFORE Qwen; original detector score feeds fusion."""
    if distractors:
        groups = [proposals(rgb, term, detector, segmentor) for term in (query, *distractors)]
        return ([m for masks, _, _ in groups for m in masks],
                [s for _, scores, _ in groups for s in scores],
                [i for i, (_, scores, _) in enumerate(groups) for _ in scores])
    result = detector.predict(rgb, caption=query+'.', box_threshold=.4, text_threshold=.25)
    if not len(result.boxes) == len(result.logits) == len(result.phrases):
        raise ValueError('Inconsistent detector arrays')
    masks, scores = [], []
    h, w = rgb.shape[:2]
    for raw, score in zip(result.boxes, result.logits):
        raw, score = np.asarray(raw), float(score)
        if raw.shape != (4,) or not np.isfinite(raw).all() or not math.isfinite(score) or not 0 <= score <= 1:
            raise ValueError('Invalid detector proposal')
        if score < .4:
            continue
        x0, y0, x1, y1 = np.clip(raw, 0, 1) * [w, h, w, h]
        box = [int(x0), int(y0), min(w, math.ceil(x1)), min(h, math.ceil(y1))]
        if box[0] >= box[2] or box[1] >= box[3]:
            continue
        mask = np.asarray(segmentor.segment_bbox(rgb, box), dtype=bool)
        if mask.shape != (h, w):
            raise ValueError('Unaligned SAM mask')
        clipped = np.zeros_like(mask)
        clipped[box[1]:box[3], box[0]:box[2]] = mask[box[1]:box[3], box[0]:box[2]]
        masks.append(clipped); scores.append(score)
    return masks, scores, [0]*len(scores)


def context_card(rgb, mask):
    """One evidence view: crop above, same capture's marked scene below."""
    value = crop_target(rgb, mask)
    if value is None:
        raise ValueError('Missing crop')
    crop = Image.fromarray(value[0]); crop.thumbnail((256, 128))
    scene = Image.fromarray(rgb)
    y, x = np.where(mask)
    ImageDraw.Draw(scene).rectangle((int(x.min()), int(y.min()), int(x.max()), int(y.max())),
                                   outline=(255, 0, 255), width=max(2, rgb.shape[1]//160))
    scene.thumbnail((256, 128))
    card = Image.new('RGB', (256, 256))
    card.paste(crop, ((256-crop.width)//2, (128-crop.height)//2))
    card.paste(scene, ((256-scene.width)//2, 128+(128-scene.height)//2))
    return np.asarray(card)


class WorldTargetReviewer(CropPoseTargetReviewer):
    def __init__(self, policy, backend, directory, token):
        cfg = SimpleNamespace(mode='selected_review', physical_review=True,
            fused_review=True, confidence_review=True, framing_review=True,
            annular_review=True, choice_review=True, choice_no_frontier=True,
            crop_pose_fallback=True, crop_pose_single_view=True, backend='qwen',
            stop_review=False, itm_confirm_threshold=.65, itm_reject_threshold=.2,
            max_inspection_steps=48, max_stationary_steps=24)
        sensor = SimpleNamespace(normalize_depth=False, min_depth=.15, max_depth=4.9)
        super().__init__(cfg, sensor, policy['review_label'], backend, directory, 1, episode_token=token)
        self.policy = policy
        self.last_association = -1
        self.detector_threshold = policy['threshold']
        self.frame = None

    def observe_frame(self, frame, masks, scores, labels, step, action=None):
        frame.validate()
        if (type(step) is not int or step < 0 or step <= self.last_association or
                not len(masks) == len(scores) == len(labels) or
                (self.frame is not None and frame.stamp <= self.frame.stamp)):
            raise ValueError('Invalid observation sequence')
        previous = self.pose
        self.frame, self.step, self.pose = frame, step, list(map(float, frame.base_pose))
        self.camera_height = float(frame.translation[2])
        forward = np.asarray(frame.rotation)[:, 2]
        self.pitch = math.atan2(float(forward[2]), float(np.linalg.norm(forward[:2])))
        rows = []
        for i, (mask, score, label) in enumerate(zip(masks, scores, labels)):
            mask = np.asarray(mask, bool)
            if (mask.shape != frame.depth.shape or not math.isfinite(float(score)) or not 0 <= score <= 1
                    or type(label) is not int or not 0 <= label <= len(self.policy['distractors'])):
                raise ValueError('Invalid physical evidence')
            crop = crop_target(frame.rgb, mask)
            if crop is None:
                rows.append(None); continue
            points = mask_points(frame.depth, mask, frame.intrinsic, frame.rotation, frame.translation)
            center = np.median(points[:, :2], axis=0) if len(points) >= 16 else None
            v, u = np.where(mask)
            thumb = Image.fromarray(crop[0]); thumb.thumbnail((256, 256))
            rows.append(dict(center=center, crop=np.asarray(thumb), score=float(score), label=label,
                step=step, pose=list(self.pose), key=(step, i), pixels=crop[1], complete=crop[2],
                short_side=int(min(u.max()-u.min()+1, v.max()-v.min()+1)),
                mask_bits=np.packbits(mask), mask_shape=mask.shape))
        self.current = [row for row in rows if row is not None]
        self.pending[step] = dict(rows=rows, rgb=frame.rgb.copy(), depth=frame.depth.copy(),
            pitch=self.pitch, camera_height=self.camera_height, intrinsic=np.asarray(frame.intrinsic).copy(),
            camera_rotation=np.asarray(frame.rotation).copy(), camera_translation=np.asarray(frame.translation).copy(),
            capture_stamp=frame.stamp)
        while len(self.pending) > self.MAX_PENDING:
            expired, _ = self.pending.popitem(last=False)
            self.event('association_missing', observation=expired, reason='pending_window_exceeded')
        return self._advance_inspection(previous, action) if previous is not None else None

    def _source_metadata(self, packet):
        return {key: packet[key] for key in ('camera_height', 'intrinsic', 'camera_rotation',
                                             'camera_translation', 'capture_stamp')}

    def finish_inspection(self, reachable=True, initial_unavailable=False):
        if reachable and self.active is not None:
            forward = np.asarray(self.frame.rotation)[:2, 2]
            delta = self.active['center']-np.asarray(self.frame.translation)[:2]
            yaw_error = math.atan2(forward[0]*delta[1]-forward[1]*delta[0], float(forward@delta))
            if abs(yaw_error) > math.radians(18)+1e-5:
                raise RuntimeError('Physical camera is not facing the inspection target')
        return super().finish_inspection(reachable, initial_unavailable)

    def _load(self, row, candidate_id=None):
        chosen = super()._load(row, candidate_id)  # Same strict lineage checks.
        if self.policy['description_mode']:
            with np.load(chosen['source_file'], allow_pickle=False) as packet:
                shape = tuple(packet['mask_shape'])
                mask = np.unpackbits(packet['mask_bits'])[:math.prod(shape)].reshape(shape).astype(bool)
                chosen['crop'] = context_card(packet['rgb'], mask)
        return chosen

    def source_envelope(self, packet):
        shape = tuple(packet['mask_shape'])
        mask = np.unpackbits(packet['mask_bits'])[:math.prod(shape)].reshape(shape).astype(bool)
        points = mask_points(packet['depth'], mask, packet['intrinsic'],
                             packet['camera_rotation'], packet['camera_translation'])
        box = np.asarray(packet['bounds'])
        points = points[np.all((points[:, :2] >= box[:2]-.20) & (points[:, :2] <= box[2:]+.20), axis=1)]
        if len(points) < 64:
            return None
        low, high = np.percentile(points, [5, 95], axis=0)
        return dict(low=low.tolist(), high=high.tolist(), points=len(points),
                    border_clipped=bool(mask[:3].any() or mask[-3:].any() or mask[:, :3].any() or mask[:, -3:].any()))

    def inspection_distance(self, extent, envelope, shape):
        # Use the limiting actual horizontal/vertical pinhole FOV, including
        # principal-point offset. Avoid Habitat's square-pixel assumption.
        k = np.asarray(self.frame.intrinsic).reshape(3, 3)
        h, w = shape
        half_h = math.atan(min(k[0, 2], w-k[0, 2])/k[0, 0])
        half_v = math.atan(min(k[1, 2], h-k[1, 2])/k[1, 1])
        equivalent = min(half_h, math.atan(w/h*math.tan(half_v)))
        hfov = math.degrees(2*equivalent)
        result = framing_distance(extent, envelope, self.camera_height, self.pitch, hfov, shape)
        # Search distances are base-centred; offset margin covers the camera
        # translation during any base heading along the observation arc.
        offset = float(np.linalg.norm(np.asarray(self.frame.translation)[:2]-np.asarray(self.pose)[:2]))
        result['radius'] += offset
        result['minimum_radius'] += offset
        result['max_radius'] = min(4.5, result['max_radius']+offset)
        result['feasible'] = bool(result['feasible'] and result['radius'] <= 4.5)
        result['camera_offset_margin'] = offset
        return result
