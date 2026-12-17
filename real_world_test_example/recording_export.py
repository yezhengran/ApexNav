"""Offline RGB-D preview export; never opens devices, ROS or cloud services.

Metric depth and camera calibration remain in the original NPZ frames. The MP4
is a timestamp-based 5 Hz preview, not a claim of recording every camera frame.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess

import numpy as np


def frame_index(source):
    files = sorted((source/'frames').glob('*.npz'),key=lambda p: int(p.stem))
    if not files or len(files) > 19000:
        raise ValueError('Expected 1..19000 saved RGB-D frames')
    rows, session, shape = [], None, None
    for path in files:
        with np.load(path, allow_pickle=False) as f:
            rgb, depth = f['rgb'], f['depth']
            stamps = [float(f[k]) for k in ('rgb_stamp', 'depth_stamp')]
            current_session = str(f['session_id'])
            if (rgb.dtype != np.uint8 or rgb.ndim != 3 or rgb.shape[2] != 3
                    or depth.shape != rgb.shape[:2] or depth.dtype.kind != 'f'
                    or not all(math.isfinite(t) and t > 0 for t in stamps)
                    or abs(stamps[0]-stamps[1]) > .04
                    or not np.all(np.isfinite(f['intrinsic']))):
                raise ValueError(f'Invalid RGB-D frame: {path.name}')
            if session is not None and (current_session != session or rgb.shape != shape
                    or stamps[0] <= rows[-1]['rgb_stamp']
                    or stamps[1] <= rows[-1]['depth_stamp']):
                raise ValueError('Session/shape changed or frame time did not increase')
            session, shape = current_session, rgb.shape
            rows.append(dict(file=str(path.relative_to(source)), rgb_stamp=stamps[0],
                depth_stamp=stamps[1], frame_number=int(f['frame_number']),
                sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
    return rows, shape, session


def timeline(stamps, fps=5., max_hold=.6):
    stamps = np.asarray(stamps, dtype=float)
    if (not 0 < fps <= 30 or max_hold <= 0 or stamps.ndim != 1 or not len(stamps)
            or not np.isfinite(stamps).all() or (np.diff(stamps) <= 0).any()
            or stamps[-1]-stamps[0] > 1800):
        raise ValueError('Invalid or unbounded video time base')
    relative = stamps-stamps[0]
    times = np.arange(int(math.ceil(relative[-1]*fps))+1)/fps
    indices = np.searchsorted(relative, times, side='right')-1
    indices[times-relative[indices] > max_hold] = -1
    return times, indices


def export_video(source, output, ffmpeg='ffmpeg', fps=5., depth_max_m=5.):
    import cv2
    if not math.isfinite(depth_max_m) or depth_max_m <= 0:
        raise ValueError('Invalid depth display range')
    rows, shape, session = frame_index(source)
    times, indices = timeline([r['rgb_stamp'] for r in rows], fps)
    executable = shutil.which(ffmpeg)
    if not executable:
        raise ValueError('ffmpeg unavailable; pass --ffmpeg /absolute/path/to/ffmpeg')
    h, w = shape[:2]
    if h % 2 or w % 2:
        raise ValueError('H.264 preview requires even image dimensions')
    output.mkdir(parents=True, exist_ok=False)
    report = dict(completed=False, source=str(source.resolve()), session_id=session,
        raw_depth_units='metres', raw_frames_retained=True, source_frames=rows,
        fps=fps, depth_display_range_m=[0, depth_max_m], start_rgb_stamp=rows[0]['rgb_stamp'],
        video_duration_s=len(times)/fps, missing_video_frames=int((indices < 0).sum()),
        video_frame_to_source_index=indices.tolist(), max_hold_s=.6,
        opens_device=False, cloud_api_calls=0)
    error = None
    try:
        with (output/'ffmpeg.log').open('w') as log:
            process = subprocess.Popen([executable, '-nostdin', '-hide_banner', '-loglevel', 'warning',
                '-f', 'rawvideo', '-pixel_format', 'rgb24', '-video_size', f'{2*w}x{h}',
                '-framerate', str(fps), '-i', 'pipe:0', '-an', '-c:v', 'libx264',
                '-preset', 'fast', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart',
                str(output/'rgbd.mp4')], stdin=subprocess.PIPE, stdout=log, stderr=log)
            last, rgb, coloured = None, None, None
            try:
                for t, index in zip(times, indices):
                    canvas = np.zeros((h, 2*w, 3), np.uint8)
                    if index >= 0:
                        if index != last:
                            with np.load(source/rows[index]['file'], allow_pickle=False) as f:
                                rgb, depth = f['rgb'], f['depth']
                            valid = np.isfinite(depth) & (depth > 0)
                            scaled = np.zeros(depth.shape, np.uint8)
                            scaled[valid] = (np.clip(depth[valid]/depth_max_m, 0, 1)*255).astype(np.uint8)
                            coloured = cv2.cvtColor(cv2.applyColorMap(scaled, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
                            coloured[~valid] = 0
                            last = index
                        canvas[:, :w], canvas[:, w:] = rgb, coloured
                    labels = [(f'RGB | t={t:.2f}s', (8, 24)),
                              (f'Depth 0-{depth_max_m:g}m | black=invalid', (w+8, 24))]
                    if index < 0:
                        labels.append(('MISSING FRAME (>0.6s gap)', (20, h//2)))
                    for label, pos in labels:
                        cv2.putText(canvas, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .5, (0,0,0), 3)
                        cv2.putText(canvas, label, pos, cv2.FONT_HERSHEY_SIMPLEX, .5, (255,255,255), 1)
                    process.stdin.write(canvas.tobytes())
                process.stdin.close()
                if process.wait(timeout=60) != 0:
                    raise RuntimeError('Video encoding failed; see ffmpeg.log')
            finally:
                if process.poll() is None:
                    process.kill(); process.wait()
        report['completed'] = True
    except BaseException as exc:
        error = f'{type(exc).__name__}: {exc}'
        raise
    finally:
        report['error'] = error
        (output/'video-manifest.json').write_text(json.dumps(report, indent=2)+'\n')
    return report


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--source', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--ffmpeg', default='ffmpeg')
    args = p.parse_args(argv)
    report = export_video(args.source, args.output, args.ffmpeg)
    print(json.dumps({k: report[k] for k in ('completed','video_duration_s','missing_video_frames')}))
    return 0


if __name__ == '__main__': raise SystemExit(main())
