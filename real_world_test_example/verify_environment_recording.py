"""Offline independent depth registration of a saved experiment; no devices.

Uses only depth, intrinsics and mounting orientation. No CAN or laser priors.
Run in the existing container's Open3D environment after the robot stops.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np


def verify(directory, mount_path):
    import open3d as o3d
    from scipy.spatial.transform import Rotation
    mount = json.loads(mount_path.read_text())
    level = Rotation.from_quat(mount['quaternion_xyzw']).as_matrix()
    files = sorted((directory/'frames').glob('*.npz'))
    if not 5 <= len(files) <= 400:
        raise ValueError('Expected bounded saved RGB-D frames')
    report = dict(completed=False, source='rgbd', uses_can_prior=False, uses_laser_prior=False,
        starts_motion=False, frames=len(files), pairs=[], mount_sha256=hashlib.sha256(mount_path.read_bytes()).hexdigest(),
        camera_translation_calibrated=False)

    def cloud(path):
        with np.load(path, allow_pickle=False) as a:
            depth = a['depth'].astype(np.float32); k = a['intrinsic'].reshape(3, 3)
            stamp = float(a['depth_stamp'])
        depth[(depth<.3)|(depth>4.5)|~np.isfinite(depth)] = 0
        h, w = depth.shape
        intrinsic = o3d.camera.PinholeCameraIntrinsic(w, h, k[0, 0], k[1, 1], k[0, 2], k[1, 2])
        c = o3d.geometry.PointCloud.create_from_depth_image(o3d.geometry.Image(depth), intrinsic,
            depth_scale=1, depth_trunc=4.5, stride=2).voxel_down_sample(.025)
        if len(c.points) < 500: raise ValueError('Insufficient depth geometry')
        c.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=.09, max_nn=25))
        return c, stamp

    def fit(source, target, initial=None):
        t = np.eye(4) if initial is None else initial
        for distance in (.2, .10, .05):
            result = o3d.pipelines.registration.registration_icp(source, target, distance, t,
                o3d.pipelines.registration.TransformationEstimationPointToPlane(
                    o3d.pipelines.registration.HuberLoss(.015)),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=35))
            t = result.transformation.copy()
        if result.fitness < .55 or result.inlier_rmse > .04:
            raise ValueError('Depth overlap/residual gate failed')
        return t, dict(fitness=result.fitness, rmse_m=result.inlier_rmse)

    def pair(current, previous):
        t, quality = fit(current, previous)
        reverse, rq = fit(previous, current, np.linalg.inv(t))
        closure = t@reverse
        closure_m = float(np.linalg.norm(closure[:3, 3]))
        closure_deg = math.degrees(float(np.linalg.norm(Rotation.from_matrix(closure[:3, :3]).as_rotvec())))
        if closure_m > .015 or closure_deg > .5:
            raise ValueError('Depth forward/reverse closure failed')
        return t, dict(forward=quality, reverse=rq, closure_m=closure_m, closure_deg=closure_deg)

    first, first_stamp = cloud(files[0]); previous, stamp = first, first_stamp
    world = np.eye(4); yaw = previous_yaw = 0.
    try:
        for i, path in enumerate(files[1:], 1):
            current, current_stamp = cloud(path)
            if not 0 < current_stamp-stamp <= .6:
                raise ValueError('Depth frame gap')
            delta, quality = pair(current, previous)
            if (np.linalg.norm(delta[:3, 3]) > .2
                    or np.linalg.norm(Rotation.from_matrix(delta[:3, :3]).as_rotvec()) > math.radians(15)):
                raise ValueError('Depth increment exceeds bounded motion')
            world = world@delta
            rotation = level@world[:3, :3]@level.T
            wrapped = math.atan2(rotation[1, 0], rotation[0, 0])
            yaw += math.atan2(math.sin(wrapped-previous_yaw), math.cos(wrapped-previous_yaw))
            previous_yaw = wrapped
            report['pairs'].append(dict(index=i, stamp=current_stamp, cumulative_yaw_deg=math.degrees(yaw),
                camera_translation_level_m=(level@world[:3, 3]).tolist(),
                camera_rotation_level=rotation.tolist(), **quality))
            previous, stamp = current, current_stamp
        report.update(sequential_completed=True, sequential_yaw_deg=math.degrees(yaw),
            sequential_camera_translation_level_m=(level@world[:3, 3]).tolist(),
            first_stamp=first_stamp, last_stamp=stamp)
        endpoint, quality = pair(previous, first)
        rotation = level@endpoint[:3, :3]@level.T
        wrapped = math.atan2(rotation[1, 0], rotation[0, 0])
        endpoint_yaw = wrapped+2*math.pi*round((yaw-wrapped)/(2*math.pi))
        report.update(sequential_yaw_deg=math.degrees(yaw), endpoint_yaw_deg=math.degrees(endpoint_yaw),
            endpoint_camera_translation_level_m=(level@endpoint[:3, 3]).tolist(), endpoint_quality=quality,
            first_stamp=first_stamp, last_stamp=stamp)
        if abs(endpoint_yaw-yaw) > math.radians(8):
            raise ValueError('Depth sequential rotation and endpoint closure disagree')
        report['completed'] = True
    except Exception as exc:
        report['error'] = type(exc).__name__+': '+str(exc)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--recording', required=True, type=Path)
    parser.add_argument('--mount', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args(argv)
    with args.output.open('x') as saved:
        result = verify(args.recording, args.mount)
        saved.write(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'pairs'}))
    return 0 if result['completed'] else 1


if __name__ == '__main__': raise SystemExit(main())
