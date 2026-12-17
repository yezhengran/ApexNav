"""Publish matched front-150 scans, laser-primary odometry and TF to ROS.

Reads an existing finite capture; never opens a device or sends CAN. Optional
body-motion corrections are upstream. Receipt timing remains estimated.
"""
import argparse
import json
import math
from pathlib import Path
import time
import numpy as np

from .action_execution import validate_pose, PoseTimingError, PoseBacklogWait
from .laser_sector import mapping_ranges
from .laser_tracking import LaserTracker
from .environment_pose import BasePose


def scan_geometry(data, mount, now_mono, now_wall):
    BasePose(mount)  # Validate extrinsics before projecting obstacle points.
    meta, scan, pose = data['metadata'], data['scan'], data['pose']
    LaserTracker(meta, scan_profile='front150', laser_mount=mount)
    if data.get('scan_profile') != 'front150' or pose.get('scan_profile') != 'front150':
        raise ValueError('Expected front150 localization and scan')
    if pose.get('source') != 'lidar': raise ValueError('Laser mapping requires laser localization')
    if (scan['index'] != pose['sequence'] or scan['receive_wall_s'] != pose['receive_wall_s']
            or scan['receive_monotonic_s'] != pose['receive_monotonic_s']):
        raise ValueError('Mismatched scan/pose')
    validate_pose(pose, now_mono)
    if not 0 <= now_wall-scan['receive_wall_s'] <= .25:
        raise ValueError('Stale scan wall clock')
    ranges, valid = mapping_ranges(scan['ranges_mm'], meta, mount)
    if valid.sum() < 40: raise ValueError('Insufficient front-sector returns')
    yaw = pose['yaw_rad']; c, s = math.cos(yaw), math.sin(yaw)
    origin = np.asarray(pose['xy_m'])+np.array([[c,-s],[s,c]])@mount['translation_m'][:2]
    # Virtual laser frame shares the body heading but retains the optical origin.
    ranges[~valid] = np.nan
    return dict(ranges=ranges, angle_min=meta['angle_min_rad']+mount['yaw_rad'],
        angle_increment=meta['angle_increment_rad'], origin=origin, yaw=yaw,
        stamp=scan['receive_wall_s'], pose=pose)


def latest_geometry(directory, mount, receiver, refreshes):
    """Re-read a snapshot aged by scheduling; never publish a stale pose.

    Two immediate attempts, no sleep/grace period. Fresh pose history must
    still pass independently. Session, geometry and clock errors never retry.
    """
    for attempt in range(2):
        receiver.sample()
        snapshot = getattr(receiver, 'snapshot', None)
        data = (snapshot if isinstance(snapshot, dict) and 'scan' in snapshot
                else json.loads((directory/'laser-scan.json').read_text()))
        if data['session_id'] != receiver.session: raise ValueError('Laser session changed')
        if receiver.source != 'lidar' or receiver.status.get('scan_profile') != 'front150':
            raise ValueError('Expected front150 laser pose history')
        try:
            return scan_geometry(data, mount, time.monotonic(), time.time())
        except PoseTimingError as exc:
            refreshes.append(dict(**exc.diagnostics, attempt=attempt,
                                  latest_sequence=receiver.status.get('sequence')))
            if attempt or not math.isfinite(exc.age_s) or exc.age_s <= exc.limit_s:
                raise


def run(args):
    import rclpy
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import String, Empty
    from tf2_ros import TransformBroadcaster
    from .environment_pose import EnvironmentReceiver
    directory = args.sensor_directory
    mount = json.loads((directory/'laser-mount.json').read_text())
    receiver = EnvironmentReceiver(directory/'environment-pose.json'); receiver.start()
    rclpy.init(); node = rclpy.create_node('front150_lidar_mapping')
    scan_pub = node.create_publisher(LaserScan, '/real_world/front_scan', 10)
    pose_pub = node.create_publisher(Odometry, '/real_world/laser_pose', 10)
    odom_pub = node.create_publisher(Odometry, '/localization/odom', 10)
    status_pub = node.create_publisher(String, '/real_world/localization_status', 10)
    stop_pub = node.create_publisher(Empty, '/real_world/objectnav/stop', 10)
    tf = TransformBroadcaster(node)
    start = time.monotonic(); last = -1; count = 0; failure = None; refreshes = []
    pose_wait = PoseBacklogWait()
    try:
        while rclpy.ok() and time.monotonic()-start < args.seconds:
            try:
                g = latest_geometry(directory, mount, receiver, refreshes)
            except PoseTimingError as exc:
                pose_wait.hold(exc, time.monotonic())
                # Publish no stale odometry or scan. The existing planner HOLD
                # and the motor's 200 ms gate cover this bounded transport gap.
                time.sleep(.01); continue
            except (LookupError, FileNotFoundError):
                if time.monotonic()-start > 3: raise RuntimeError('Laser startup expired')
                time.sleep(.01); continue
            seq = g['pose']['sequence']
            if seq < last: raise ValueError('Laser sequence regressed')
            if seq == last:
                time.sleep(.01); continue
            last = seq; ns = int(g['stamp']*1e9)
            scan = LaserScan(); scan.header.frame_id = 'laser_front'
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(ns, 10**9)
            scan.angle_min = float(g['angle_min']); scan.angle_increment = float(g['angle_increment'])
            scan.angle_max = scan.angle_min+681*scan.angle_increment
            scan.scan_time = .1; scan.range_min = .02; scan.range_max = 5.6
            scan.ranges = g['ranges'].astype(np.float32).tolist()
            lp = Odometry(); lp.header.stamp = scan.header.stamp; lp.header.frame_id = 'world'; lp.child_frame_id = 'laser_front'
            lp.pose.pose.position.x, lp.pose.pose.position.y = map(float, g['origin'])
            lp.pose.pose.position.z = float(mount['translation_m'][2])
            lp.pose.pose.orientation.z, lp.pose.pose.orientation.w = math.sin(g['yaw']/2), math.cos(g['yaw']/2)
            odom = Odometry(); odom.header = lp.header; odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, g['pose']['xy_m'])
            odom.pose.pose.orientation = lp.pose.pose.orientation
            # Velocity, too, comes from the observed laser pose history.
            try:
                sample = receiver.sample(g['stamp'])
            except PoseTimingError as exc:
                pose_wait.hold(exc, time.monotonic())
                time.sleep(.01); continue
            pose_wait.clear()
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(sample[4]), float(sample[5])
            for i in (0,7,35): odom.pose.covariance[i] = .01
            odom_pub.publish(odom)
            t = TransformStamped(header=odom.header, child_frame_id='base_link')
            t.transform.translation.x, t.transform.translation.y = map(float, g['pose']['xy_m'])
            t.transform.rotation = lp.pose.pose.orientation
            lt = TransformStamped(header=lp.header, child_frame_id='laser_front')
            lt.transform.translation.x, lt.transform.translation.y = map(float, g['origin'])
            lt.transform.translation.z = float(mount['translation_m'][2])
            lt.transform.rotation = lp.pose.pose.orientation
            tf.sendTransform([t, lt])
            pose_pub.publish(lp); scan_pub.publish(scan)
            status_pub.publish(String(data=json.dumps(dict(state='tracking', source='lidar', stamp_ns=ns,
                localization_mode=g['pose'].get('localization_mode', 'lidar'),
                rgbd_corrected=bool(g['pose'].get('rgbd_assist')),
                scan_profile='front150', time_is_synchronized=False, time_uncertainty_s=.1))))
            count += 1
    except KeyboardInterrupt:
        failure = 'interrupted'
    except Exception as exc:
        failure = type(exc).__name__+': '+str(exc)
    finally:
        if rclpy.ok():
            status_pub.publish(String(data=json.dumps(dict(state='stopped', source='lidar', error=failure,
                stamp_ns=node.get_clock().now().nanoseconds))))
            stop_pub.publish(Empty())
        receiver.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    print(json.dumps(dict(scans=count, error=failure, starts_motion=False, snapshot_refreshes=refreshes)))
    return 1 if failure else 0


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run', action='store_true'); p.add_argument('--sensor-directory', type=Path)
    p.add_argument('--seconds', type=int, default=55)
    args = p.parse_args(argv)
    if not 1 <= args.seconds <= 900: p.error('Duration must be 1..900 seconds')
    if not args.run:
        print(json.dumps(dict(opens_device=False, starts_motion=False, scan_profile='front150',
            occupancy_source='lidar', localization_source='lidar'))); return 0
    if args.sensor_directory is None: p.error('--run needs --sensor-directory')
    return run(args)


if __name__ == '__main__': raise SystemExit(main())
