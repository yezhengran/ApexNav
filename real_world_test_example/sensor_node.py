#!/usr/bin/env python3
"""Real RGB-D/environmental pose -> ROS2; no motion, models or Habitat.

Default prints a plan. --run reads environmental history and loopback RGB-D.
CAN dead reckoning is an explicit diagnostic mode on separate topics.
"""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import time
from urllib.parse import urlsplit
from urllib.request import urlopen
from urllib.error import URLError


def snapshot_bytes(url):
    with urlopen(url, timeout=.3) as reply:
        return reply.read(4000000)


class SnapshotReader:
    """Keep at most one HTTP read in flight, off the ROS odometry timer."""
    def __init__(self, interval_ms=100):
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.interval = interval_ms/1000
        self.pending = None
        self.next_read = 0.

    def poll(self, url, now):
        if self.pending is not None:
            if not self.pending.done():
                return None
            result, self.pending = self.pending, None
            return result.result()
        if now >= self.next_read:
            self.pending = self.pool.submit(snapshot_bytes, url)
            # Do not accumulate a timer tick of drift on each poll.
            self.next_read = (self.next_read if now-self.next_read < .02 else now)+self.interval
        return None

    def close(self):
        self.pool.shutdown(wait=True, cancel_futures=True)


def mapping_pose(mount, receiver, stamp, base_xy_yaw, planar_depth):
    """Use the same depth-time planar base and rigid mount as TF on level floors."""
    if not planar_depth and receiver is not None and receiver.source == 'rgbd':
        return receiver.camera_at(stamp)
    return mount.world_pose(*base_xy_yaw)


def mapping_depth(depth, dynamic=False):
    """Encode the physical grid input; 0 is missing, 65535 is background-only."""
    import numpy as np
    valid = np.isfinite(depth) & (depth >= .15) & (depth <= 4.9)
    normalized = np.rint(np.where(valid, depth, 0)/4.99*65535).astype(np.uint16)
    if dynamic:
        normalized[(depth > 4.9) & (depth <= 8.)] = 65535
    return normalized


class VisualPairs:
    """Pipeline exposures while the independent RGB-D pose solver catches up."""
    def __init__(self):
        self.pending = deque(maxlen=6)  # 10 Hz, at most 0.5 s of usable exposures

    def push(self, frame):
        if self.pending:
            previous = self.pending[-1]
            if frame['session_id'] != previous['session_id']:
                raise ValueError('Camera session changed')
            if frame['frame_number'] == previous['frame_number']:
                if (frame['stamp'], frame['depth_stamp']) != (previous['stamp'], previous['depth_stamp']):
                    raise ValueError('Repeated camera frame changed timestamps')
                return
            if any(frame[k] <= previous[k] for k in ('frame_number', 'stamp', 'depth_stamp')):
                raise ValueError('Camera exposure regressed')
        self.pending.append(frame)

    def take(self, oldest, newest, now):
        # Leave pairs newer than the pose history queued. Both exposure
        # timestamps must be bracketed, even if only one is used for mapping.
        while self.pending and min(self.pending[0]['stamp'], self.pending[0]['depth_stamp']) < max(oldest, now-.5):
            self.pending.popleft()
        selected = None
        while self.pending and max(self.pending[0]['stamp'], self.pending[0]['depth_stamp']) <= min(newest, now):
            selected = self.pending.popleft()
        if selected is None:
            raise LookupError('Waiting for visual poses bracketing both exposures')
        return selected


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--allow-diagnostic-calibration', action='store_true')
    parser.add_argument('--camera-url', default='http://127.0.0.1:8765/snapshot.npz')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--seconds', type=int, default=30)
    parser.add_argument('--odometry-source', choices=('environment', 'can-diagnostic'), default='environment')
    parser.add_argument('--environment-pose', type=Path)
    parser.add_argument('--direct-visual', action='store_true',
        help='Publish RGB-D odometry and depth from a single camera session')
    parser.add_argument('--dynamic-depth', action='store_true')
    parser.add_argument('--planar-depth', action='store_true',
                        help='Use fixed mounting height and orientation on verified level floors')
    parser.add_argument('--visual-recovery', action='store_true')
    parser.add_argument('--rgbd-interval-ms', type=int, choices=(100,200), default=100)
    parser.add_argument('--camera-only', action='store_true',
        help='An independent lidar bridge owns odometry and localization status')
    parser.add_argument('--publish-map-depth', action='store_true',
        help='Also send rectified map depth and the exposure-time optical pose in camera-only mode')
    args = parser.parse_args(argv)
    if args.planar_depth and not (args.direct_visual and args.dynamic_depth):
        parser.error('Planar depth requires streaming RGB-D odometry')
    if (args.visual_recovery or args.rgbd_interval_ms != 100) and not (args.direct_visual and args.dynamic_depth):
        parser.error('Timed recovery and sampling require adaptive visual mapping')
    if args.direct_visual and (args.camera_only or args.odometry_source != 'environment'):
        parser.error('Direct visual mode must own environmental odometry')
    if args.dynamic_depth and not (args.direct_visual or args.publish_map_depth):
        parser.error('Dynamic depth requires a streaming depth mapper')
    if args.publish_map_depth and not args.camera_only:
        parser.error('--publish-map-depth is an option for --camera-only')
    if args.camera_only and args.odometry_source != 'environment':
        parser.error('--camera-only requires environmental pose for object projection')
    url = urlsplit(args.camera_url)
    if (url.scheme!='http' or url.hostname not in ('127.0.0.1', 'localhost', '::1')
            or url.username or url.password or url.path!='/snapshot.npz' or url.query or url.fragment):
        parser.error('Use the local RGB-D snapshot endpoint')
    if not 1<=args.seconds<=3600:
        parser.error('--seconds must be in [1,3600]')
    if args.run and (args.output is None or args.calibration is None):
        parser.error('--run requires --output and --calibration')
    if args.run and args.odometry_source == 'environment' and args.environment_pose is None:
        parser.error('Environmental odometry requires --environment-pose; no CAN fallback')
    return args


def run(args):
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from builtin_interfaces.msg import Time
    from cv_bridge import CvBridge
    from sensor_msgs.msg import Image, CameraInfo
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import String, Empty
    from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
    from .can_odometry import ReceiveOnlyOdometry
    from .action_execution import PoseTimingError, PoseBacklogWait
    from .sensor_geometry import CameraMount, read_snapshot, SnapshotTimingError
    from .target_perception import rectify_rgbd

    mount_data = json.loads(args.calibration.read_text())
    mount = CameraMount.from_dict(mount_data, args.allow_diagnostic_calibration)
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'mount.json').write_text(json.dumps(mount_data, indent=2)+'\n')
    environmental = args.odometry_source == 'environment'
    if environmental:
        from .environment_pose import ADAPTIVE_VISUAL_AGE_MS, EnvironmentReceiver
        receiver = EnvironmentReceiver(args.environment_pose)
    else:
        receiver = ReceiveOnlyOdometry()

    def stamp(value):
        ns = int(value*1e9)
        return Time(sec=ns//10**9, nanosec=ns%10**9)

    def pose(message, translation, quaternion):
        message.position.x, message.position.y, message.position.z = map(float, translation)
        message.orientation.x, message.orientation.y, message.orientation.z, message.orientation.w = map(float, quaternion)

    class Sensors(Node):
        def __init__(self):
            super().__init__('real_world_sensors')
            if self.get_parameter('use_sim_time').value:
                raise RuntimeError('Physical sensors require wall clock')
            self.bridge = CvBridge()
            self.rgb = self.create_publisher(Image, '/camera/camera/color/image_raw', qos_profile_sensor_data)
            self.depth = self.create_publisher(Image, '/camera/camera/aligned_depth_to_color/image_raw', qos_profile_sensor_data)
            self.info = self.create_publisher(CameraInfo, '/camera/camera/color/camera_info', qos_profile_sensor_data)
            self.odom = self.create_publisher(Odometry,
                '/localization/odom' if environmental else '/diagnostics/chassis/odom', 10) if not args.camera_only else None
            mapping = not args.camera_only or args.publish_map_depth
            self.map_depth = self.create_publisher(Image, '/real_world/normalized_depth', 10) if mapping else None
            self.sensor_pose = self.create_publisher(Odometry, '/real_world/sensor_pose', 10) if mapping else None
            self.stop = self.create_publisher(Empty, '/traj_server/stop', 10)
            self.status = self.create_publisher(String, '/real_world/sensor_status',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.localization_status = self.create_publisher(String, '/real_world/localization_status', 10) if environmental and not args.camera_only else None
            self.tf, self.static_tf = TransformBroadcaster(self), StaticTransformBroadcaster(self)
            transform = TransformStamped()
            transform.header.frame_id, transform.child_frame_id = 'base_link', 'camera_color_optical_frame'
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = map(float, mount.translation)
            q = transform.transform.rotation
            q.x, q.y, q.z, q.w = map(float, mount.quaternion)
            if environmental: self.static_tf.sendTransform(transform)
            self.started = time.monotonic()
            self.frames, self.odom_samples, self.failure = 0, 0, None
            self.session, self.last_frame, self.last_odom, self.last_stamp = None, -1, 0., 0.
            self.pending_frame = None
            self.visual_pairs = VisualPairs() if args.direct_visual and args.dynamic_depth else None
            self.map_calibration = None
            self.last_camera = self.started
            self.max_age, self.max_skew = 0., 0.
            self.pose_wait = PoseBacklogWait()
            self.odom_wait = PoseBacklogWait()
            self.odom_holds = 0
            self.records = []
            self.camera_gaps = []
            self.max_odom_age = self.max_previous_odom_age = 0.
            self.odom_timer = self.create_timer(.01 if self.visual_pairs else .02,
                self.publish_odometry) if not args.camera_only else None
            self.camera_timer = self.create_timer(.01 if self.visual_pairs else .1, self.publish_camera)
            self.reader = SnapshotReader(args.rgbd_interval_ms) if self.visual_pairs else None
            self.state('waiting_for_sensors')

        def state(self, state, **extra):
            data = dict(state=state, odometry=(receiver.source or 'environment') if environmental else 'can_diagnostic_only',
                diagnostic_calibration=mount.diagnostic_only, starts_motion=False, frames=self.frames, **extra)
            self.status.publish(String(data=json.dumps(data)))
            if self.localization_status is not None and state == 'error':
                self.localization_status.publish(String(data=json.dumps(dict(state='error', source=receiver.source or 'environment',
                    stamp_ns=self.get_clock().now().nanoseconds, **extra))))

        def fail(self, reason):
            if self.failure is None:
                self.failure = reason
                if self.odom_timer is not None: self.odom_timer.cancel()
                self.camera_timer.cancel()
                self.stop.publish(Empty())
                self.state('error', reason=reason)
                self.get_logger().error(reason)

        def publish_odometry(self):
            try:
                t, x, y, yaw, linear, angular = receiver.sample()
                if args.visual_recovery:
                    age = time.time() - t
                    limit = ADAPTIVE_VISUAL_AGE_MS / 1000
                    if not 0 <= age <= limit:
                        raise PoseTimingError(receiver.status, age, limit)
                if t<=self.last_odom:
                    return
                q = [0., 0., np.sin(yaw/2), np.cos(yaw/2)]
                msg = Odometry()
                msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp(t), 'world', 'base_link'
                pose(msg.pose.pose, [x, y, 0.], q)
                # Provisional uncertainty, not a measured covariance guarantee.
                for i in (0, 7, 35):
                    msg.pose.covariance[i] = .01
                    msg.twist.covariance[i] = .02
                for i in (14, 21, 28):
                    msg.pose.covariance[i] = 1e6
                    msg.twist.covariance[i] = 1e6
                msg.twist.twist.linear.x, msg.twist.twist.angular.z = float(linear), float(angular)
                self.odom.publish(msg)
                sent = time.time()
                self.max_odom_age = max(self.max_odom_age, sent-t)
                if self.last_odom:
                    self.max_previous_odom_age = max(self.max_previous_odom_age, sent-self.last_odom)
                self.last_odom = t
                transform = TransformStamped(header=msg.header, child_frame_id='base_link')
                transform.transform.translation.x, transform.transform.translation.y = float(x), float(y)
                transform.transform.rotation = msg.pose.pose.orientation
                if environmental:
                    self.tf.sendTransform(transform)
                    self.localization_status.publish(String(data=json.dumps(dict(state='tracking', source=receiver.source,
                        stamp_ns=int(t*1e9), time_is_synchronized=receiver.source=='rgbd',
                        time_uncertainty_s=receiver.status.get('time_uncertainty_s', .10),
                        mount_estimated=True))))
                self.odom_samples += 1
                self.odom_wait.clear()
            except PoseTimingError as exc:
                if not args.visual_recovery or not exc.transient:
                    self.fail('Pose: '+str(exc))
                    return
                if self.odom_wait.since is None:
                    self.odom_holds += 1
                    self.state('waiting_for_fresh_rgbd_pose', reason=str(exc))
                try:
                    self.odom_wait.hold(exc, time.monotonic())
                except Exception as failure:
                    self.fail('Pose: '+str(failure))
                # No odometry, TF or tracking heartbeat for an expired sample.
            except LookupError:
                if time.monotonic()-self.started>3:
                    self.fail('Pose startup timed out')
            except Exception as exc:
                self.fail('Pose: '+str(exc))

        def fetch_camera(self):
            payload = (self.reader.poll(args.camera_url, time.monotonic()) if self.reader
                       else snapshot_bytes(args.camera_url))
            if payload is None:
                return None
            frame = read_snapshot(payload, time.time())
            if self.session is not None and self.session!=frame['session_id']:
                raise ValueError('Camera session changed; restart mapper and sensors')
            self.session = frame['session_id']
            if args.publish_map_depth or args.direct_visual:
                calibration = (frame['depth'].shape, tuple(frame['intrinsic'].flat), tuple(frame['distortion']))
                if self.map_calibration is not None and calibration != self.map_calibration:
                    raise ValueError('Camera calibration changed during RGB-D mapping')
                self.map_calibration = calibration
            if frame['frame_number']<=self.last_frame:
                if time.monotonic()-self.last_camera > (2. if args.camera_only or args.visual_recovery else .5):
                    raise ValueError('Camera stopped advancing')
                return None
            if frame['stamp']<=self.last_stamp:
                raise ValueError('Camera timestamp regressed')
            return frame

        def publish_camera(self):
            try:
                frame = self.fetch_camera()
                try:
                    if self.visual_pairs is not None:
                        if frame is not None:
                            self.visual_pairs.push(frame)
                        # An odometry delivery can release a pair without
                        # waiting another sampling interval for an HTTP read.
                        if not self.visual_pairs.pending or not self.last_odom:
                            return
                        if args.visual_recovery and time.time()-self.last_odom > ADAPTIVE_VISUAL_AGE_MS / 1000:
                            return  # Odometry timer owns the recovery deadline.
                        if receiver.source != 'rgbd' or receiver.status.get('session_id') != self.session:
                            raise ValueError('RGB-D odometry and camera sessions differ')
                        frame = self.visual_pairs.take(receiver.history[0]['exposure_wall_s'],
                                                       self.last_odom, time.time())
                    else:
                        if frame is None:
                            return
                        # Keep the original single pending pair for laser poses and classic mode.
                        if self.pending_frame is None:
                            self.pending_frame = frame
                        if not 0 <= time.time()-min(self.pending_frame['stamp'], self.pending_frame['depth_stamp']) <= .5:
                            if not (args.camera_only or args.direct_visual):
                                raise ValueError('Pending RGB-D exposure expired while waiting for pose')
                            self.pending_frame = frame
                        frame = self.pending_frame
                    _, x, y, yaw, _, _ = receiver.sample(frame['stamp'])
                    _, dx, dy, dyaw, _, _ = receiver.sample(frame['depth_stamp'])
                    if args.direct_visual and (receiver.source != 'rgbd'
                            or receiver.status.get('localization_mode') != 'rgbd_direct'
                            or receiver.status.get('session_id') != frame['session_id']):
                        raise ValueError('RGB-D odometry and camera sessions differ')
                except LookupError:
                    if time.monotonic()-self.last_camera < (2. if args.visual_recovery else .5) or time.monotonic()-self.started<3:
                        return  # Wait for two real poses bracketing exposure; never extrapolate.
                    raise
                translation, quaternion = mapping_pose(
                    mount, receiver if environmental else None, frame['depth_stamp'],
                    (dx, dy, dyaw), args.planar_depth)
                rgb, depth = rectify_rgbd(frame['rgb'], frame['depth'], frame['intrinsic'], frame['distortion'])
                rgb_msg = self.bridge.cv2_to_imgmsg(rgb, 'rgb8')
                rgb_msg.header.frame_id, rgb_msg.header.stamp = 'camera_color_optical_frame', stamp(frame['stamp'])
                depth_msg = self.bridge.cv2_to_imgmsg(depth, '32FC1')
                depth_msg.header.frame_id, depth_msg.header.stamp = rgb_msg.header.frame_id, stamp(frame['depth_stamp'])
                k = frame['intrinsic']
                projection = np.zeros((3, 4)); projection[:3, :3] = k
                info = CameraInfo(header=rgb_msg.header, width=rgb.shape[1], height=rgb.shape[0],
                    distortion_model='plumb_bob', d=[0.]*5, k=k.ravel().tolist(),
                    r=np.eye(3).ravel().tolist(), p=projection.ravel().tolist())
                self.info.publish(info); self.rgb.publish(rgb_msg); self.depth.publish(depth_msg)
                normalized = mapping_depth(depth,args.dynamic_depth)
                mapped = self.bridge.cv2_to_imgmsg(normalized, '16UC1')
                mapped.header = depth_msg.header
                camera = Odometry()
                camera.header.stamp, camera.header.frame_id = depth_msg.header.stamp, 'world'
                camera.child_frame_id = rgb_msg.header.frame_id
                pose(camera.pose.pose, translation, quaternion)
                if environmental and self.map_depth is not None:
                    self.sensor_pose.publish(camera); self.map_depth.publish(mapped)
                self.last_frame, self.last_stamp = frame['frame_number'], frame['stamp']
                self.pending_frame = None
                self.last_camera = time.monotonic()
                self.frames += 1
                age, skew = time.time()-frame['stamp'], abs(frame['stamp']-frame['depth_stamp'])
                self.max_age, self.max_skew = max(self.max_age, age), max(self.max_skew, skew)
                self.records.append(dict(frame_number=self.last_frame, stamp=self.last_stamp,
                    depth_stamp=frame['depth_stamp'], base_xy_yaw=[x, y, yaw],
                    depth_base_xy_yaw=[dx, dy, dyaw], camera_age_s=age, rgb_depth_skew_s=skew))
                self.state('streaming')
                self.pose_wait.clear()
            except PoseTimingError as exc:
                if (args.camera_only or args.visual_recovery) and exc.transient:
                    try: self.pose_wait.hold(exc, time.monotonic())
                    except Exception as failure:
                        self.fail('RGB-D: '+str(failure)); return
                    self.state('waiting_for_fresh_rgbd_pose' if args.visual_recovery else 'waiting_for_fresh_laser',
                               reason=str(exc))
                    return
                self.fail('RGB-D: '+type(exc).__name__+': '+str(exc))
            except (SnapshotTimingError, URLError, TimeoutError) as exc:
                self.camera_gaps.append(dict(wall_s=time.time(), reason=str(exc),
                    **getattr(exc, 'diagnostics', {})))
                if (args.camera_only or args.direct_visual) and time.monotonic()-self.last_camera <= 2.:
                    self.state('waiting_for_fresh_camera', reason=str(exc))
                    return  # Lidar still owns localization/collision; no invalid image is published.
                self.fail('RGB-D: '+type(exc).__name__+': '+str(exc))
            except Exception as exc:
                self.fail('RGB-D: '+type(exc).__name__+': '+str(exc))

    node, failure, interrupted = None, None, False
    try:
        receiver.start()
        rclpy.init()
        node = Sensors()
        while rclpy.ok() and not node.failure and time.monotonic()-node.started<args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt:
        interrupted = True
    except Exception as exc:
        failure = type(exc).__name__+': '+str(exc)
    finally:
        receiver.close()
        summary = dict(frames=0, odometry_samples=0, error=failure, interrupted=interrupted,
            diagnostic_calibration=mount.diagnostic_only, starts_motion=False, planar_depth=args.planar_depth)
        if node is not None:
            if rclpy.ok():
                node.stop.publish(Empty())
            if node.reader:
                node.reader.close()
            summary.update(frames=node.frames, odometry_samples=node.odom_samples,
                odometry_holds=node.odom_holds, rgbd_interval_ms=args.rgbd_interval_ms,
                error=node.failure or failure, max_camera_age_s=node.max_age,
                max_odom_age_s=node.max_odom_age, max_previous_odom_age_s=node.max_previous_odom_age,
                max_rgb_depth_skew_s=node.max_skew)
            (args.output/'camera-gaps.json').write_text(json.dumps(node.camera_gaps, indent=2)+'\n')
            (args.output/'frames.json').write_text(json.dumps(node.records, indent=2)+'\n')
            node.destroy_node()
        (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
        print(json.dumps(summary, indent=2))
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if summary['frames']>0 and summary['error'] is None and not interrupted else 1


def main(argv=None):
    args = arguments(argv)
    if not args.run:
        print(json.dumps(dict(mode='preview', starts_motion=False, opens_can=False,
            pose_source=args.odometry_source, camera_only=args.camera_only, publish_map_depth=args.publish_map_depth,
            needs='schema-v2 RGB-D preview + camera mount + fresh environmental pose history')))
        return 0
    return run(args)


if __name__=='__main__':
    raise SystemExit(main())
