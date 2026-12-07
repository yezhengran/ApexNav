#!/usr/bin/env python3
"""Real RGB-D target input. Default prints a plan; --run starts perception only.

Run as a module from the project root. One immutable target per planner session;
restart the mapper/planner when changing it so old object evidence cannot leak.
No cmd_vel, CAN, trajectory trigger or simulator state publisher is created.
"""
import argparse
import json
from pathlib import Path
import time

from vlm.real_world_target import target_text, detector_text


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', required=True, type=target_text)
    parser.add_argument('--detector-text', type=detector_text,
                        help='Optional English detector query; full original target is still verified')
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--output', type=Path, help='New directory for target, audit and budget')
    parser.add_argument('--budget-cny', type=float, default=1.0)
    parser.add_argument('--rgb-topic', default='/camera/camera/color/image_raw')
    parser.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    parser.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    parser.add_argument('--world-frame', default='world')
    parser.add_argument('--external-map-publisher', action='store_true',
                        help='Sensor node owns continuous depth/pose publication; perception only publishes targets')
    args = parser.parse_args(argv)
    if not 0 < args.budget_cny <= 20:
        parser.error('--budget-cny must be in (0,20]')
    if args.run and args.output is None:
        parser.error('--run requires a new --output directory')
    return args


def run(args):
    # Keep preview usable without ROS, CUDA, credentials or an API call.
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
    from rclpy.time import Time
    from cv_bridge import CvBridge
    from message_filters import Subscriber, ApproximateTimeSynchronizer
    from sensor_msgs.msg import Image, CameraInfo
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64, String, Header, Empty
    from tf2_ros import Buffer, TransformListener
    from plan_env.msg import MultipleMasksWithConfidence
    from vlm.qwen_review import QwenReviewer
    from vlm.detector.grounding_dino import GroundingDINOClient
    from vlm.segmentor.sam import MobileSAMClient
    from vlm.itm.blip2itm import BLIP2ITMClient
    from .target_perception import (
        SearchTarget, TargetPerception, depth_metres, mask_points, quaternion_matrix, rectify_rgbd)

    args.output.mkdir(parents=True, exist_ok=False)
    ledger = args.output / 'budget.json'
    ledger.write_text(json.dumps({'limit_cny': args.budget_cny, 'initial_spent_cny': 0, 'calls': {}}))
    reviewer = QwenReviewer(ledger, target_confidence=True, target_mode='description',
                            choice_id_policy='image_order_v1')
    target = SearchTarget.resolve(args.target, reviewer, args.detector_text)
    (args.output / 'target.json').write_text(json.dumps(vars(target), ensure_ascii=False, indent=2))
    perception = TargetPerception(target, GroundingDINOClient(), MobileSAMClient(), reviewer)
    itm = BLIP2ITMClient()

    class TargetNode(Node):
        def __init__(self):
            super().__init__('real_world_target')
            self.bridge, self.latest, self.camera_info = CvBridge(), None, None
            self.frame_index = 0
            self.task_token = time.time_ns()
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.rgb = Subscriber(self, Image, args.rgb_topic, qos_profile=qos_profile_sensor_data)
            self.depth = Subscriber(self, Image, args.depth_topic, qos_profile=qos_profile_sensor_data)
            self.sync = ApproximateTimeSynchronizer([self.rgb, self.depth], queue_size=3, slop=0.04)
            self.sync.registerCallback(self.receive)
            self.create_subscription(CameraInfo, args.info_topic, self.set_info, qos_profile_sensor_data)
            self.clouds = self.create_publisher(MultipleMasksWithConfidence, '/detector/clouds_with_scores', 10)
            self.threshold = self.create_publisher(Float64, '/detector/confidence_threshold', 10)
            self.value = self.create_publisher(Float64, '/blip2/cosine_score', 10)
            if not args.external_map_publisher:
                self.pose = self.create_publisher(Odometry, '/real_world/sensor_pose', 10)
                self.map_depth = self.create_publisher(Image, '/real_world/normalized_depth', 10)
            self.stop = self.create_publisher(Empty, '/traj_server/stop', 10)
            self.status = self.create_publisher(String, '/real_world/target_status',
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.timer = self.create_timer(1.0, self.process)
            self.publish_status('waiting_for_rgbd_and_tf')

        def publish_status(self, state, **extra):
            self.status.publish(String(data=json.dumps({'state': state,
                'target': target.description, 'detector_text': target.detector_query,
                'task_token': self.task_token,
                'step_budget_fallback': False, **extra}, ensure_ascii=False)))

        def set_info(self, msg):
            self.camera_info = msg

        def receive(self, rgb, depth):
            self.latest = rgb, depth

        def process(self):
            if self.latest is None or self.camera_info is None:
                return
            rgb_msg, depth_msg = self.latest
            self.latest = None
            info = self.camera_info
            rgb_stamp = Time.from_msg(rgb_msg.header.stamp)
            stamp = Time.from_msg(depth_msg.header.stamp)
            now = self.get_clock().now()
            if (not all(0 <= (now-t).nanoseconds / 1e9 <= 0.5 for t in (rgb_stamp, stamp))
                    or abs((rgb_stamp-stamp).nanoseconds)>40_000_000):
                return
            frame = rgb_msg.header.frame_id
            if (not frame or info.header.frame_id != frame or depth_msg.header.frame_id != frame
                    or info.distortion_model not in ('plumb_bob', 'rational_polynomial', '')
                    or info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset
                    or (info.width, info.height) != (rgb_msg.width, rgb_msg.height)
                    or (depth_msg.width, depth_msg.height) != (rgb_msg.width, rgb_msg.height)):
                self.fail('RGB-D must be aligned to the color optical frame and CameraInfo')
                return
            if not self.tf.can_transform(args.world_frame, frame, stamp):
                self.publish_status('waiting_for_calibrated_camera_tf')
                return
            try:
                transform = self.tf.lookup_transform(args.world_frame, frame, stamp).transform
                q, t = transform.rotation, transform.translation
                rotation = quaternion_matrix([q.x, q.y, q.z, q.w])
                translation = [t.x, t.y, t.z]
                rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='rgb8')
                depth = depth_metres(self.bridge.imgmsg_to_cv2(depth_msg, 'passthrough'), depth_msg.encoding)
                # Validate calibration before any model call or map publication.
                mask_points(depth, np.zeros(depth.shape, dtype=bool), info.k, rotation, translation)
                rgb, depth = rectify_rgbd(rgb, depth, info.k, info.d)
                header = Header(stamp=depth_msg.header.stamp, frame_id=args.world_frame)
                camera_pose = Odometry(header=header, child_frame_id=frame)
                camera_pose.pose.pose.position.x, camera_pose.pose.pose.position.y, camera_pose.pose.pose.position.z = translation
                camera_pose.pose.pose.orientation = q
                # Match the legacy mapper's documented 0..65535 -> 0..4.99 m
                # conversion. Do not feed D435 millimetres as normalized depth.
                valid_depth = np.isfinite(depth) & (depth >= 0.15) & (depth <= 4.9)
                normalized = np.rint(np.where(valid_depth, depth, 0) / 4.99 * 65535).astype(np.uint16)
                mapped = self.bridge.cv2_to_imgmsg(normalized, encoding='16UC1')
                mapped.header = depth_msg.header
                if not args.external_map_publisher:
                    self.pose.publish(camera_pose)
                    self.map_depth.publish(mapped)
                matches, audit = perception.detect(rgb)
                self.frame_index += 1
                (args.output / f'frame-{self.frame_index:06d}.json').write_text(json.dumps({
                    'stamp_ns': stamp.nanoseconds, 'rgb_stamp_ns': rgb_stamp.nanoseconds,
                    'target': target.description, 'candidates': audit,
                    'camera_translation': translation, 'camera_quaternion': [q.x, q.y, q.z, q.w]},
                    ensure_ascii=False, indent=2))
                # Publish capture-time world coordinates only; never reinterpret
                # a delayed result using the camera's newer pose.
                if (self.get_clock().now() - stamp).nanoseconds / 1e9 > 30:
                    self.publish_status('discarded_stale_model_result')
                    return
                message = MultipleMasksWithConfidence(header=header, episode_token=self.task_token,
                                                       observation_id=self.frame_index)
                for match in matches:
                    points = mask_points(depth, match['mask'], info.k, rotation, translation)
                    if len(points) >= 10:
                        message.point_clouds.append(create_cloud_xyz32(header, points))
                        message.confidence_scores.append(float(match['confidence']))
                        message.label_indices.append(0)
                value = float(itm.cosine(rgb, 'There is a ' + target.detector_query + ' ahead.'))
                if not np.isfinite(value):
                    raise ValueError('Invalid scene matching score')
                if (self.get_clock().now() - stamp).nanoseconds / 1e9 > 30:
                    self.publish_status('discarded_stale_model_result')
                    return
                self.threshold.publish(Float64(data=0.5))  # Fixed, never lowered after N frames.
                self.value.publish(Float64(data=value))
                self.clouds.publish(message)
                self.publish_status('observing', matching_objects=len(message.point_clouds))
            except Exception as exc:
                # Transport/validation errors are not evidence that an object
                # matches. Stop the existing trajectory consumer if present.
                self.fail(type(exc).__name__)

        def fail(self, reason):
            self.timer.cancel()
            self.stop.publish(Empty())
            self.publish_status('error', reason=reason)
            self.get_logger().error('Target perception stopped: ' + reason)

    rclpy.init()
    node = TargetNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main(argv=None):
    args = arguments(argv)
    if not args.run:
        print(json.dumps({'mode': 'preview', 'target': args.target, 'detector_text': args.detector_text,
                          'step_budget_fallback': False, 'starts_motion': False,
                          'uses_qwen_on_run': True}, ensure_ascii=False, indent=2))
        return 0
    run(args)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
