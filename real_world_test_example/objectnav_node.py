#!/usr/bin/env python3
"""Real sensor/action transport for the shared Q8-C2 ObjectNav planner.

Default: preview only. --run submits one stationary RGB-D observation.
--navigate additionally starts the planner and emits bounded action REQUESTS.
An independent environmental-pose/collision-checked executor must acknowledge
each request; this node never opens CAN or treats a request as completed motion.
"""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time

from vlm.real_world_target import target_text, detector_text
from .environment_pose import odometry_age_ms

PREFIX = '/real_world/objectnav/'


def arguments(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--target', required=True, type=target_text)
    p.add_argument('--detector-text', type=detector_text)
    p.add_argument('--category', choices=['chair', 'couch', 'bed', 'tv', 'toilet', 'potted plant'])
    p.add_argument('--fusion-threshold', type=float)
    p.add_argument('--run', action='store_true')
    p.add_argument('--navigate', action='store_true')
    p.add_argument('--continuous', action='store_true', help='Async perception with shared continuous path transport')
    p.add_argument('--require-stable-approach', action='store_true',
                   help='Verify the requested physical planner profile before the initial observation')
    p.add_argument('--require-dynamic-depth', action='store_true')
    p.add_argument('--require-async-mapping', action='store_true')
    p.add_argument('--require-horizontal-range-m', type=float)
    p.add_argument('--require-independent-target-range', action='store_true')
    p.add_argument('--require-flat-room', action='store_true')
    p.add_argument('--require-visited-radius-m', type=float)
    p.add_argument('--require-isolated-residuals',action='store_true')
    p.add_argument('--require-body-planning', action='store_true')
    p.add_argument('--require-compact-body', action='store_true')
    p.add_argument('--require-blind-zone-free', action='store_true')
    p.add_argument('--require-supervised-retreat', action='store_true')
    p.add_argument('--require-frontier-progress-s', type=float)
    p.add_argument('--require-height-policy', choices=('binary20','observed20','floor20'))
    p.add_argument('--require-ground-free', action='store_true')
    p.add_argument('--require-measured-approach', action='store_true')
    p.add_argument('--require-soft-inflation', action='store_true')
    p.add_argument('--require-strict-inflation', action='store_true')
    p.add_argument('--require-candidate-frontiers', action='store_true')
    p.add_argument('--require-frontier-approach', action='store_true')
    p.add_argument('--require-unknown-pivot', action='store_true')
    p.add_argument('--require-turn-replan', action='store_true')
    p.add_argument('--require-directional-replan', action='store_true')
    p.add_argument('--visual-recovery', action='store_true')
    p.add_argument('--recovery-seconds', type=int, choices=(3,6,12), default=3)
    p.add_argument('--output', type=Path)
    p.add_argument('--budget-cny', type=float, default=1.)
    p.add_argument('--budget-ledger', type=Path,
                   help='Reuse this task\'s existing ledger without resetting spend or limit')
    p.add_argument('--task-token', type=int,
                   help='Explicit positive token shared with the physical executor')
    p.add_argument('--task-timeout', type=float, default=300.)
    p.add_argument('--rgb-topic', default='/camera/camera/color/image_raw')
    p.add_argument('--depth-topic', default='/camera/camera/aligned_depth_to_color/image_raw')
    p.add_argument('--info-topic', default='/camera/camera/color/camera_info')
    p.add_argument('--world-frame', default='world')
    p.add_argument('--base-frame', default='base_link')
    p.add_argument('--localization-status-topic', default='/real_world/localization_status')
    a = p.parse_args(argv)
    if a.continuous and not a.navigate: p.error('--continuous requires --navigate')
    if a.recovery_seconds > 3 and not (a.visual_recovery and a.require_async_mapping):
        p.error('Extended visual recovery requires asynchronous RGB-D mapping')
    if a.visual_recovery and not (a.continuous and a.require_dynamic_depth):
        p.error('Visual recovery requires continuous RGB-D mapping')
    if a.require_stable_approach and not a.continuous: p.error('--require-stable-approach needs --continuous')
    if a.navigate and not a.run: p.error('--navigate requires --run')
    if a.run and a.output is None: p.error('--run requires a new --output directory')
    if not 0 < a.budget_cny <= 20 or not 0 < a.task_timeout <= 3600:
        p.error('Invalid budget or task timeout')
    if a.fusion_threshold is not None and not 0 < a.fusion_threshold <= 1:
        p.error('Fusion threshold must be in (0,1]')
    if a.task_token is not None and a.task_token <= 0:
        p.error('--task-token must be positive')
    return a


def budget_ledger(args):
    """Never replenish a task budget when moving from diagnosis to navigation."""
    if args.budget_ledger is not None:
        ledger = args.budget_ledger.resolve(strict=True)
        state = json.loads(ledger.read_text())
        limit = state.get('limit_cny')
        if (type(limit) not in (int, float) or not math.isfinite(limit)
                or not 0 < limit <= args.budget_cny or not isinstance(state.get('calls'), dict)):
            raise ValueError('Existing ledger exceeds this task budget or is invalid')
        return ledger
    ledger = args.output/'budget.json'
    with ledger.open('x') as stream:
        json.dump(dict(limit_cny=args.budget_cny, initial_spent_cny=0, calls={}), stream)
    return ledger


def validate_action_receipt(request, receipt):
    """No stale/cross-task/failed receipt can release the next observation."""
    if (not isinstance(receipt, dict) or
            any(type(receipt.get(k)) is not int for k in ('task_token', 'request_id', 'action')) or
            any(receipt.get(k) != request[k] for k in ('task_token', 'request_id', 'action')) or
            receipt.get('status') != 'completed' or receipt.get('stopped') is not True or
            type(receipt.get('stamp_ns')) is not int or receipt['stamp_ns'] <= request['issued_ns'] or
            receipt.get('pose_source') not in ('rgbd_lidar', 'lidar', 'rgbd')):
        raise RuntimeError('Invalid environmental-pose action receipt')
    return receipt['stamp_ns']


def localization_ready(status, capture_ns, now_ns, *, adaptive=False):
    """A CAN-only or stale localization stream cannot supply navigation poses."""
    if not isinstance(status, dict):
        return False
    age_ns = odometry_age_ms(status.get('source'), adaptive)*1_000_000
    return (status.get('state') == 'tracking'
        and status.get('source') in ('rgbd_lidar', 'lidar', 'rgbd')
        and type(status.get('stamp_ns')) is int
        and 0 <= now_ns-status['stamp_ns'] <= age_ns
        and abs(capture_ns-status['stamp_ns']) <= 250_000_000)


def apply_observation(request, send, wait_for_map=None, *, recovery_seconds=1.):
    """Only a matching, explicitly uncommitted RGB-D observation can be resubmitted."""
    packet = request.observation
    expected = packet.episode_token, packet.observation_id
    response = send(request, 10.)
    deadline = time.monotonic()+recovery_seconds
    retries = 0
    while True:
        if (response.episode_token, response.observation_id) != expected:
            raise RuntimeError('Observation response token or sequence mismatch')
        if response.accepted:
            return retries
        if wait_for_map is None or response.reason != 'waiting for fresh RGB-D occupancy':
            raise RuntimeError('Rejected observation: '+response.reason)
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f'RGB-D occupancy did not recover within {recovery_seconds:g} s')
        wait_for_map(remaining)
        remaining = deadline-time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f'RGB-D occupancy did not recover within {recovery_seconds:g} s')
        retries += 1
        response = send(request, remaining)


def run(args):
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from cv_bridge import CvBridge
    from message_filters import Subscriber, ApproximateTimeSynchronizer
    from sensor_msgs.msg import Image, CameraInfo
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Header, Int32, Float64MultiArray, Empty, String, Bool
    from rcl_interfaces.srv import GetParameters
    from tf2_ros import Buffer, TransformListener
    from plan_env.msg import (NavigationObservation, MultipleMasksWithConfidence,
                              DetectionAssociation, ReviewEvidence, ScoredReviewResult, CandidateComparison,
                              ContinuousRoute, ContinuousStatus)
    from plan_env.srv import ApplyObservation
    from vlm.qwen_review import QwenReviewer
    from vlm.detector.grounding_dino import GroundingDINOClient
    from vlm.segmentor.sam import MobileSAMClient
    from vlm.itm.blip2itm import BLIP2ITMClient
    from .target_perception import quaternion_matrix, depth_metres, rectify_rgbd, mask_points
    from .objectnav_review import WorldFrame, WorldTargetReviewer, target_policy, proposals

    args.output.mkdir(parents=True, exist_ok=False)
    ledger = budget_ledger(args)
    query = args.detector_text
    if query is None:
        query = QwenReviewer(ledger, target_confidence=True, target_mode='description').resolve_target(
            args.target)['answer']['detector_text']
    policy = target_policy(args.target, query, args.category, args.fusion_threshold)
    backend = QwenReviewer(ledger, target_confidence=True, choice_id_policy='image_order_v1',
        prompt_policy='semantic_guard_v2', target_mode='description' if policy['description_mode'] else 'objectnav',
        context_views=policy['description_mode'])
    token = args.task_token or time.time_ns()
    view = WorldTargetReviewer(policy, backend, args.output, token)
    detector, sam, itm = GroundingDINOClient(), MobileSAMClient(), BLIP2ITMClient()
    (args.output/'target.json').write_text(json.dumps({**{k:v for k,v in policy.items() if k != 'target'},
        **vars(policy['target']), 'task_token': token, 'step_deadline': None,
        'task_timeout_s': args.task_timeout, 'budget_ledger': str(ledger),
        'starts_can_driver': False}, ensure_ascii=False, indent=2)+'\n')

    class Transport(Node):
        def __init__(self):
            super().__init__('physical_objectnav')
            self.latest = self.info = self.localization = None
            self.bridge, self.tf = CvBridge(), Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.rgb = Subscriber(self, Image, args.rgb_topic, qos_profile=qos_profile_sensor_data)
            self.depth = Subscriber(self, Image, args.depth_topic, qos_profile=qos_profile_sensor_data)
            self.sync = ApproximateTimeSynchronizer([self.rgb, self.depth], queue_size=3, slop=.04)
            self.sync.registerCallback(lambda rgb, depth: setattr(self, 'latest', (rgb, depth)))
            self.create_subscription(CameraInfo, args.info_topic, lambda msg: setattr(self, 'info', msg), qos_profile_sensor_data)
            self.actions = deque()
            self.review_target = self.review_ack = self.inspection_ack = None
            self.comparison = self.comparison_ack = self.receipt = None
            self.state = 0
            self.planner_result = None
            self.create_subscription(Int32, PREFIX+'plan_action', lambda msg: self.actions.append(msg.data), 10)
            self.create_subscription(Int32, '/ros/state', lambda msg: setattr(self, 'state', msg.data), 10)
            self.create_subscription(Int32, '/ros/expl_state', lambda msg: setattr(self, 'planner_result', msg.data), 10)
            self.create_subscription(Float64MultiArray, PREFIX+'review_target', lambda msg: setattr(self, 'review_target', list(msg.data)), 10)
            self.create_subscription(Int32, PREFIX+'review_ack', lambda msg: setattr(self, 'review_ack', msg.data), 10)
            self.create_subscription(Int32, PREFIX+'inspection_ack', lambda msg: setattr(self, 'inspection_ack', msg.data), 10)
            self.create_subscription(CandidateComparison, PREFIX+'comparison_request', lambda msg: setattr(self, 'comparison', msg), 10)
            self.create_subscription(CandidateComparison, PREFIX+'comparison_ack', lambda msg: setattr(self, 'comparison_ack', msg), 10)
            self.create_subscription(DetectionAssociation, '/detector/associations', self.associate, 10)
            self.create_subscription(String, PREFIX+'action_receipt', self.on_receipt, 10)
            self.create_subscription(String, args.localization_status_topic,
                lambda msg: setattr(self, 'localization', json.loads(msg.data)), 10)
            self.evidence = self.create_publisher(ReviewEvidence, PREFIX+'review_evidence', 10)
            self.review = self.create_publisher(ScoredReviewResult, PREFIX+'scored_review_result', 10)
            self.inspection = self.create_publisher(Float64MultiArray, PREFIX+'inspection_request', 10)
            self.compare = self.create_publisher(CandidateComparison, PREFIX+'comparison_result', 10)
            self.state_pub = self.create_publisher(Int32, PREFIX+'state', 10)
            self.trigger = self.create_publisher(PoseStamped, '/move_base_simple/goal', 10)
            self.motion = self.create_publisher(String, PREFIX+'action_request', 10)
            self.stop = self.create_publisher(Empty, PREFIX+'stop', 10)
            self.traj_stop = self.create_publisher(Empty, '/traj_server/stop', 10)
            self.apply = self.create_client(ApplyObservation, PREFIX+'apply_observation')
            self.parameters = self.create_client(GetParameters, '/exploration_node/get_parameters')
            self.calibration = None
            self.deadline = time.monotonic()+args.task_timeout
            self.continuous_route = self.continuous_status = None
            if args.continuous:
                self.heartbeat = self.create_publisher(String, PREFIX+'heartbeat', 1)
                self.pause = self.create_publisher(Bool, PREFIX+'perception_pause', 1)
                self.create_timer(.1, lambda: self.heartbeat.publish(String(data=json.dumps(
                    dict(token=token, stamp_ns=self.get_clock().now().nanoseconds)))))
                self.create_subscription(ContinuousRoute, PREFIX+'route',
                    lambda msg: setattr(self, 'continuous_route', msg), 1)
                self.create_subscription(ContinuousStatus, PREFIX+'continuous_status',
                    lambda msg: setattr(self, 'continuous_status', msg), 1)

        def wait(self, predicate, timeout=10.):
            end = min(self.deadline, time.monotonic()+timeout)
            while not predicate():
                if not rclpy.ok() or time.monotonic() >= end:
                    raise RuntimeError('Physical ObjectNav deadline/handshake expired')
                rclpy.spin_once(self, timeout_sec=.03)

        def on_receipt(self, msg):
            receipt = json.loads(msg.data)
            if receipt.get('task_token') == token:
                self.receipt = receipt

        def associate(self, msg):
            if msg.episode_token != token: return
            view.associate(msg.episode_token, msg.observation_id, list(msg.candidate_ids),
                           list(msg.reasons), list(msg.bounds))
            self.readiness()

        def readiness(self):
            ready = view.readiness()
            reliable, conflicts = view.stop_quality()
            self.evidence.publish(ReviewEvidence(episode_token=token, observation_id=view.last_association,
                candidate_ids=[x[0] for x in ready], revisions=[x[1] for x in ready],
                reliable_candidate_ids=reliable, conflicting_candidate_ids=conflicts,
                inspection_candidate_ids=view.inspection_readiness(), crop_candidate_ids=view.crop_ready(),
                comparison_candidate_ids=view.comparison_ready()))

        def inspection_request(self, data):
            self.inspection_ack = None
            self.inspection.publish(Float64MultiArray(data=list(map(float, data))))
            self.wait(lambda: self.inspection_ack == (int(data[0]) if data else 0), 5.)

        def submit(self, result):
            self.readiness(); self.review_ack = None
            self.review.publish(ScoredReviewResult(episode_token=token, observation_id=view.step,
                candidate_id=result[0], decision=result[1], target_confidence=view.qwen_scores[result[0]]))
            self.wait(lambda: self.review_ack == result[0], 5.)

        def capture(self, after_ns=0):
            def available():
                if self.latest is None or self.info is None: return False
                rgb, depth = self.latest
                stamps = [Time.from_msg(m.header.stamp) for m in (rgb, depth)]
                now = self.get_clock().now().nanoseconds
                return (all(t.nanoseconds > after_ns and 0 <= now-t.nanoseconds <= 500_000_000 for t in stamps)
                    and localization_ready(self.localization, stamps[1].nanoseconds, now,
                                           adaptive=args.continuous and args.require_dynamic_depth)
                    and abs(stamps[0].nanoseconds-stamps[1].nanoseconds) <= 40_000_000
                    and self.tf.can_transform(args.world_frame, rgb.header.frame_id, stamps[1])
                    and self.tf.can_transform(args.world_frame, args.base_frame, stamps[1]))
            self.wait(available)
            rgb, depth = self.latest; self.latest = None
            info = self.info
            if (not rgb.header.frame_id or depth.header.frame_id != rgb.header.frame_id or info.header.frame_id != rgb.header.frame_id
                or (rgb.height, rgb.width) != (depth.height, depth.width) or (rgb.width, rgb.height) != (info.width, info.height)
                or info.distortion_model not in ('plumb_bob', 'rational_polynomial', '')
                or info.binning_x > 1 or info.binning_y > 1 or info.roi.x_offset or info.roi.y_offset):
                raise ValueError('RGB-D must be aligned to calibrated color optics')
            stamp = Time.from_msg(depth.header.stamp)
            camera = self.tf.lookup_transform(args.world_frame, rgb.header.frame_id, stamp).transform
            base = self.tf.lookup_transform(args.world_frame, args.base_frame, stamp).transform
            q = camera.rotation
            rotation = quaternion_matrix([q.x, q.y, q.z, q.w])
            b = base.rotation
            br = quaternion_matrix([b.x, b.y, b.z, b.w])
            if abs(br[2, 0]) > .15 or abs(br[2, 1]) > .15:
                raise ValueError('Base is not approximately planar')
            image, metres = rectify_rgbd(self.bridge.imgmsg_to_cv2(rgb, 'rgb8'),
                depth_metres(self.bridge.imgmsg_to_cv2(depth, 'passthrough'), depth.encoding), info.k, info.d)
            frame = WorldFrame(image, metres, np.array(info.k).reshape(3, 3), rotation,
                np.array([camera.translation.x, camera.translation.y, camera.translation.z]),
                np.array([base.translation.x, base.translation.y, math.atan2(br[1, 0], br[0, 0])]),
                stamp.nanoseconds/1e9).validate()
            calibration = (tuple(info.k), tuple(info.d), info.width, info.height)
            if self.calibration is None:
                self.check_planner(info)
                self.calibration = calibration
                # Parameter discovery may outlive image freshness or map
                # startup. Submit a fresh capture after this handshake.
                return self.capture(max(after_ns, stamp.nanoseconds))
            elif calibration != self.calibration:
                raise RuntimeError('Camera calibration changed within task')
            return frame, depth.header.stamp, camera, base

        def check_planner(self, info):
            if not self.parameters.wait_for_service(timeout_sec=5.):
                raise RuntimeError('Physical shared planner unavailable')
            names = ['is_real_world', 'navigation.shared_review', 'navigation.step_sync',
                     'review.choice', 'review.annular', 'review.choice_no_frontier',
                     'map_ros/fx', 'map_ros/fy', 'map_ros/cx', 'map_ros/cy']
            if args.continuous: names.append('navigation.continuous')
            if args.require_stable_approach: names.append('navigation.stabilize_approach')
            if args.require_dynamic_depth: names.append('map_ros/dynamic_depth')
            visual = args.require_dynamic_depth and self.localization.get('source') == 'rgbd'
            if args.require_async_mapping: names.append('map_ros/async_mapping')
            if args.require_horizontal_range_m is not None: names.append('map_ros/horizontal_range_m')
            if args.require_independent_target_range: names.append('map_ros/independent_target_range')
            if args.require_flat_room: names.append('map_ros/flat_room')
            if args.require_visited_radius_m is not None: names.append('map_ros/visited_radius_m')
            if args.require_body_planning: names.append('navigation.body_planning')
            if args.require_compact_body: names.append('navigation.compact_body')
            if args.require_candidate_frontiers: names.append('navigation.candidate_frontiers')
            if args.require_frontier_approach: names.append('navigation.frontier_approach')
            if args.require_unknown_pivot: names.append('navigation.unknown_pivot')
            if args.require_blind_zone_free: names.append('map_ros/blind_zone_free')
            if args.require_supervised_retreat: names.append('navigation.supervised_retreat')
            if args.require_isolated_residuals: names.append('map_ros/isolated_residuals')
            if args.require_frontier_progress_s is not None: names.append('navigation.frontier_progress_s')
            if args.require_height_policy: names.append('map_ros/height_policy')
            if args.require_ground_free: names.append('map_ros/ground_free')
            if args.require_measured_approach: names.append('navigation.measured_approach')
            if args.require_soft_inflation: names.append('navigation.soft_inflation')
            if args.require_strict_inflation:
                names.extend(['navigation.strict_inflation','navigation.soft_inflation','sdf_map.obstacles_inflation'])
            if args.require_turn_replan: names.append('navigation.turn_replan')
            if args.require_directional_replan: names.append('navigation.directional_replan')
            if visual: names.append('navigation.odom_max_age_ms')
            if args.visual_recovery: names.append('navigation.visual_recovery')
            future = self.parameters.call_async(GetParameters.Request(names=names))
            self.wait(future.done, 5.)
            values = future.result().values
            if len(values) != len(names) or not all(v.bool_value for v in values[:6]):
                raise RuntimeError('Wrong planner: physical shared review profile required')
            if args.continuous and not values[10].bool_value: raise RuntimeError('Continuous planner required')
            if args.require_stable_approach and not values[names.index('navigation.stabilize_approach')].bool_value:
                raise RuntimeError('Stable approach unavailable: check the physical planner overlay and launch settings')
            if (args.require_frontier_progress_s is not None and
                    values[names.index('navigation.frontier_progress_s')].double_value!=args.require_frontier_progress_s):
                raise RuntimeError('Planner frontier progress interval does not match the session')
            if (args.require_visited_radius_m is not None and
                    values[names.index('map_ros/visited_radius_m')].double_value!=args.require_visited_radius_m):
                raise RuntimeError('Planner visited radius does not match the session')
            if (args.require_horizontal_range_m is not None and
                    values[names.index('map_ros/horizontal_range_m')].double_value != args.require_horizontal_range_m):
                raise RuntimeError('Planner horizontal range does not match the session')
            if (args.require_height_policy and
                    values[names.index('map_ros/height_policy')].string_value!=args.require_height_policy):
                raise RuntimeError('Physical RGB-D height policy does not match the session')
            if args.require_dynamic_depth and not values[names.index('map_ros/dynamic_depth')].bool_value:
                raise RuntimeError('Dynamic depth clearing unavailable: check the physical planner overlay')
            if args.require_strict_inflation:
                if (not visual or not args.continuous or not values[names.index('navigation.strict_inflation')].bool_value
                        or values[names.index('navigation.soft_inflation')].bool_value
                        or values[names.index('sdf_map.obstacles_inflation')].double_value != .45):
                    raise RuntimeError('Strict 45 cm inflation unavailable')
                # The generic checks below only apply to enabled options.
            for name in ('map_ros/async_mapping','map_ros/ground_free','map_ros/isolated_residuals','navigation.measured_approach',
                         'navigation.turn_replan', 'navigation.directional_replan', 'navigation.soft_inflation',
                         'navigation.body_planning','navigation.supervised_retreat','map_ros/blind_zone_free',
                         'map_ros/independent_target_range','map_ros/flat_room','navigation.compact_body',
                         'navigation.candidate_frontiers','navigation.frontier_approach','navigation.unknown_pivot'):
                if name=='navigation.soft_inflation' and args.require_strict_inflation: continue
                if name in names and not (visual and args.continuous and values[names.index(name)].bool_value):
                    raise RuntimeError('Missing physical RGB-D planner option '+name)
            if visual and values[names.index('navigation.odom_max_age_ms')].integer_value != odometry_age_ms('rgbd', True):
                raise RuntimeError('RGB-D odometry deadline does not match the physical planner')
            if args.visual_recovery and (not visual or not values[-1].bool_value):
                raise RuntimeError('Visual recovery requires a matching planner and direct visual pose')
            actual = [v.double_value for v in values[6:10]]
            if not np.allclose(actual, [info.k[0], info.k[4], info.k[2], info.k[5]], atol=1e-5, rtol=0):
                raise RuntimeError('Planner intrinsics do not match RGB-D calibration')

        def infer(self, captured):
            # Only immutable capture data and local model clients cross threads.
            frame = captured[0]
            masks, scores, labels = proposals(frame.rgb, query, detector, sam, policy['distractors'])
            scene_score = float(itm.cosine(frame.rgb, policy['scene_prompt']))
            if not math.isfinite(scene_score): raise ValueError('Invalid ITM')
            return captured, masks, scores, labels, scene_score

        def observe(self, step, action=None, after_ns=0, prepared=None, paused=False):
            captured, masks, scores, labels, scene_score = prepared or self.infer(self.capture(after_ns))
            frame, stamp, camera, base = captured
            result = view.observe_frame(frame, masks, scores, labels, step, action)
            header = Header(stamp=stamp, frame_id=args.world_frame)
            detections = MultipleMasksWithConfidence(header=header, episode_token=token, observation_id=step)
            for mask, score, label in zip(masks, scores, labels):
                points = mask_points(frame.depth, mask, frame.intrinsic, frame.rotation, frame.translation)
                detections.point_clouds.append(create_cloud_xyz32(header, points))
                detections.confidence_scores.append(score)  # Never min(detector,Qwen).
                detections.label_indices.append(label)
            valid = np.isfinite(frame.depth) & (frame.depth >= .15) & (frame.depth <= 4.9)
            image = self.bridge.cv2_to_imgmsg(np.rint(np.where(valid, frame.depth, 0)/4.99*65535).astype(np.uint16), '16UC1')
            image.header = header
            camera_pose, robot_pose = Odometry(header=header), Odometry(header=header)
            for msg, transform in ((camera_pose, camera), (robot_pose, base)):
                msg.pose.pose.position.x = transform.translation.x
                msg.pose.pose.position.y = transform.translation.y
                msg.pose.pose.position.z = transform.translation.z
                msg.pose.pose.orientation = transform.rotation
            packet = NavigationObservation(episode_token=token, observation_id=step,
                itm_score=scene_score, confidence_threshold=policy['threshold'], depth=image,
                camera_pose=camera_pose, robot_pose=robot_pose, detections=detections)
            if not self.apply.wait_for_service(timeout_sec=5.): raise RuntimeError('Missing observation barrier')

            def send(request, timeout):
                future = self.apply.call_async(request)
                self.wait(future.done, timeout)
                return future.result()

            def wait_for_map(timeout):
                # Before step 0 is committed the executor has not opened CAN.
                # Later, require the planner's fresh-map pause AND stopped feedback.
                if step:
                    since = self.get_clock().now().nanoseconds
                    self.pause.publish(Bool(data=True))
                    self.wait_stopped(timeout, checkpoint_since=since)
                else:
                    until = time.monotonic()+.05
                    self.wait(lambda: time.monotonic() >= until, timeout)
                if not 0 <= time.time()-frame.stamp <= 30.:
                    raise RuntimeError('Expired perception while waiting for RGB-D occupancy')

            retries = apply_observation(ApplyObservation.Request(observation=packet), send,
                wait_for_map if args.continuous and args.require_dynamic_depth else None,
                recovery_seconds=args.recovery_seconds+1. if args.visual_recovery else 1.)
            self.wait(lambda: view.last_association == step)
            (args.output/f'observation-{step:06d}.json').write_text(json.dumps(dict(
                task_token=token, observation_id=step, capture_stamp=frame.stamp,
                base_pose=frame.base_pose.tolist(), detector_scores=scores, map_retries=retries,
                candidate_ids=[e['candidate'] for e in view.latest_rows]), indent=2)+'\n')
            if result is not None:
                self.inspection_request([]); self.submit(result)
            if retries and step and not paused:
                self.pause.publish(Bool(data=False))

        def wait_stopped(self, timeout=4., checkpoint_since=None):
            def stopped():
                route, status = self.continuous_route, self.continuous_status
                if route is None or status is None: return False
                stamp = Time.from_msg(status.header.stamp).nanoseconds
                if checkpoint_since is not None:
                    if (route.reason != 'perception_checkpoint' or stamp <= checkpoint_since
                            or Time.from_msg(route.header.stamp).nanoseconds <= checkpoint_since):
                        return False
                return (route.episode_token == status.episode_token == token and route.mode == 0
                    and route.route_id == status.route_id and status.stopped
                    and 0 <= self.get_clock().now().nanoseconds-stamp <= 300_000_000)
            self.wait(stopped, timeout)

        def continuous_run(self):
            from .continuous_control import InferenceSlot
            slot = InferenceSlot()
            step = 0
            while time.monotonic() < self.deadline:
                rclpy.spin_once(self, timeout_sec=.02)
                if self.actions:
                    action = self.actions.popleft()
                    if action == 0: return
                    self.wait_stopped()
                    # A review request freezes its observation lineage. Do not
                    # commit an in-flight newer exposure beneath that request.
                    if slot.thread is not None:
                        self.wait(slot.ready, max(.01, 30-(time.monotonic()-slot.started)))
                        slot.take()
                    if action in (6, 11):
                        step += 1
                        self.observe(step, after_ns=self.get_clock().now().nanoseconds)
                    if action == 11 or (action == 6 and view.active is None):
                        self.state_pub.publish(Int32(data=2))
                    elif action in (6, 7, 8, 9, 10):
                        self.dispatch(action, step)
                    else:
                        raise RuntimeError('Discrete motion received in continuous mode')
                    continue
                if slot.thread is None:
                    captured = self.capture()
                    # Capture pumps ROS: a semantic checkpoint can arrive here.
                    if self.actions: continue
                    slot.start(lambda captured=captured: self.infer(captured))
                elif slot.ready():
                    prepared = slot.take()
                    if time.time()-prepared[0][0].stamp > 30.:
                        raise RuntimeError('Perception result exceeded 30 s age limit')
                    paused = view.active is not None
                    if paused:
                        self.pause.publish(Bool(data=True)); self.wait_stopped()
                    step += 1
                    self.observe(step, prepared=prepared, paused=paused)
                    if paused: self.pause.publish(Bool(data=False))
                elif time.monotonic()-slot.started > 30.:
                    raise RuntimeError('Local inference timed out during navigation')
            raise RuntimeError('Continuous ObjectNav deadline')

        def dispatch(self, action, step):
            if action == 8:
                self.wait(lambda: self.review_target is not None, 5.)
                target, self.review_target = self.review_target, None
                decision = view.begin(target)
                if decision is None: self.inspection_request(view.request())
                else: self.submit(decision)
            elif action in (6, 7, 10):
                decision = view.finish_inspection(action == 6, initial_unavailable=action == 10)
                self.inspection_request([])
                if decision is None: self.inspection_request(view.request())
                else: self.submit(decision)
            elif action == 9:
                self.wait(lambda: self.comparison is not None, 5.)
                msg, self.comparison = self.comparison, None
                msg.selected_candidate = view.compare(list(msg.candidate_ids), msg.request_id,
                    msg.episode_token, msg.observation_id, reason=msg.reason)
                self.comparison_ack = None; self.compare.publish(msg)
                self.wait(lambda: self.comparison_ack == msg, 5.)
            elif action in (1, 2, 3):
                if not args.navigate: raise RuntimeError('Motion requests are disabled')
                self.wait(lambda: self.motion.get_subscription_count() == 1, 3.)
                step += 1
                request = dict(task_token=token, request_id=step, action=action,
                    forward_m=.25 if action == 1 else 0.,
                    yaw_rad=math.pi/10 if action == 2 else -math.pi/10 if action == 3 else 0.,
                    max_linear_m_s=.03, max_angular_rad_s=.1, max_duration_s=15.,
                    issued_ns=self.get_clock().now().nanoseconds)
                self.state_pub.publish(Int32(data=1))
                self.receipt = None
                self.motion.publish(String(data=json.dumps(request)))
                self.wait(lambda: self.receipt is not None, 18.)
                capture_after = validate_action_receipt(request, self.receipt)
                (args.output/f'action-{step:06d}.json').write_text(json.dumps(
                    dict(request=request, receipt=self.receipt), indent=2)+'\n')
                self.observe(step, action, after_ns=capture_after)
            else:
                raise RuntimeError('Unsupported physical action (camera pitch is fixed)')
            self.state_pub.publish(Int32(data=2))
            return step

    rclpy.init()
    node = Transport()
    try:
        node.observe(0)
        if args.navigate:
            node.wait(lambda: node.state == 1)
            if args.continuous:
                # The executor only opens CAN after the first applied observation.
                # Keep pumping ROS heartbeats while it checks stationary feedback.
                node.wait_stopped(timeout=10.)
            node.trigger.publish(PoseStamped())
            if args.continuous:
                node.continuous_run()
            else:
                step = 0
                while True:
                    node.wait(lambda: bool(node.actions), timeout=30.)
                    action = node.actions.popleft()
                    if action == 0: break
                    step = node.dispatch(action, step)
        (args.output/'result.json').write_text(json.dumps(dict(
            state='planner_stopped' if args.navigate else 'stationary_observation_applied',
            planner_result=node.planner_result, continuous=args.continuous, task_token=token, reviewed_objects=view.histories,
            step_budget_fallback=False), default=lambda value: list(value) if isinstance(value, set) else str(value), indent=2)+'\n')
    except Exception as exc:
        (args.output/'error.json').write_text(json.dumps(dict(error=type(exc).__name__, message=str(exc), step=view.step))+'\n')
        raise
    finally:
        if rclpy.ok():
            node.stop.publish(Empty()); node.traj_stop.publish(Empty())
            # Allow STOP to leave DDS before tearing down this participant.
            rclpy.spin_once(node, timeout_sec=.1)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


def main(argv=None):
    args = arguments(argv)
    if not args.run:
        print(json.dumps(dict(mode='preview', target=args.target, detector_text=args.detector_text,
            shared_review='Q8-C2-semantic-v2', inspection_deadline=None,
            step_budget_fallback=False, starts_motion=False), ensure_ascii=False))
        return 0
    run(args)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
