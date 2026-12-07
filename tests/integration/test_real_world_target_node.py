"""ROS transport test with synthetic RGB-D/TF and mocked models; no motion nodes."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped, PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from std_msgs.msg import String, Float64, Empty, Int32
from plan_env.msg import MultipleMasksWithConfidence
from trajectory_manager.msg import PolyTraj
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.duration import Duration
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]

CHILD = r'''
import sys
from types import ModuleType, SimpleNamespace
import numpy as np
from vlm import qwen_review

class Reviewer:
    def __init__(self,*a,**kw): pass
    def review_images(self, images, target):
        assert target == '靠窗的红色椅子'
        assert len(images) == 2
        return dict(decision='confirmed', answer=dict(decision='confirmed', quality='adequate',
            target_confidence=.95, visible_category='chair', reason='mock visible match'))
qwen_review.QwenReviewer = Reviewer

class Detector:
    def predict(self, rgb, **kw):
        assert kw['caption'] == 'red chair.'
        return SimpleNamespace(boxes=np.array([[.1,.1,.9,.9]]), logits=[.9], phrases=['chair'])
class Segmentor:
    def segment_bbox(self,rgb,box): return np.ones(rgb.shape[:2],bool)
class ITM:
    def cosine(self,*a): return .5
for name, key, value in [('vlm.detector.grounding_dino','GroundingDINOClient',Detector),
                         ('vlm.segmentor.sam','MobileSAMClient',Segmentor),
                         ('vlm.itm.blip2itm','BLIP2ITMClient',ITM)]:
    mod=ModuleType(name);setattr(mod,key,value);sys.modules[name]=mod
from real_world_test_example.target_node import main
main(['--target','靠窗的红色椅子','--detector-text','red chair','--run','--output',sys.argv[1],
      '--rgb-topic','/test/real/rgb','--depth-topic','/test/real/depth','--info-topic','/test/real/info']+sys.argv[2:])
'''


class TestRealTargetNode(unittest.TestCase):
    def test_physical_point_goal_failure_stops_without_empty_or_stale_trajectory(self):
        with tempfile.TemporaryDirectory(prefix='apexnav-point-failure-') as tmp:
            with (Path(tmp)/'planner.log').open('w+') as log:
                child = subprocess.Popen(['ros2', 'launch', 'exploration_manager',
                    'target_search_planner.launch.py', 'odom_topic:=/test/point/odom',
                    'fx:=20.0', 'fy:=20.0', 'cx:=16.0', 'cy:=12.0'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                rclpy.init(); node=rclpy.create_node('test_physical_point_failure')
                try:
                    stops, states, trajectories = [], [], []
                    node.create_subscription(Empty, '/traj_server/stop', stops.append, 10)
                    node.create_subscription(Int32, '/ros/state', lambda msg: states.append(msg.data), 10)
                    node.create_subscription(PolyTraj, '/planning/trajectory', trajectories.append, 10)
                    odom_pub=node.create_publisher(Odometry, '/test/point/odom', 10)
                    confidence=node.create_publisher(Float64, '/detector/confidence_threshold', 10)
                    goal_pub=node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
                    deadline=time.monotonic()+10
                    while 1 not in states and time.monotonic()<deadline:
                        self.assertIsNone(child.poll())
                        msg=Odometry(); msg.header.stamp=node.get_clock().now().to_msg()
                        msg.header.frame_id='world'; msg.child_frame_id='base_link'
                        msg.pose.pose.orientation.w=1.; odom_pub.publish(msg)
                        confidence.publish(Float64(data=.5)); rclpy.spin_once(node, timeout_sec=.05)
                    self.assertIn(1, states)
                    # Empty/unknown map must fail planning, not emit an empty or old trajectory.
                    for kind in ('unreachable', 'nonfinite', 'wrong_frame', 'invalid_quaternion'):
                        with self.subTest(kind=kind):
                            before=len(stops)
                            goal=PoseWithCovarianceStamped(); goal.header.frame_id='world'
                            goal.header.stamp=node.get_clock().now().to_msg()
                            goal.pose.pose.position.x=float('nan') if kind=='nonfinite' else 1.
                            goal.pose.pose.orientation.w=0. if kind=='invalid_quaternion' else 1.
                            if kind=='wrong_frame': goal.header.frame_id='camera_optical'
                            goal_pub.publish(goal); deadline=time.monotonic()+5
                            while len(stops)==before and not trajectories and time.monotonic()<deadline:
                                self.assertIsNone(child.poll()); rclpy.spin_once(node, timeout_sec=.05)
                            self.assertFalse(trajectories, 'Failed/invalid goal published a trajectory')
                            self.assertGreater(len(stops), before, 'Failed/invalid goal did not stop')
                    self.assertNotIn('trajectory_server_node', node.get_node_names())
                finally:
                    node.destroy_node(); rclpy.shutdown()
                    if child.poll() is None: os.killpg(child.pid, signal.SIGINT)
                    try: child.wait(timeout=8)
                    except subprocess.TimeoutExpired: os.killpg(child.pid, signal.SIGKILL); child.wait()

    def test_physical_fsm_finish_publishes_stop_without_an_executor(self):
        with tempfile.TemporaryDirectory(prefix='apexnav-real-finish-') as tmp:
            with (Path(tmp)/'planner.log').open('w+') as log:
                child = subprocess.Popen(['ros2', 'launch', 'exploration_manager',
                    'target_search_planner.launch.py', 'odom_topic:=/test/finish/odom',
                    'fx:=20.0', 'fy:=20.0', 'cx:=16.0', 'cy:=12.0'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                rclpy.init(); node=rclpy.create_node('test_physical_finish')
                try:
                    stops, states = [], []
                    node.create_subscription(Empty, '/traj_server/stop', stops.append, 10)
                    node.create_subscription(Int32, '/ros/state', lambda msg: states.append(msg.data), 10)
                    odom_pub=node.create_publisher(Odometry, '/test/finish/odom', 10)
                    confidence=node.create_publisher(Float64, '/detector/confidence_threshold', 10)
                    trigger=node.create_publisher(PoseStamped, '/move_base_simple/goal', 10)
                    deadline=time.monotonic()+15
                    while not stops and time.monotonic()<deadline:
                        self.assertIsNone(child.poll())
                        msg=Odometry(); msg.header.stamp=node.get_clock().now().to_msg()
                        msg.header.frame_id='world'; msg.child_frame_id='base_link'
                        msg.pose.pose.orientation.w=1.; odom_pub.publish(msg)
                        confidence.publish(Float64(data=.5))
                        if 1 in states: trigger.publish(PoseStamped())
                        rclpy.spin_once(node, timeout_sec=.05)
                    log.flush(); log.seek(0)
                    self.assertTrue(stops, log.read()[-4000:])
                    self.assertIn(1, states)  # WAIT_TRIGGER reached before an explicit synthetic trigger.
                    self.assertNotIn('trajectory_server_node', node.get_node_names())
                finally:
                    node.destroy_node(); rclpy.shutdown()
                    if child.poll() is None: os.killpg(child.pid, signal.SIGINT)
                    try: child.wait(timeout=10)
                    except subprocess.TimeoutExpired: os.killpg(child.pid, signal.SIGKILL); child.wait()

    def test_rgbd_tf_produces_full_target_matches_without_motion_publishers(self):
        self.check_target(False)

    def test_external_sensor_stream_owns_map_without_duplicate_publishers(self):
        self.check_target(True)

    def check_target(self, external):
        with tempfile.TemporaryDirectory(prefix='apexnav-target-ros-') as tmp:
            with open(Path(tmp) / 'child.log', 'w+') as log:
                child = subprocess.Popen([sys.executable, '-c', CHILD, str(Path(tmp) / 'run')]
                    + (['--external-map-publisher'] if external else []),
                    cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                rclpy.init()
                node = rclpy.create_node('test_real_target_input')
                try:
                    clouds, statuses = [], []
                    node.create_subscription(MultipleMasksWithConfidence, '/detector/clouds_with_scores', clouds.append, 10)
                    node.create_subscription(String, '/real_world/target_status',
                        lambda msg: statuses.append(json.loads(msg.data)),
                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                    rgb_pub = node.create_publisher(Image, '/test/real/rgb', qos_profile_sensor_data)
                    depth_pub = node.create_publisher(Image, '/test/real/depth', qos_profile_sensor_data)
                    info_pub = node.create_publisher(CameraInfo, '/test/real/info', qos_profile_sensor_data)
                    tf = StaticTransformBroadcaster(node)
                    pose = TransformStamped()
                    pose.header.frame_id, pose.child_frame_id = 'world', 'test_color_optical'
                    pose.header.stamp = node.get_clock().now().to_msg()
                    pose.transform.translation.x = 1.
                    pose.transform.rotation.w = 1.
                    tf.sendTransform(pose)
                    bridge = CvBridge()
                    deadline = time.monotonic() + 25
                    depth_stamps = set()
                    while not clouds and time.monotonic() < deadline:
                        self.assertIsNone(child.poll(), 'target node exited; see child log')
                        rgb = bridge.cv2_to_imgmsg(np.zeros((24, 32, 3), np.uint8), 'rgb8')
                        rgb.header.stamp, rgb.header.frame_id = node.get_clock().now().to_msg(), pose.child_frame_id
                        depth = bridge.cv2_to_imgmsg(np.full((24, 32), 1000, np.uint16), '16UC1')
                        depth.header.frame_id = rgb.header.frame_id
                        depth.header.stamp = (Time.from_msg(rgb.header.stamp)-Duration(seconds=.02)).to_msg()
                        depth_stamps.add(Time.from_msg(depth.header.stamp).nanoseconds)
                        info = CameraInfo(header=rgb.header, width=32, height=24,
                            distortion_model='plumb_bob', d=[0.] * 5,
                            k=[20., 0., 16., 0., 20., 12., 0., 0., 1.])
                        info_pub.publish(info); rgb_pub.publish(rgb); depth_pub.publish(depth)
                        rclpy.spin_once(node, timeout_sec=.1)
                    if not clouds:
                        log.flush();log.seek(0)
                        self.fail('No target clouds: ' + log.read()[-4000:])
                    self.assertEqual(len(clouds[0].point_clouds), 1)
                    self.assertEqual(clouds[0].header.frame_id, 'world')
                    self.assertIn(Time.from_msg(clouds[0].header.stamp).nanoseconds, depth_stamps)
                    self.assertGreater(clouds[0].episode_token, 0)
                    self.assertEqual(list(clouds[0].label_indices), [0])
                    self.assertAlmostEqual(clouds[0].confidence_scores[0], .9, places=5)
                    self.assertTrue(any(s['target'] == '靠窗的红色椅子' for s in statuses))
                    self.assertTrue(all(not s['step_budget_fallback'] for s in statuses))
                    publishers = node.get_publisher_names_and_types_by_node('real_world_target', '/')
                    topics = {name for name, _ in publishers}
                    self.assertFalse(topics & {'/cmd_vel', '/planning/trajectory', '/move_base_simple/goal'})
                    self.assertEqual('/real_world/sensor_pose' in topics, not external)
                    self.assertEqual('/real_world/normalized_depth' in topics, not external)
                finally:
                    node.destroy_node(); rclpy.shutdown()
                    if child.poll() is None:
                        os.killpg(child.pid, signal.SIGINT)
                    try:
                        child.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL); child.wait()

    def test_physical_launch_and_mapper_drop_invalid_depth_without_stale_points(self):
        with tempfile.TemporaryDirectory(prefix='apexnav-real-planner-') as tmp:
            with open(Path(tmp) / 'planner.log', 'w+') as log:
                child = subprocess.Popen(['ros2', 'launch', 'exploration_manager',
                    'target_search_planner.launch.py', 'odom_topic:=/test/localization',
                    'fx:=20.0', 'fy:=20.0', 'cx:=16.0', 'cy:=12.0'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                rclpy.init()
                node = rclpy.create_node('test_physical_target_planner')
                try:
                    client = node.create_client(GetParameters, '/exploration_node/get_parameters')
                    if not client.wait_for_service(timeout_sec=20.):
                        log.flush(); log.seek(0)
                        self.fail('Planner unavailable: ' + log.read()[-4000:])
                    future = client.call_async(GetParameters.Request(
                        names=['is_real_world', 'map_ros/fx', 'map_ros/fy', 'map_ros/cx', 'map_ros/cy',
                               'kino_astar.length', 'kino_astar.width', 'optimizer.max_vel',
                               'sdf_map.obstacles_inflation', 'map_ros/filter_min_height']))
                    rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
                    values = future.result().values
                    self.assertTrue(values[0].bool_value)
                    self.assertEqual([v.double_value for v in values[1:5]], [20., 20., 16., 12.])
                    self.assertEqual([v.double_value for v in values[5:]], [.4275, .416, .03, .35, .03])
                    topics = {name for name, _ in node.get_subscriber_names_and_types_by_node('exploration_node', '/')}
                    self.assertTrue({'/test/localization', '/real_world/sensor_pose',
                                     '/real_world/normalized_depth'} <= topics)
                    self.assertNotIn('/habitat/odom', topics)
                    self.assertNotIn('traj_server_node', node.get_node_names())
                    clouds = []
                    node.create_subscription(PointCloud2, '/grid_map/depth_cloud', clouds.append, 10)
                    pose_pub = node.create_publisher(Odometry, '/real_world/sensor_pose', 10)
                    depth_pub = node.create_publisher(Image, '/real_world/normalized_depth', 10)
                    # Different resolutions, then an invalid frame: no fixed buffer
                    # overflow, no ghost points from the preceding valid image.
                    for height, width, raw in ((24, 32, 13133), (482, 642, 13133), (24, 32, 0)):
                        image = CvBridge().cv2_to_imgmsg(np.full((height, width), raw, np.uint16), '16UC1')
                        pose = Odometry()
                        pose.pose.pose.orientation.w = 1.
                        pose.pose.pose.position.z = 1.
                        expected = (height - 4) * (width - 4) if raw else 0
                        clouds.clear()
                        deadline = time.monotonic() + 8
                        while not any(m.width * m.height == expected for m in clouds) and time.monotonic() < deadline:
                            self.assertIsNone(child.poll())
                            image.header.stamp = node.get_clock().now().to_msg()
                            image.header.frame_id = 'test_color_optical'
                            pose.header.stamp, pose.header.frame_id = image.header.stamp, 'world'
                            pose_pub.publish(pose); depth_pub.publish(image)
                            rclpy.spin_once(node, timeout_sec=.1)
                        self.assertTrue(any(m.width * m.height == expected for m in clouds),
                                        f'Mapper did not publish {expected} current-frame points')
                finally:
                    node.destroy_node(); rclpy.shutdown()
                    if child.poll() is None:
                        os.killpg(child.pid, signal.SIGINT)
                    try:
                        child.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid, signal.SIGKILL); child.wait()


if __name__ == '__main__':
    unittest.main()
