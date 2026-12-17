"""Physical ObjectNav ROS interfaces using synthetic sensors and mocked models.

One test uses the rebuilt C++ mapper/FSM. One drives the complete Python review,
inspection/fallback, action receipt, post-motion observation and joint-review
handshakes with a deterministic planner peer. No CAN, laser or external API.
"""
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
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, Empty, Float64MultiArray, Int32, String
from tf2_ros import TransformBroadcaster
from plan_env.msg import DetectionAssociation, ReviewEvidence, ScoredReviewResult, ContinuousRoute, ContinuousStatus
from plan_env.srv import ApplyObservation

ROOT=Path(__file__).resolve().parents[2]
PREFIX='/real_world/objectnav/'
CHILD=r'''
import sys
from types import ModuleType, SimpleNamespace
import numpy as np
from vlm import qwen_review
class Reviewer:
    def __init__(self,*a,**kw): pass
    def __call__(self,image,target):
        assert target=='桌子上的书包' and image.shape==(256,256,3)
        return dict(decision='uncertain',answer=dict(decision='uncertain',quality='adequate',target_confidence=.4))
    def review_images(self,images,target):
        assert target=='桌子上的书包' and 1<=len(images)<=5
        return dict(decision='confirmed',answer=dict(decision='confirmed',quality='adequate',target_confidence=.55))
    def compare_candidates(self,*a,**kw): raise AssertionError('not expected in single-object fixture')
qwen_review.QwenReviewer=Reviewer
class Detector:
    def predict(self,rgb,**kw):
        assert kw['caption']=='backpack.'
        return SimpleNamespace(boxes=np.array([[.375,.375,.625,.625]]),logits=[.8],phrases=['backpack'])
class Segmentor:
    def segment_bbox(self,rgb,box): return np.ones(rgb.shape[:2],bool)
class ITM:
    def cosine(self,*a): return .5
for name,key,value in [('vlm.detector.grounding_dino','GroundingDINOClient',Detector),
                      ('vlm.segmentor.sam','MobileSAMClient',Segmentor),
                      ('vlm.itm.blip2itm','BLIP2ITMClient',ITM)]:
    module=ModuleType(name);setattr(module,key,value);sys.modules[name]=module
from real_world_test_example.objectnav_node import main
main(['--target','桌子上的书包','--detector-text','backpack','--run','--output',sys.argv[1],
      '--rgb-topic','/test/shared/rgb','--depth-topic','/test/shared/depth','--info-topic','/test/shared/info']+sys.argv[2:])
'''


def terminate(process):
    if process and process.poll() is None:
        os.killpg(process.pid,signal.SIGINT)
        try: process.wait(timeout=10)
        except subprocess.TimeoutExpired: os.killpg(process.pid,signal.SIGKILL); process.wait()


class PhysicalObjectNavROS(unittest.TestCase):
    def test_real_shared_cpp_initial_observation_without_simulator(self):
        self.exercise(real=True)

    def test_review_inspect_move_receipt_joint_review_roundtrip(self):
        self.exercise(real=False)

    def test_real_fixed_camera_starts_with_base_turn_not_pitch(self):
        self.exercise(real=True, initial_motion=True)

    def test_continuous_async_inference_keeps_ros_live_and_retains_review_inspection(self):
        self.exercise(real=False,continuous=True)

    def test_map_delay_pauses_and_reuses_exact_observation_once(self):
        self.exercise(real=False,continuous=True,map_delay=True)

    def exercise(self,real,initial_motion=False,continuous=False,map_delay=False):
        with tempfile.TemporaryDirectory(prefix='apexnav-shared-') as directory:
            root=Path(directory); output=root/'run'
            with (root/'planner.log').open('w+') as planner_log, (root/'child.log').open('w+') as log:
                planner=None; child=None
                if real:
                    planner=subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                        'fx_:=64.0','fy_:=64.0','cx_:=64.0','cy_:=64.0','occupancy_source:=depth'],stdout=planner_log,stderr=subprocess.STDOUT,start_new_session=True)
                rclpy.init(); node=rclpy.create_node('test_physical_input' if real else 'exploration_node')
                try:
                    bridge=CvBridge(); broadcaster=TransformBroadcaster(node)
                    rgb_pub=node.create_publisher(Image,'/test/shared/rgb',qos_profile_sensor_data)
                    depth_pub=node.create_publisher(Image,'/test/shared/depth',qos_profile_sensor_data)
                    info_pub=node.create_publisher(CameraInfo,'/test/shared/info',qos_profile_sensor_data)
                    status_pub=node.create_publisher(String,'/real_world/localization_status',10)
                    observations=[]; reviews=[]; requests=[]; stops=[]; readiness=[]; heartbeats=[]
                    node.create_subscription(Empty,PREFIX+'stop',stops.append,10)
                    node.create_subscription(ReviewEvidence,PREFIX+'review_evidence',readiness.append,10)
                    state=dict(stage=0, token=None, latest_inspection=[], x=0., last_action=None)
                    if not real:
                        for name in ('is_real_world','navigation.shared_review','navigation.step_sync','review.choice','review.annular','review.choice_no_frontier'):
                            node.declare_parameter(name,True)
                        if continuous:
                            node.declare_parameter('navigation.continuous',True)
                            node.declare_parameter('navigation.stabilize_approach',True)
                            node.declare_parameter('map_ros/dynamic_depth',map_delay)
                        for name in ('fx','fy','cx','cy'): node.declare_parameter('map_ros/'+name,64.)
                        assoc=node.create_publisher(DetectionAssociation,'/detector/associations',10)
                        action=node.create_publisher(Int32,PREFIX+'plan_action',10)
                        target=node.create_publisher(Float64MultiArray,PREFIX+'review_target',10)
                        review_ack=node.create_publisher(Int32,PREFIX+'review_ack',10)
                        inspection_ack=node.create_publisher(Int32,PREFIX+'inspection_ack',10)
                        receipt=node.create_publisher(String,PREFIX+'action_receipt',10)
                        ros_state=node.create_publisher(Int32,'/ros/state',10)
                        node.create_timer(.1,lambda: ros_state.publish(Int32(data=1)))
                        if continuous:
                            routes=node.create_publisher(ContinuousRoute,PREFIX+'route',1)
                            statuses=node.create_publisher(ContinuousStatus,PREFIX+'continuous_status',1)
                            node.create_subscription(String,PREFIX+'heartbeat',heartbeats.append,100)
                            pauses=[]
                            node.create_subscription(Bool,PREFIX+'perception_pause',lambda msg: pauses.append(msg.data),10)
                            def held():
                                if state['token'] is None:return
                                route=ContinuousRoute(episode_token=state['token'],route_id=1,mode=0)
                                if pauses and pauses[-1]:
                                    route.reason='perception_checkpoint'
                                route.header.frame_id='world';route.header.stamp=node.get_clock().now().to_msg()
                                routes.publish(route)
                                # Hold back stationary acknowledgement even after the first
                                # observation has been applied. No trigger is allowed yet.
                                ready=time.monotonic()-state.setdefault('hold_start',time.monotonic())>.6
                                statuses.publish(ContinuousStatus(header=route.header,episode_token=state['token'],route_id=1,stopped=ready))
                            node.create_timer(.05,held)
                        def apply(request,response):
                            f=request.observation; state['token']=f.episode_token
                            response.episode_token=f.episode_token;response.observation_id=f.observation_id
                            if map_delay and f.observation_id==1:
                                if 'rejected' not in state:
                                    state['rejected']=f
                                    response.reason='waiting for fresh RGB-D occupancy'
                                    return response
                                self.assertTrue(pauses[-1])
                                self.assertEqual(state['rejected'].depth.header.stamp,f.depth.header.stamp)
                                self.assertEqual(state['rejected'].detections.confidence_scores,f.detections.confidence_scores)
                            observations.append(f)
                            response.accepted=True;response.reason='applied'
                            assoc.publish(DetectionAssociation(episode_token=f.episode_token,observation_id=f.observation_id,
                                candidate_ids=[1],reasons=['assigned'],bounds=[1.5,-.5,2.5,.5]))
                            if continuous and f.observation_id==1: action.publish(Int32(data=6))
                            return response
                        node.create_service(ApplyObservation,PREFIX+'apply_observation',apply)
                        def send_review(phase):
                            target.publish(Float64MultiArray(data=[1.,.7,.5,2.,0.,1.,1.5,-.5,2.5,.5,phase]))
                            action.publish(Int32(data=8))
                        def triggered(_):
                            if continuous:
                                self.assertIn('hold_start',state)
                                self.assertGreaterEqual(time.monotonic()-state['hold_start'],.6)
                            send_review(3.)
                        node.create_subscription(PoseStamped,'/move_base_simple/goal',triggered,10)
                        def reviewed(msg):
                            reviews.append(msg); review_ack.publish(Int32(data=msg.candidate_id))
                        node.create_subscription(ScoredReviewResult,PREFIX+'scored_review_result',reviewed,10)
                        def inspect(msg):
                            if msg.data: state['latest_inspection']=list(msg.data)
                            inspection_ack.publish(Int32(data=int(msg.data[0]) if msg.data else 0))
                        node.create_subscription(Float64MultiArray,PREFIX+'inspection_request',inspect,10)
                        def finished(msg):
                            if msg.data!=2:return
                            stage=state['stage'];state['stage']+=1
                            if stage==0: send_review(4.)
                            elif continuous and stage==1:
                                state['x']=.25  # Synthetic motion while async RGB-D inference runs.
                            elif continuous:
                                action.publish(Int32(data=0))
                            elif stage==1:
                                state['last_action']=10 if len(state['latest_inspection'])==8 else 1
                                action.publish(Int32(data=state['last_action']))
                            elif stage==2:
                                action.publish(Int32(data=1 if state['last_action']==10 else 6))
                            elif stage==3:
                                action.publish(Int32(data=6 if state['last_action']==10 else 0))
                            else: action.publish(Int32(data=0))
                        node.create_subscription(Int32,PREFIX+'state',finished,10)
                        def moved(msg):
                            value=json.loads(msg.data); requests.append(value);state['x']=.25
                            receipt.publish(String(data=json.dumps({k:value[k] for k in ('task_token','request_id','action')}|dict(
                                status='completed',stopped=True,pose_source='rgbd_lidar',stamp_ns=node.get_clock().now().nanoseconds))))
                        node.create_subscription(String,PREFIX+'action_request',moved,10)
                    child_code = CHILD
                    if continuous:
                        child_code = CHILD.replace("        assert kw['caption']", "        import time;time.sleep(1.2)\n        assert kw['caption']")
                    if initial_motion:
                        # No target is visible: the actual C++ initial scan must
                        # issue a base turn. Refuse the synthetic receipt to end
                        # here without sending any hardware command.
                        child_code = CHILD.replace("np.array([[.375,.375,.625,.625]]),logits=[.8],phrases=['backpack']",
                            "np.empty((0,4)),logits=[],phrases=[]")
                        refused=node.create_publisher(String,PREFIX+'action_receipt',10)
                        def first_request(msg):
                            value=json.loads(msg.data);requests.append(value)
                            refused.publish(String(data=json.dumps(value|dict(status='failed',stopped=True))))
                        node.create_subscription(String,PREFIX+'action_request',first_request,10)
                    child=subprocess.Popen([sys.executable,'-c',child_code,str(output)]+([] if real and not initial_motion else ['--navigate'])+(['--continuous','--require-stable-approach'] if continuous else [])+(['--require-dynamic-depth'] if map_delay else []),
                        cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    deadline=time.monotonic()+40
                    while child.poll() is None and time.monotonic()<deadline:
                        now=node.get_clock().now();stamp=now.to_msg()
                        camera=TransformStamped();camera.header.frame_id='world';camera.child_frame_id='test_shared_optical'
                        camera.header.stamp=stamp;camera.transform.translation.x=state['x'];camera.transform.translation.z=.76
                        q=camera.transform.rotation;q.x=-.5;q.y=.5;q.z=-.5;q.w=.5
                        base=TransformStamped();base.header.frame_id='world';base.child_frame_id='base_link'
                        base.header.stamp=stamp;base.transform.translation.x=state['x'];base.transform.rotation.w=1.
                        broadcaster.sendTransform([camera,base])
                        rgb=bridge.cv2_to_imgmsg(np.full((128,128,3),100,np.uint8),'rgb8')
                        rgb.header.stamp=stamp;rgb.header.frame_id=camera.child_frame_id
                        depth=bridge.cv2_to_imgmsg(np.full((128,128),int(1000*(2-state['x'])),np.uint16),'16UC1');depth.header=rgb.header
                        info=CameraInfo(header=rgb.header,width=128,height=128,distortion_model='plumb_bob',d=[0.]*5,
                            k=[64.,0.,64.,0.,64.,64.,0.,0.,1.])
                        status_pub.publish(String(data=json.dumps(dict(state='tracking',source='rgbd_lidar',stamp_ns=now.nanoseconds))))
                        info_pub.publish(info);depth_pub.publish(depth);rgb_pub.publish(rgb)
                        rclpy.spin_once(node,timeout_sec=.01)
                        time.sleep(.01)
                    log.flush();log.seek(0)
                    if initial_motion:
                        self.assertEqual(child.poll(),1,log.read()[-7000:])
                        self.assertEqual([r['action'] for r in requests],[2])
                        self.assertAlmostEqual(requests[0]['yaw_rad'],np.pi/10)
                        self.assertTrue((output/'error.json').exists())
                        return
                    self.assertEqual(child.poll(),0,log.read()[-7000:])
                    result=json.loads((output/'result.json').read_text())
                    self.assertFalse(result['step_budget_fallback'])
                    self.assertTrue(readiness)
                    if continuous:
                        if map_delay:
                            self.assertEqual(json.loads((output/'observation-000001.json').read_text())['map_retries'],1)
                            self.assertEqual(sum(f.observation_id==1 for f in observations),1)
                            self.assertFalse(pauses[-1])
                        self.assertGreater(len(heartbeats),10)
                        self.assertGreaterEqual(len(observations),2)
                        self.assertGreater(observations[-1].robot_pose.pose.pose.position.x,.2)
                        self.assertFalse(requests)
                        self.assertTrue(reviews)
                        return
                    if real:
                        self.assertEqual(result['state'],'stationary_observation_applied')
                        self.assertIn(1,readiness[-1].candidate_ids)
                        self.assertIn(1,readiness[-1].crop_candidate_ids)
                        planner_log.flush();planner_log.seek(0);text=planner_log.read()
                        self.assertIn('[Observation applied]',text)
                        self.assertIn('physical sensor/action adapters',text)
                        self.assertNotIn('trajectory_server_node',node.get_node_names())
                    else:
                        self.assertEqual(result['state'],'planner_stopped')
                        self.assertEqual([f.observation_id for f in observations],[0,1])
                        self.assertEqual(len(requests),1)
                        self.assertEqual(requests[0]['forward_m'],.25)
                        self.assertEqual([r.decision for r in reviews],[2,1])
                        self.assertAlmostEqual(reviews[-1].target_confidence,.55,places=5)
                        self.assertAlmostEqual(observations[-1].detections.confidence_scores[0],.8,places=5)
                        self.assertAlmostEqual(observations[-1].robot_pose.pose.pose.position.x,.25)
                        self.assertEqual(result['reviewed_objects']['1']['calls'],2)
                        events=[json.loads(row) for path in output.rglob('events.jsonl') for row in path.read_text().splitlines()]
                        self.assertEqual(len([e for e in events if e['event']=='verification']),2)
                        self.assertTrue((output/'action-000001.json').exists())
                finally:
                    terminate(child);terminate(planner)
                    node.destroy_node();rclpy.shutdown()
