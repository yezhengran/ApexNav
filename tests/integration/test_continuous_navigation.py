"""Actual shared C++ FSM and streaming executor, synthetic sensors/CAN only."""
import copy
import json
import math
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
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import Image, LaserScan
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, Bool, Int32, String, Empty
from visualization_msgs.msg import Marker
from plan_env.msg import (NavigationObservation, ContinuousRoute, ContinuousStatus,
                          DetectionAssociation, ReviewEvidence, ScoredReviewResult)
from plan_env.srv import ApplyObservation
from tests.integration.test_action_executor import CHILD as DISCRETE_CHILD
from tests.integration.test_physical_objectnav import terminate

PREFIX='/real_world/objectnav/'
ROOT=Path(__file__).resolve().parents[2]
STREAM_CHILD=DISCRETE_CHILD.replace("return pose(x=io.x,y=.05*deviation,angle=6*deviation,mono=time.monotonic())",
    "return pose(x=io.x,sequence=int(time.monotonic()*10),mono=time.monotonic())")
STREAM_CHILD=STREAM_CHILD.replace("'--calibration','synthetic','--output'", "'--continuous','--navigation-session','--max-forward-m','1','--max-turn-deg','360','--calibration','synthetic','--output'")
STREAM_CHILD=STREAM_CHILD.replace(
    "        return pose(x=io.x,sequence=int(time.monotonic()*10),mono=time.monotonic())", """        now=time.monotonic()
        p=dict(pose(x=io.x,sequence=int(now*10),mono=now),scan_profile='front150',registration_profile='front150_navigation')
        if sys.argv[2] in ('pose-gap','pose-loss'):
            if io.x>.01 and not hasattr(self,'gap_start'):self.gap_start=now
            if hasattr(self,'gap_start') and (sys.argv[2]=='pose-loss' or now-self.gap_start<.45):
                return dict(self.held_pose)
            self.held_pose=dict(p)
        return p""")

STREAM_CHILD=STREAM_CHILD.replace("    def check(self,pose,cmd):", """    def checked_continuous_command(self,pose,cmd):
        from real_world_test_example.action_execution import CollisionBlocked
        if sys.argv[2] in ('turn-recover','turn-blocked') and cmd[1]:
            if cmd[1]<0 or sys.argv[2]=='turn-blocked':raise CollisionBlocked('synthetic turn obstruction')
        if sys.argv[2] in ('recover','persistent'):
            if not hasattr(self,'blocked_start'):self.blocked_start=time.monotonic()
            if sys.argv[2]=='persistent' or time.monotonic()-self.blocked_start<.5:
                raise CollisionBlocked('synthetic geometric blockage')
        self.check(pose,cmd)
        return cmd
    def check(self,pose,cmd):""")
STREAM_CHILD=STREAM_CHILD.replace('import sys, time, struct','import sys, time, struct, math')
STREAM_CHILD=STREAM_CHILD.replace('self.x=0.; self.v=0.;','self.x=0.; self.v=0.; self.yaw=0.; self.w=0.;')
STREAM_CHILD=STREAM_CHILD.replace("if ident==0x111:self.v=struct.unpack('>hhhh',payload)[0]/1000",
    "if ident==0x111:self.v=struct.unpack('>hhhh',payload)[0]/1000; self.w=struct.unpack('>hhhh',payload)[1]/1000")
STREAM_CHILD=STREAM_CHILD.replace('dict(id=ident,v=self.v)','dict(id=ident,v=self.v,w=self.w)')
STREAM_CHILD=STREAM_CHILD.replace('self.x+=self.v*(now-self.last);',
    'self.x+=self.v*(now-self.last); self.yaw+=self.w*(now-self.last);')
STREAM_CHILD=STREAM_CHILD.replace('pose(x=io.x,sequence=int(now*10),mono=now)',
    'pose(x=io.x,angle=math.degrees(io.yaw),sequence=int(now*10),mono=now)')
STREAM_CHILD=STREAM_CHILD.replace("sys.argv[2]=='navigation'", "sys.argv[2] in ('navigation','turn-recover','turn-blocked','smooth')")
SETTLING_CHILD=STREAM_CHILD.replace("'--continuous',",
    "'--continuous','--localization-source','rgbd','--dynamic-obstacles','--smooth-tracking',").replace(
    "'turn-blocked','smooth'", "'turn-blocked','smooth','settling'").replace(
    "        return p", """        p.update(source='rgbd',session_id='visual',localization_mode='rgbd_direct',
            exposure_monotonic_s=now,collision_stamp_s=time.time())
        return p""").replace(
    "        time.sleep(wait); self.advance()", """        time.sleep(wait); self.advance()
        now=time.monotonic()
        if self.v>0:self.last_move=now
        # Report residual motion for 0.75 s after zero. The next route
        # arrives during the required quiet interval.
        unsettled=hasattr(self,'last_move') and now-self.last_move<.75
        if unsettled or not hasattr(self.feedback,'last_motion_stamp'):
            self.feedback.last_motion_stamp=now if unsettled else None
        self.feedback.latest[0x221]=((0,35 if unsettled else 0,0,0),now)""")
RECOVERY_CHILD=SETTLING_CHILD.replace("'--continuous',", "'--continuous','--visual-recovery',").replace(
    "'smooth','settling'", "'smooth','settling','visual-delay','no-replan'").replace(
    '        return p\n    def checked_continuous_command', """        p.update(adaptive_visual=True,visual_recovery=True)
        if io.x>.006 and not hasattr(self,'freeze'):
            self.freeze=now
            self.frozen=dict(p)
        if hasattr(self,'freeze') and now-self.freeze<.82:return dict(self.frozen)
        return p
    def checked_continuous_command""")
DEFERRED_CHILD=STREAM_CHILD.replace("'--continuous',", "'--continuous','--defer-can-until-hold',").replace(
    'IO.instance=self;', "open(sys.argv[1]+'/opened','x').close(); IO.instance=self;")

# Delay the grid at each check. The combined fault also reproduces the
# receiver exception during the map pause observed in physical run 019.
GRID_CHILD=RECOVERY_CHILD.replace(
    "'visual-delay','no-replan'", "'visual-delay','no-replan','grid-delay','grid-edge','grid-and-pose','frame-gap'").replace(
    "'--continuous',", "'--continuous','--defer-can-until-hold','--scan-profile','rgbd_grid',"
    "'--collision-source','rgbd-grid','--initial-clearance-m','.4','--padding','.08',").replace(
    "def start(self):pass","def start(self,node):pass").replace(
    "node.ActionCanIO=IO;", """from real_world_test_example import rgbd_grid_navigation
rgbd_grid_navigation.GridSensors=Sensors
node.ActionCanIO=IO;""").replace(
    "        if io.x>.006 and not hasattr(self,'freeze'):", """        p.update(scan_profile='rgbd_grid')
        if sys.argv[2]=='frame-gap' and io.x>.006:
            if not hasattr(self,'break_time'):
                self.break_time=now
                self.last_valid=p.copy()
            if now-self.break_time<.72:
                from real_world_test_example.action_execution import validate_pose
                validate_pose(self.last_valid,now)
                return self.last_valid.copy()
            if not hasattr(self,'new_segment'):
                self.new_segment=time.time()-.1
            p.update(rematch_stamp_s=self.new_segment,exposure_wall_s=time.time())
        if sys.argv[2]=='grid-and-pose' and hasattr(self,'freeze') and .70<now-self.freeze<.95:
            from real_world_test_example.action_execution import PoseTimingError
            raise PoseTimingError(p,.516,.5)
        if sys.argv[2] in ('grid-delay','grid-and-pose') and io.x>.006 and not hasattr(self,'freeze'):""").replace(
    "return dict(self.frozen)", "return dict(p,collision_stamp_s=self.frozen['collision_stamp_s'])").replace(
    "        self.check(pose,cmd)", """        if sys.argv[2]=='grid-edge' and IO.instance.x>.006 and not hasattr(self,'late'):
            self.late=True
            from real_world_test_example.action_execution import validate_grid_time
            validate_grid_time(pose,time.time()-.401,time.time())
        self.check(pose,cmd)""")


class ContinuousNavigationROS(unittest.TestCase):
    def test_real_shared_fsm_accepts_moving_observation_without_rewinding_laser_pose(self):
        self.shared_planner()

    def test_visible_confirmed_reachable_object_takes_priority_over_panorama(self):
        self.shared_planner(visible=True)

    def test_stable_approach_keeps_revision_and_clears_it_on_pause(self):
        self.shared_planner(visible=True, stable=True)

    def test_measured_approach_needs_fresh_masks_at_the_standoff(self):
        self.shared_planner(visible=True,stable=True,measured=True)

    def test_grid_block_invokes_turn_and_replan_without_backing(self):
        self.shared_planner(visible=True,stable=True,measured=True,reroute=True)

    def test_directional_replan_responds_to_signed_pivot_block(self):
        self.shared_planner(visible=True,stable=True,measured=True,reroute=True,directional=True)

    def test_soft_inflation_accepts_known_free_approach_inside_band(self):
        self.shared_planner(visible=True,stable=True,measured=True,soft=True)

    def test_async_grid_drives_shared_measured_route(self):
        self.shared_planner(visible=True,stable=True,measured=True,soft=True,asynchronous=True)

    def test_confirmed_far_object_gets_known_free_view_not_arrival(self):
        self.shared_planner(visible=True,stable=True,measured=True,soft=True,asynchronous=True,
                            progress=True,remote=True)

    def test_compact_room_body_still_uses_known_free_remote_approach(self):
        self.shared_planner(visible=True,stable=True,measured=True,soft=True,asynchronous=True,
                            progress=True,remote=True,compact=True)

    def test_strict_grid_remote_target_remains_reachable(self):
        self.shared_planner(visible=True,stable=True,measured=True,asynchronous=True,
                            progress=True,remote=True,compact=True,strict=True)

    def test_uncertain_remote_candidate_guides_exploration_without_arrival(self):
        self.shared_planner(visible=True,stable=True,measured=True,asynchronous=True,
                            progress=True,remote=True,compact=True,strict=True,hint=2)

    def test_flat_pivot_keeps_candidate_guidance(self):
        self.shared_planner(visible=True,stable=True,measured=True,asynchronous=True,
                            progress=True,remote=True,compact=True,strict=True,hint=2,local_pivot=True)

    def test_rejected_remote_candidate_never_guides_exploration(self):
        self.shared_planner(visible=True,stable=True,measured=True,asynchronous=True,
                            progress=True,remote=True,compact=True,strict=True,hint=3)

    def test_strict_grid_measured_approach(self):
        self.shared_planner(visible=True,stable=True,measured=True,asynchronous=True,
                            progress=True,compact=True,strict=True)

    def test_frontier_approach_keeps_a_reachable_view_and_checks_arrival(self):
        self.shared_planner(visible=True,stable=True,measured=True,asynchronous=True,
                            progress=True,compact=True,strict=True,view=True)

    def test_strict_grid_retries_frontier_before_switching(self):
        self.shared_planner(stable=True,measured=True,asynchronous=True,
                            progress=True,compact=True,strict=True)

    def test_frontier_heartbeats_keep_route_until_reached_or_blocked(self):
        self.shared_planner(stable=True,measured=True,soft=True,asynchronous=True,progress=True)

    def test_pivot_without_rejected_forward_never_enters_retreat(self):
        self.shared_planner(visible=True,stable=True,measured=True,reroute=True,directional=True,retreat='pivot')

    def test_supervised_pivot_pause_replans_only_on_stopped_ack(self):
        self.shared_planner(visible=True,stable=True,measured=True,reroute=True,directional=True,retreat=True)

    def shared_planner(self, visible=False, stable=False, measured=False, reroute=False, soft=False,
                       asynchronous=False, directional=False, progress=False, retreat=False, remote=False,
                       compact=False,strict=False,hint=None,local_pivot=False,view=False):
        with tempfile.TemporaryDirectory() as directory, open('/tmp/continuous-fsm-test.log','w+') as log:
            child=subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                f'stabilize_approach:={str(stable).lower()}',
                *(['turn_replan:=true','planning_inflation:=0.515'] if reroute else []),
                *(['body_planning:=true','supervised_retreat:=true'] if retreat else []),
                *(['directional_replan:=true','frontier_progress_s:=5.0'] if directional else []),
                # Widen the synthetic wall's preference band to cover the 50 cm stop pose.
                *(['turn_replan:=true','planning_inflation:=0.85','soft_inflation:=true',
                   'height_policy:='+('binary20' if progress else 'observed20' if asynchronous else 'floor20')] if soft else []),
                *(['unknown_pivot:=true'] if local_pivot else []),
                *(['frontier_progress_s:=5.0','visited_radius_m:='+('0.30' if local_pivot else '0.25'),'isolated_residuals:=true',
                   'base_in_optical_y:=0.76','base_in_optical_z:=0.12'] if progress else []),
                *(['async_mapping:=true','horizontal_range_m:=3.0'] if asynchronous else []),
                *(['independent_target_range:=true','flat_room:=true','body_planning:=true',
                   'blind_zone_free:=true'] if remote else []),
                *(['compact_body:=true'] if compact else []),
                *(['candidate_frontiers:=true'] if hint or view else []),
                *(['frontier_approach:=true'] if view else []),
                *(['turn_replan:=true','planning_inflation:=0.45','strict_inflation:=true',
                   'height_policy:=binary20','body_planning:=true'] if strict else []),
                *(['occupancy_source:=rgbd','dynamic_depth:=true','ground_free:=true',
                   'measured_approach:=true'] if measured else []),
                'continuous:=true','fx_:=64.0','fy_:=64.0','cx_:=64.0','cy_:=64.0'],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init();node=rclpy.create_node('continuous_fsm_test')
            try:
                client=node.create_client(ApplyObservation,PREFIX+'apply_observation')
                self.assertTrue(client.wait_for_service(timeout_sec=30))
                scan_pub=node.create_publisher(LaserScan,'/real_world/front_scan',10)
                laser_pub=node.create_publisher(Odometry,'/real_world/laser_pose',10)
                odom_pub=node.create_publisher(Odometry,'/localization/odom',10)
                trigger=node.create_publisher(PoseStamped,'/move_base_simple/goal',10)
                pause=node.create_publisher(Bool,PREFIX+'perception_pause',10)
                status_pub=node.create_publisher(ContinuousStatus,PREFIX+'continuous_status',1)
                evidence=node.create_publisher(ReviewEvidence,PREFIX+'review_evidence',10)
                review=node.create_publisher(ScoredReviewResult,PREFIX+'scored_review_result',10)
                finished=node.create_publisher(Int32,PREFIX+'state',10)
                associations=[];acks=[]
                node.create_subscription(DetectionAssociation,'/detector/associations',associations.append,10)
                node.create_subscription(Int32,PREFIX+'review_ack',acks.append,10)
                if soft or strict:
                    layers={}
                    for name in ('inflated_grid','rgbd_clearance'):
                        node.create_subscription(OccupancyGrid,'/grid_map/'+name,
                            lambda m,k=name:layers.update({k:m}),1)
                routes=[];actions=[];markers=[]
                node.create_subscription(ContinuousRoute,PREFIX+'route',routes.append,10)
                node.create_subscription(Int32,PREFIX+'plan_action',actions.append,10)
                node.create_subscription(Marker,'/robot',markers.append,10)
                state=dict(x=0.,yaw=0.,publish=True)
                if measured:
                    depth_pub=node.create_publisher(Image,'/real_world/normalized_depth',10)
                    camera_pub=node.create_publisher(Odometry,'/real_world/sensor_pose',10)
                    results=[]
                    node.create_subscription(Int32,'/ros/expl_state',lambda m: results.append(m.data),10)
                def publish():
                    if not state['publish']:return
                    stamp=node.get_clock().now().to_msg()
                    odom=Odometry();odom.header=Header(stamp=stamp,frame_id='world');odom.child_frame_id='base_link'
                    odom.pose.pose.position.x=state['x'];q=odom.pose.pose.orientation
                    q.z=math.sin(state['yaw']/2);q.w=math.cos(state['yaw']/2)
                    odom_pub.publish(odom)
                    if measured:
                        cam=copy.deepcopy(odom)
                        cam.child_frame_id='camera_color_optical_frame'
                        cam.pose.pose.position.z=.76
                        cam.pose.pose.position.x-=.12
                        q=cam.pose.pose.orientation
                        q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
                        d=round((1.5-cam.pose.pose.position.x)/4.99*65535)
                        img=CvBridge().cv2_to_imgmsg(np.full((128,128),d,np.uint16),'16UC1')
                        img.header=Header(stamp=stamp,frame_id=cam.child_frame_id)
                        camera_pub.publish(cam)
                        depth_pub.publish(img)
                        return
                    laser=copy.deepcopy(odom);laser.child_frame_id='laser_front';laser.pose.pose.position.z=.25
                    scan=LaserScan(header=Header(stamp=stamp,frame_id='laser_front'),
                        angle_min=-340*2*math.pi/1024,angle_increment=2*math.pi/1024,
                        range_min=.02,range_max=5.6,scan_time=.1,ranges=[2.]*682)
                    laser_pub.publish(laser);scan_pub.publish(scan)
                node.create_timer(.05,publish)
                def spin(seconds):
                    until=time.monotonic()+seconds
                    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
                if asynchronous:
                    # The service can appear before the depth and pose topics
                    # have matched. Wait for real synthetic exposure stamps.
                    end=time.monotonic()+6.
                    while True:
                        spin(.05)
                        now_ns=node.get_clock().now().nanoseconds
                        if len(layers)==2 and all(
                                0<=now_ns-(m.header.stamp.sec*10**9+m.header.stamp.nanosec)<200_000_000
                                for m in layers.values()):
                            break
                        self.assertIsNone(child.poll())
                        self.assertLess(time.monotonic(),end,'missing fresh synthetic RGB-D maps')
                else:
                    spin(1.)
                f=NavigationObservation(episode_token=42,itm_score=.4,confidence_threshold=.45)
                f.detections.episode_token=42
                f.depth=CvBridge().cv2_to_imgmsg(np.full((128,128),20000,np.uint16),'16UC1')
                f.depth.header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world')
                f.detections.header=copy.deepcopy(f.depth.header)
                for p in (f.camera_pose,f.robot_pose):p.header=copy.deepcopy(f.depth.header);p.pose.pose.orientation.w=1.
                f.camera_pose.pose.pose.position.z=.76
                if visible:
                    xyz=np.array([[x+(2.7 if remote else 0.),y,z] for x in np.arange(1.42,1.61,.04)
                                  for y in np.arange(-.12,.13,.04) for z in np.arange(.4,.7,.05)])
                    f.detections.point_clouds=[create_cloud_xyz32(f.depth.header,xyz.astype(np.float32))]
                    f.detections.confidence_scores=[.65];f.detections.label_indices=[0]
                def apply():
                    future=client.call_async(ApplyObservation.Request(observation=f))
                    until=time.monotonic()+5
                    while not future.done() and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
                    self.assertTrue(future.done());self.assertTrue(future.result().accepted,future.result().reason)
                apply();spin(.5)
                self.assertTrue(any(r.episode_token==42 and r.mode==0 and
                                    r.reason=='waiting_for_trigger' for r in routes))
                if visible:
                    self.assertEqual(list(associations[-1].candidate_ids),[1])
                    evidence.publish(ReviewEvidence(episode_token=42,observation_id=0,
                        candidate_ids=[1],revisions=[0],comparison_candidate_ids=[1]))
                    spin(.2);trigger.publish(PoseStamped());spin(.8)
                    self.assertEqual([a.data for a in actions],[11])
                    stamp=node.get_clock().now().to_msg()
                    f.observation_id=f.detections.observation_id=1
                    for part in (f.depth,f.camera_pose,f.robot_pose,f.detections,f.detections.point_clouds[0]):
                        part.header.stamp=stamp
                    apply();spin(.2)
                    self.assertEqual(list(associations[-1].candidate_ids),[1])
                    evidence.publish(ReviewEvidence(episode_token=42,observation_id=1,
                        candidate_ids=[1],revisions=[1],comparison_candidate_ids=[1]))
                    spin(.1);finished.publish(Int32(data=2));spin(.8)
                    self.assertEqual([a.data for a in actions],[11,8])
                    review.publish(ScoredReviewResult(episode_token=42,observation_id=1,
                        candidate_id=1,decision=hint or 1,target_confidence=.91 if not hint else .3))
                    spin(.2);self.assertEqual([a.data for a in acks],[1])
                    finished.publish(Int32(data=2));spin(1.)
                    if hint:
                        self.assertTrue(any(r.mode==2 for r in routes))
                        for i in range(1,17):
                            state['yaw']=i*math.pi/8
                            spin(.08)
                        spin(1.)
                        log.flush()
                        trace=Path(log.name).read_text()
                        self.assertFalse(any(r.reason=='measured_approach' for r in routes))
                        if hint==3:
                            self.assertNotIn('Candidate frontier id=1',trace)
                        else:
                            self.assertIn('Candidate frontier id=1',trace)
                            route=next(r for r in routes if r.reason=='alternate_frontier')
                            self.assertLess(math.hypot(route.points[-1].x-4.2,route.points[-1].y),4.)
                        return
                    self.assertFalse(any(r.mode==2 for r in routes))
                    self.assertEqual(routes[-1].mode,1,[(r.mode,r.reason) for r in routes[-5:]])
                    self.assertGreater(len(routes[-1].points),1)
                    self.assertGreater(routes[-1].points[-1].x,.4)
                    if strict:
                        grid=layers['inflated_grid']
                        origin=grid.info.origin.position
                        for p,q in zip(routes[-1].points,routes[-1].points[1:]):
                            for t in np.linspace(0.,1.,101):
                                ix=math.floor((p.x+(q.x-p.x)*t-origin.x)/grid.info.resolution)
                                iy=math.floor((p.y+(q.y-p.y)*t-origin.y)/grid.info.resolution)
                                self.assertEqual(grid.data[iy*grid.info.width+ix],0)
                    if remote:
                        self.assertEqual(routes[-1].reason,'navigation')
                        grid=layers['rgbd_clearance']
                        origin=grid.info.origin.position
                        def cell(x,y):
                            ix=math.floor((x-origin.x)/grid.info.resolution)
                            iy=math.floor((y-origin.y)/grid.info.resolution)
                            return grid.data[iy*grid.info.width+ix]
                        self.assertEqual(cell(4.2,0.),-1)
                        self.assertTrue(all(p.x<1.4 and cell(p.x,p.y)==0 for p in routes[-1].points))
                        return
                    if measured:
                        self.assertEqual(routes[-1].reason,'measured_approach')
                        self.assertAlmostEqual(routes[-1].points[-1].x,.8,delta=.075)
                        if view:
                            saved=routes[-1].route_id
                            spin(.60)
                            self.assertEqual(routes[-1].route_id,saved)
                            self.assertNotIn(4,results)
                        if soft:
                            goal=routes[-1].points[-1]
                            for name,value in [('inflated_grid',100),('rgbd_clearance',0)]:
                                grid=layers[name]
                                origin=grid.info.origin.position
                                ix=math.floor((goal.x-origin.x)/grid.info.resolution)
                                iy=math.floor((goal.y-origin.y)/grid.info.resolution)
                                self.assertEqual(grid.data[iy*grid.info.width+ix],value,name)
                        if reroute:
                            for _ in range(12):
                                if routes[-1].reason!='measured_approach': break
                                status_pub.publish(ContinuousStatus(
                                    header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world'),
                                    episode_token=42,route_id=routes[-1].route_id,blocked=True,stopped=True,
                                    reason=('forward_blocked synthetic' if retreat is True else
                                            'pivot_left_blocked synthetic retreat_available' if retreat else
                                            'pivot_left_blocked synthetic' if directional else '')))
                                spin(.05)
                            spin(.8)
                            if retreat:
                                self.assertFalse(any(r.mode==4 for r in routes))
                            if retreat is True:
                                self.assertEqual(routes[-1].mode,3)
                                status_pub.publish(ContinuousStatus(
                                    header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world'),
                                    episode_token=42,route_id=routes[-1].route_id,blocked=True,stopped=True,
                                    reason='pivot_left_blocked synthetic retreat_available'))
                                spin(.5)
                                self.assertEqual((routes[-1].mode,routes[-1].reason),(4,'supervised_retreat'))
                                rid=routes[-1].route_id
                                for stopped in (False,True):
                                    status_pub.publish(ContinuousStatus(
                                        header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world'),
                                        episode_token=42,route_id=rid,reached=True,stopped=stopped,
                                        reason='retreat_complete'))
                                    spin(.65)
                                    if not stopped: self.assertEqual(routes[-1].route_id,rid)
                                self.assertGreater(routes[-1].route_id,rid)
                                self.assertIn(routes[-1].mode,(1,3))
                                return
                            self.assertEqual(routes[-1].reason,'turn_to_replan')
                            self.assertEqual(routes[-1].mode,3)
                            self.assertGreater(abs(routes[-1].heading),.35)
                            if directional:
                                self.assertLess(routes[-1].heading,-.35)
                                turn=routes[-1]
                                spin(1.1)
                                self.assertEqual(routes[-1].route_id,turn.route_id)
                                self.assertEqual(routes[-1].heading,turn.heading)
                            self.assertFalse(routes[-1].points)
                            self.assertNotIn(4,results)
                            return
                        state['x']=.78
                        spin(.9)
                        self.assertNotIn(4,results)
                        self.assertEqual(routes[-1].reason,'waiting_for_measured_approach')
                        for i in (2,3):
                            stamp=node.get_clock().now().to_msg()
                            f.observation_id=f.detections.observation_id=i
                            for part in (f.depth,f.camera_pose,f.robot_pose,f.detections,f.detections.point_clouds[0]):
                                part.header.stamp=stamp
                            f.robot_pose.pose.pose.position.x=state['x']
                            f.camera_pose.pose.pose.position.x=state['x']-.12
                            apply()
                            spin(.15)
                        spin(.8)
                        self.assertEqual(results[-1],4)
                        self.assertEqual(routes[-1].mode,0)
                        return
                    if stable:
                        spin(2.)
                        paths = [r for r in routes if r.mode == 1]
                        def stamp(r):
                            return r.header.stamp.sec + r.header.stamp.nanosec / 1e9
                        # A route survives a 0.5 s planning cycle with fresh heartbeats.
                        self.assertTrue(any(stamp(b)-stamp(a)>.65 and a.route_id==b.route_id
                                            for a in paths for b in paths))
                        last = paths[-1].route_id
                        pause.publish(Bool(data=True));spin(.4)
                        self.assertEqual(routes[-1].mode,0)
                        pause.publish(Bool(data=False));spin(.8)
                        self.assertEqual(routes[-1].mode,1)
                        self.assertGreater(routes[-1].route_id,last)
                    return
                trigger.publish(PoseStamped());spin(.8)
                scan_routes=[r for r in routes if r.mode==2]
                self.assertTrue(scan_routes)
                first=scan_routes[-1]
                self.assertEqual(first.episode_token,42)
                if progress:
                    # Synthetic odometry completes the panorama. A fixed wall
                    # gives the real planner a repeatable open fan to explore.
                    for i in range(1,17):
                        state['yaw']=i*math.pi/8
                        spin(.08)
                    spin(.8)
                    if routes[-1].mode==3:
                        state['yaw']=routes[-1].heading
                        spin(.8)
                    path=routes[-1]
                    self.assertEqual(path.mode,1,path.reason)
                    self.assertIn(path.reason,('navigation','alternate_frontier'))
                    def report(route_id,blocked=False):
                        status_pub.publish(ContinuousStatus(
                            header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world'),
                            episode_token=42,route_id=route_id,reached=not blocked,
                            blocked=blocked,reason='synthetic'))
                    start=len(routes)
                    if strict:
                        report(path.route_id,blocked=True)
                        spin(1.1)
                        retry=routes[-1]
                        self.assertEqual(retry.mode,1,retry.reason)
                        self.assertGreater(retry.route_id,path.route_id)
                        self.assertEqual(retry.points[-1],path.points[-1])
                        self.assertNotEqual(retry.points,path.points)
                        return
                    report(path.route_id-1)
                    spin(1.6)
                    self.assertGreater(len(routes)-start,7)
                    for msg in routes[start:]:
                        self.assertEqual(msg.route_id,path.route_id)
                        self.assertEqual(msg.points,path.points)
                    report(path.route_id)
                    spin(.4)
                    self.assertGreater(routes[-1].route_id,path.route_id)
                    active=routes[-1]
                    self.assertIn(active.mode,(1,3))
                    report(active.route_id,blocked=True)
                    spin(.4)
                    self.assertGreater(routes[-1].route_id,active.route_id)
                    return
                for i in range(1,11):
                    state.update(x=.02*i,yaw=.04*i);spin(.1)
                # Semantic inference returns its old exposure, while live pose
                # has advanced 20 cm / 23 degrees. This must not rewind odometry.
                f.observation_id=f.detections.observation_id=1;apply();spin(.3)
                bodies=[m for m in markers if m.ns=='robot_position']
                self.assertAlmostEqual(bodies[-1].pose.position.x,.2)
                self.assertAlmostEqual(bodies[-1].pose.orientation.z,math.sin(.2))
                self.assertEqual({r.route_id for r in routes if r.mode==2},{first.route_id})
                self.assertFalse([a for a in actions if a.data in (1,2,3,4,5)])
                pause.publish(Bool(data=True));spin(.3);self.assertEqual(routes[-1].mode,0)
                pause.publish(Bool(data=False));spin(.7)
                self.assertEqual(routes[-1].mode,2)
                self.assertAlmostEqual(routes[-1].rotation,2*math.pi-.4,delta=.02)
                until=time.monotonic()+3.
                while not status_pub.get_subscription_count() and time.monotonic()<until:spin(.02)
                self.assertGreater(status_pub.get_subscription_count(),0)
                blocked=ContinuousStatus(header=copy.deepcopy(routes[-1].header),episode_token=42,
                    route_id=routes[-1].route_id,blocked=True,reason='synthetic table leg')
                for _ in range(5):
                    blocked.header.stamp=node.get_clock().now().to_msg()
                    status_pub.publish(blocked);spin(.1)
                self.assertEqual(routes[-1].mode,2)
                self.assertLess(routes[-1].rotation,0.,repr([(r.route_id,r.episode_token,r.reason,r.rotation) for r in routes[-8:]]))
                # A little residual left motion after reversing must not make
                # a resumed right panorama exceed the single-turn limit.
                state['yaw'] += .01;spin(.15)
                pause.publish(Bool(data=True));spin(.3)
                pause.publish(Bool(data=False));spin(.7)
                self.assertEqual(routes[-1].mode,2)
                self.assertLess(routes[-1].rotation,0.)
                self.assertLessEqual(abs(routes[-1].rotation),2*math.pi)
                state['publish']=False;spin(.7)
                self.assertEqual(routes[-1].mode,0)
                self.assertEqual(routes[-1].reason,'waiting_for_fresh_laser')
            finally:
                node.destroy_node();rclpy.shutdown();terminate(child)
                log.flush()

    def deferred(self, fault=None):
        rclpy.init();node=rclpy.create_node('deferred_start_test')
        routes=node.create_publisher(ContinuousRoute,PREFIX+'route',1)
        beat=node.create_publisher(String,PREFIX+'heartbeat',1)
        stop=node.create_publisher(Empty,PREFIX+'stop',10)
        statuses=[];node.create_subscription(ContinuousStatus,PREFIX+'continuous_status',statuses.append,10)
        with tempfile.TemporaryDirectory() as directory:
            run=Path(directory)/'run'
            with (run.parent/'child.log').open('w+') as log:
                child=subprocess.Popen([sys.executable,'-c',DEFERRED_CHILD,str(run),'ok'],
                    cwd=ROOT,stdout=log,stderr=log)
                try:
                    deadline=time.monotonic()+8
                    while not (run/'standby.json').exists() and time.monotonic()<deadline and child.poll() is None:
                        rclpy.spin_once(node,timeout_sec=.02)
                    self.assertTrue((run/'standby.json').exists())
                    start=time.monotonic();released=None
                    while child.poll() is None and time.monotonic()-start<8:
                        now=node.get_clock().now();elapsed=time.monotonic()-start
                        if elapsed<.5:
                            self.assertFalse((run/'opened').exists())
                        else:
                            if fault=='stop':
                                stop.publish(Empty());rclpy.spin_once(node,timeout_sec=.02);continue
                            if any(s.stopped and s.route_id==1 and s.episode_token==42 for s in statuses):
                                released=released or elapsed
                            moving=fault=='early-motion' or released is not None
                            routes.publish(ContinuousRoute(header=Header(stamp=now.to_msg(),frame_id='world'),
                                episode_token=43 if fault=='foreign' else 42,route_id=2 if moving else 1,
                                mode=1 if moving else 0,reason='navigation' if moving else 'waiting_for_trigger',
                                points=[Point(),Point(x=1.)] if moving else []))
                            beat.publish(String(data=json.dumps(dict(token=42,stamp_ns=now.nanoseconds))))
                            if released is not None and elapsed-released>.6:stop.publish(Empty())
                        rclpy.spin_once(node,timeout_sec=.02)
                    log.flush();log.seek(0);detail=log.read()[-2500:]
                    self.assertIsNotNone(child.poll(),detail)
                    report=json.loads((run/'summary.json').read_text())
                    if fault:
                        self.assertFalse((run/'opened').exists(),detail)
                        self.assertFalse((run/'ready.json').exists())
                        self.assertFalse(report['completed'])
                        self.assertIn('Cancelled' if fault=='stop' else 'Unexpected route',report['error'])
                    else:
                        self.assertTrue(report['completed'],detail)
                        self.assertGreaterEqual(released,2.5)
                        self.assertTrue(report['final_stop']['stationary_feedback_verified'])
                        events=json.loads((run/'can-events.json').read_text())
                        self.assertTrue(any(e['v']>0 for e in events))
                        self.assertEqual(events[-1]['v'],0.)
                finally:
                    if child.poll() is None:child.terminate();child.wait(timeout=4)
                    node.destroy_node();rclpy.shutdown()

    def test_deferred_can_opens_only_after_first_applied_observation(self):self.deferred()

    def test_preflight_stop_or_bad_route_never_opens_can(self):
        for fault in ('stop','early-motion','foreign'):
            with self.subTest(fault=fault):self.deferred(fault)

    def test_supervised_retreat_stream_uses_a_fresh_clearance_and_replans(self):
        self.stream('retreat')

    def stream(self, fault):
        rclpy.init();node=rclpy.create_node('continuous_executor_test')
        pub=node.create_publisher(ContinuousRoute,PREFIX+'route',1)
        beat=node.create_publisher(String,PREFIX+'heartbeat',1)
        stop=node.create_publisher(Empty,PREFIX+'stop',10)
        statuses=[];node.create_subscription(ContinuousStatus,PREFIX+'continuous_status',statuses.append,10)
        child=None
        try:
            with tempfile.TemporaryDirectory() as directory:
                root=Path(directory);run=root/'run'
                with (root/'log').open('w+') as log:
                    script = STREAM_CHILD
                    if fault == 'settling':
                        script = SETTLING_CHILD
                    grid_fault=fault in ('grid-delay','grid-edge','grid-and-pose')
                    camera_only=grid_fault or fault in ('frame-gap','async-can-delay','retreat')
                    recover = camera_only or fault in ('visual-delay','no-replan','control-delay')
                    if recover:
                        script = GRID_CHILD if camera_only else RECOVERY_CHILD
                    if fault=='retreat':
                        script=script.replace("'--max-forward-m','1',","'--no-distance-limit',")
                        script=script.replace("node.ActionCanIO=IO;","node.ActionCanIO=node.SupervisedCanIO=IO;").replace(
                            "'--continuous',","'--continuous','--body-planning','--supervised-retreat',"
                            "'--async-can-receive','--measured-unknown',").replace(
                            "'visual-delay','no-replan'", "'visual-delay','no-replan','retreat'").replace(
                            "        if self.v>0:self.last_move=now", """        self.feedback.latest[0x311]=((round(1000*self.x),)*2,now)
        if self.v!=0:self.last_move=now""").replace(
                            "    def checked_continuous_command(self,pose,cmd):", """    def check_retreat(self,p):pass
    def checked_continuous_command(self,pose,cmd):
        from real_world_test_example.action_execution import MeasuredBlock
        if cmd[0]>0 and IO.instance.x>.11 and not getattr(self,'turned',False):
            raise MeasuredBlock('synthetic forward conflict')
        if cmd[1] and not cmd[0]:
            self.turned=True
            raise MeasuredBlock('synthetic pivot conflict')""")
                        self.assertIn('node.SupervisedCanIO=IO;',script)
                    if fault == 'async-can-delay':
                        script = script.replace("'--max-turn-deg','360',","'--no-turn-limit',").replace(
                            "'--continuous',","'--continuous','--async-can-receive','--measured-unknown','--recovery-seconds','12',")
                    if fault in ('control-delay','async-can-delay'):
                        script = script.replace("'visual-delay','no-replan'", "'visual-delay','no-replan','control-delay','async-can-delay'").replace(
                            "if io.x>.006 and not hasattr(self,'freeze'):", "if False:").replace(
                            "        self.check(pose,cmd)", """        if IO.instance.x>.006 and not hasattr(self,'lag'):
            self.lag=True
            time.sleep(.108)
        self.check(pose,cmd)""")
                    if fault == 'smooth':
                        script = script.replace("'--continuous',", "'--continuous','--smooth-tracking',")
                    child=subprocess.Popen([sys.executable,'-c',script,str(run),fault],cwd=ROOT,stdout=log,stderr=log)
                    until=time.monotonic()+8
                    while not (run/'ready.json').exists() and child.poll() is None and time.monotonic()<until:
                        if camera_only:
                            pub.publish(ContinuousRoute(header=Header(stamp=node.get_clock().now().to_msg(),frame_id='world'),
                                episode_token=42,route_id=0,mode=0,reason='waiting_for_trigger'))
                        rclpy.spin_once(node,timeout_sec=.02)
                    self.assertTrue((run/'ready.json').exists())
                    start=time.monotonic();last=0.
                    # Keep the synthetic planner on HOLD beyond the old 6 s budget.
                    delayed_plan=fault=='async-can-delay'
                    timeout=16 if fault=='retreat' else 13 if delayed_plan or fault in ('persistent','turn-blocked') else 6
                    while child.poll() is None and time.monotonic()-start<timeout:
                        elapsed=time.monotonic()-start
                        if elapsed-last>.08:
                            last=elapsed;stamp=node.get_clock().now()
                            if fault!='stale' or elapsed<1.5:
                                revision = 1+int(elapsed/.5)
                                mode = 3 if fault.startswith('turn-') else 1
                                if fault=='settling' and revision in (3,4): mode=0
                                reason=''
                                if recover:
                                    revision=1
                                    if any(s.reason=='visual_timeout' for s in statuses):
                                        revision,mode,reason=2,0,'visual_recovery'
                                    if (fault!='no-replan' and (not delayed_plan or elapsed>=8.)
                                            and any(s.reason=='visual_ready' for s in statuses)):
                                        revision,mode,reason=3,1,'navigation'
                                if fault=='retreat':
                                    if any(s.reason.startswith('forward_blocked ') for s in statuses):
                                        revision,mode,reason=2,3,'turn_to_replan'
                                    if any(s.reason.endswith(' retreat_available') for s in statuses):
                                        revision,mode,reason=3,4,'supervised_retreat'
                                    if (root/'retreat-request.json').exists() and not (root/'retreat-clear.json').exists():
                                        from real_world_test_example.supervised_retreat import confirm
                                        if statuses and statuses[-1].stopped and statuses[-1].route_id==3:
                                            confirm(root)
                                    if any(s.reason=='retreat_complete' and s.stopped for s in statuses):
                                        revision,mode,reason=4,1,'navigation'
                                pub.publish(ContinuousRoute(header=Header(stamp=stamp.to_msg(),frame_id='world'),
                                    episode_token=42,route_id=revision,reason=reason,
                                    mode=mode,heading=-1.,
                                    points=[] if mode==4 else [Point(x=0.,y=0.),Point(x=1.,y=.12 if fault=='smooth' else 0.)]))
                            beat.publish(String(data=json.dumps(dict(token=42,stamp_ns=stamp.nanoseconds))))
                        if fault in ('ok','recover','pose-gap','turn-recover','smooth','settling') and elapsed>3.:stop.publish(Empty())
                        if recover and fault!='no-replan' and elapsed>(14.5 if fault=='retreat' else 10. if delayed_plan else 4.):
                            stop.publish(Empty())
                        rclpy.spin_once(node,timeout_sec=.01)
                    if child.poll() is None: child.terminate();child.wait(timeout=4)
                    log.seek(0);detail=log.read()
                    report=json.loads((run/'summary.json').read_text())
                    events=json.loads((run/'can-events.json').read_text())
                    self.assertEqual(events[-1]['v'],0.)
                    self.assertTrue(report['final_stop']['stationary_feedback_verified'])
                    if fault=='retreat':
                        self.assertTrue(report['completed'],detail)
                        rows=[json.loads(s) for s in (run/'continuous.jsonl').read_text().splitlines()]
                        rev=[r for r in rows if r['command_mm_mrad_s'][0]<0]
                        self.assertTrue(rev,detail)
                        forward=next(r for r in rows if r['reason'].startswith('forward_blocked '))
                        turn=next(r for r in rows if r['reason'].endswith(' retreat_available'))
                        self.assertLess(forward['stamp_ns'],turn['stamp_ns'])
                        self.assertLess(turn['stamp_ns'],rev[0]['stamp_ns'])
                        self.assertTrue(all(r['route_id']==3 and r['command_mm_mrad_s']==[-10,0] for r in rev))
                        self.assertTrue(any(r['reason']=='retreat_complete' and r['stopped'] for r in rows))
                        self.assertTrue(any(r['route_id']==4 and r['command_mm_mrad_s'][0]>0 for r in rows))
                        return
                    if recover:
                        rows=[json.loads(s) for s in (run/'continuous.jsonl').read_text().splitlines()]
                        held=[r for r in rows if r['visual_recovery']]
                        self.assertTrue(held,detail)
                        self.assertTrue(all(r['command_mm_mrad_s']==[0,0] for r in held))
                        self.assertTrue(any(r['reason']=='visual_ready' and r['stopped'] for r in held))
                        resumed=[r for r in rows if r['stamp_ns']>held[-1]['stamp_ns'] and r['command_mm_mrad_s'][0]>0]
                        if fault=='no-replan':
                            self.assertFalse(resumed)
                            self.assertIn('Visual recovery timed out',report['error'])
                        else:
                            self.assertTrue(report['completed'],detail)
                            self.assertTrue(resumed)
                            self.assertTrue(all(r['route_id']==3 for r in resumed))
                            if fault=='frame-gap':
                                m=json.loads((run/'continuous-metrics.json').read_text())
                                self.assertEqual((m['visual_holds'],m['visual_resumes']),(1,1))
                                self.assertGreaterEqual(m['receiver_wait_ticks'],5)
                                event,=m['rematch_events']
                                self.assertGreater(event['new_stamp_s'],event['rematch_stamp_s'])
                                self.assertEqual((event['hold_route'],event['new_route']),(2,3))
                                self.assertLess(event['replanned_s']-event['start_s'],3.)
                            if grid_fault:
                                m=json.loads((run/'continuous-metrics.json').read_text())
                                self.assertEqual((m['grid_holds'],m['grid_replans']),(1,1))
                                if fault=='grid-and-pose':
                                    self.assertGreaterEqual(m['receiver_wait_ticks'],5)
                                    self.assertEqual((m['visual_holds'],m['visual_resumes']),(1,1))
                                event=m['grid_events'][0]
                                self.assertEqual(event['stage'],'footprint' if fault=='grid-edge' else 'follower')
                                self.assertGreater(event['new_stamp_s'],event['expired_stamp_s'])
                                self.assertEqual((event['hold_route'],event['new_route']),(2,3))
                            if fault in ('control-delay','async-can-delay'):
                                m=json.loads((run/'continuous-metrics.json').read_text())
                                self.assertEqual(m['early_brakes'], 1, m['slow_ticks'])
                                if fault=='async-can-delay':
                                    self.assertTrue(m['async_can_receive'])
                                    self.assertIsNone(m['max_turn_deg'])
                                    self.assertIsNone(report['limits']['max_turn_deg'])
                                    self.assertIsNone(m['can_reader_error'])
                                    self.assertGreater(held[-1]['stamp_ns']-held[0]['stamp_ns'],6_000_000_000)
                                    self.assertTrue(all(t['controller_cpu_s']>=0 for t in m['slow_ticks']))
                                    self.assertGreater(m['can_polls'],100)
                                    self.assertLess(m['max_can_poll_gap_s'],.10)
                                    self.assertEqual(m['recovery_seconds'],12)
                                    self.assertGreater(resumed[0]['grid_stamp_s'],held[0]['grid_stamp_s'])
                                self.assertTrue(any(t['geometry_s'] >= .1 for t in m['slow_ticks']))
                    elif fault=='settling':
                        self.assertTrue(report['completed'],detail)
                        rows=[json.loads(s) for s in (run/'continuous.jsonl').read_text().splitlines()]
                        held=[r for r in rows if r['settling_hold']]
                        self.assertTrue(any(r['route_id']>=5 for r in held))
                        self.assertTrue(all(r['command_mm_mrad_s']==[0,0] for r in held))
                        self.assertTrue(any(r['stamp_ns']>held[-1]['stamp_ns'] and r['command_mm_mrad_s'][0]>0
                                            for r in rows))
                    elif fault=='smooth':
                        self.assertTrue(report['completed'],detail)
                        self.assertTrue(report['smooth_tracking'])
                        moving = [e for e in events if e['v']>0]
                        self.assertGreater(len(moving),50)
                        self.assertTrue(any(e['w']>0 for e in moving))
                        self.assertTrue(all(abs(e['w'])<=.045 for e in moving))
                        revisions = [json.loads(s) for s in (run/'routes.jsonl').read_text().splitlines()]
                        self.assertGreater(len(revisions),2)
                        self.assertEqual(len(revisions),len({r['id'] for r in revisions}))
                        self.assertTrue(all(r['points'][-1]==[1.,.12] for r in revisions))
                        rows = [json.loads(s) for s in (run/'continuous.jsonl').read_text().splitlines()]
                        self.assertTrue(any(r['tracking_point_xy_m'] and r['tracking_point_xy_m'][0]>.45 for r in rows))
                    elif fault=='turn-recover':
                        self.assertTrue(report['completed'],detail)
                        self.assertTrue(all(e['v']==0 and e['w']>=0 for e in events))
                        moving=[i for i,e in enumerate(events) if e['w']>0]
                        self.assertGreater(len(moving),50)
                        self.assertTrue(all(e['w']>0 for e in events[moving[0]:moving[-1]+1]))
                        rows=[json.loads(s) for s in (run/'continuous.jsonl').read_text().splitlines()]
                        self.assertTrue(any(r['alternative_turn_target_rad'] is not None for r in rows))
                        self.assertGreater(report['continuous_metrics']['turn_deg'],5.)
                    elif fault in ('ok','recover','pose-gap'):
                        self.assertTrue(report['completed'],detail)
                        moving=[i for i,e in enumerate(events) if e['v']>0]
                        self.assertGreater(len(moving),50)
                        if fault!='pose-gap':self.assertTrue(all(e['v']>0 for e in events[moving[0]:moving[-1]+1]))
                        self.assertGreater(report['continuous_metrics']['distance_m'],.03)
                        if fault=='recover':self.assertTrue(any(s.blocked for s in statuses))
                        if fault=='pose-gap':
                            rows=[json.loads(s) for s in (run/'continuous.jsonl').read_text().splitlines()]
                            waiting=[i for i,r in enumerate(rows) if r['waiting_for_fresh_pose']]
                            self.assertTrue(waiting,detail)
                            self.assertTrue(all(rows[i]['command_mm_mrad_s']==[0,0] for i in waiting))
                            self.assertTrue(any(r['command_mm_mrad_s'][0]>0 for r in rows[waiting[-1]+1:]))
                    else:
                        self.assertIn('error',report,detail)
                        if fault=='obstacle':self.assertTrue(all(e['v']==0 for e in events))
                        elif fault in ('persistent','turn-blocked'):
                            self.assertIn('10 s of replanning',report['error'])
                            self.assertNotIn(': None',report['error'])
                            if fault=='turn-blocked':self.assertTrue(all(e['w']==0 for e in events))
                        elif fault=='pose-loss':self.assertIn('expired',report['error'])
                        else:self.assertIn('Stale',report['error'])
        finally:
            if child is not None and child.poll() is None:child.terminate();child.wait(timeout=4)
            node.destroy_node();rclpy.shutdown()

    def test_stream_geometric_block_recovers_without_ending_task(self):self.stream('recover')
    def test_stream_persistent_block_is_bounded(self):self.stream('persistent')
    def test_blocked_short_turn_uses_other_direction_without_replan_stops(self):self.stream('turn-recover')
    def test_both_turn_directions_blocked_send_only_zero_and_exit(self):self.stream('turn-blocked')

    def test_stream_replans_without_stopping_and_ros_stop_is_final(self):self.stream('ok')
    def test_rgbd_settling_hold_survives_new_route_and_releases_after_quiet(self):self.stream('settling')
    def test_visual_delay_resumes_only_on_new_planner_revision(self):self.stream('visual-delay')
    def test_grid_delay_preserves_pose_but_requires_new_plan(self):self.stream('grid-delay')
    def test_grid_expires_at_last_footprint_check(self):self.stream('grid-edge')
    def test_pose_receiver_expires_while_waiting_for_map(self):self.stream('grid-and-pose')
    def test_rgbd_gap_stays_stopped_through_rematch_and_replan(self):self.stream('frame-gap')
    def test_slow_control_brakes_then_resumes_only_after_replanning(self):self.stream('control-delay')
    def test_async_feedback_during_delayed_control_requires_new_route(self):self.stream('async-can-delay')
    def test_visual_delay_without_replan_exits_at_zero(self):self.stream('no-replan')
    def test_smooth_tracking_records_routes_and_limits_forward_steering(self):self.stream('smooth')
    def test_stream_obstacle_rejects_before_nonzero_can(self):self.stream('obstacle')
    def test_stream_stale_route_stops_even_with_live_semantics(self):self.stream('stale')
    def test_pose_backlog_sends_zero_then_resumes_only_with_fresh_pose(self):self.stream('pose-gap')
    def test_pose_loss_exits_after_bounded_zero_hold(self):self.stream('pose-loss')
