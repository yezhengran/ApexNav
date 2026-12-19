"""ROS 2 continuous mapper with only synthetic depth/pose. No base, detector or trigger."""
import copy
import os
import signal
import subprocess
import tempfile
import time
import unittest

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from plan_env.msg import ContinuousRoute, ContinuousStatus, DetectionAssociation, NavigationObservation
from rclpy.duration import Duration
from plan_env.srv import ApplyObservation
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header

from real_world_test_example.map_archive import grid_from_message


class RgbdMappingROS(unittest.TestCase):
    def test_floor_only_frames_fill_seen_cells_but_leave_depth_hole_unknown(self):
        self.floor_sequence(False)

    def test_height20_floor_unknown_obstacle_and_occlusion(self):
        self.floor_sequence(True)

    def test_soft_radius_includes_six_cells_in_both_directions(self):
        self.floor_sequence(True,soft=True)

    def test_soft_radius_covers_nine_cells_but_not_ten(self):
        self.floor_sequence(True,soft=True,soft_cells=9)

    def test_strict_exclusion_includes_exactly_nine_cells(self):
        self.floor_sequence(True,observed=True,binary=True,compact=True,strict=True)

    def test_observed20_planning_and_physical_layers(self):
        self.floor_sequence(True,observed=True)

    def test_async_horizontal_range_preserves_unknown_until_near(self):
        self.floor_sequence(True,observed=True,asynchronous=True)

    def test_binary20_retains_known_cells_with_independent_guard(self):
        self.floor_sequence(True,observed=True,binary=True)

    def test_async_binary20_preserves_knowledge_and_range(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True)

    def test_visited_disc_only_changes_planning_unknowns(self):
        self.floor_sequence(True,observed=True,binary=True,visited=True)

    def test_async_visited_disc_tracks_base_and_keeps_clearance(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True,visited=True)

    def test_isolated_dynamic_residual_separates_planner_from_clearance(self):
        self.floor_sequence(True,soft=True,observed=True,binary=True,residual=True)

    def test_async_isolated_residual_restores_live_obstacles(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True,residual=True)

    def test_inspected_blind_zone_is_fixed_and_preserves_clearance_evidence(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True,visited=True,blind=True)

    def test_compact_body_bounds_the_inspected_start_rectangle(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True,visited=True,blind=True,compact=True)

    def test_flat_room_disc_follows_the_current_base_to_thirty_cm(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True,visited=True,blind=True,
                            compact=True,radius=.30)

    def test_level_room_and_far_target_keep_geometry_separate(self):
        self.floor_sequence(True,observed=True,asynchronous=True,binary=True,room=True)

    def floor_sequence(self,height20,soft=False,observed=False,asynchronous=False,binary=False,visited=False,
                       residual=False,blind=False,room=False,compact=False,soft_cells=6,strict=False,radius=.25):
        policy='binary20' if binary else ('observed20' if observed else 'floor20')
        with tempfile.TemporaryFile(mode='w+') as log:
            child = subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                *(['async_mapping:=true','soft_inflation:=true','horizontal_range_m:='+('3.0' if room else '1.5'),
                   'planning_inflation:='+('0.45' if compact else '0.30')] if asynchronous else []),
                *(['flat_room:=true','independent_target_range:=true'] if room else []),
                *(['height_policy:='+policy] if height20 else []),
                *(['isolated_residuals:=true'] if residual else []),
                *(['blind_zone_free:=true','body_planning:=true'] if blind else []),
                *(['compact_body:=true'] if compact else []),
                *(['body_planning:=true','strict_inflation:=true','planning_inflation:=0.45'] if strict else []),
                *(['flat_room:=true'] if radius>.25 else []),
                *([f'visited_radius_m:={radius}','base_in_optical_x:=0.15',
                   'base_in_optical_z:=0.76'] if visited else []),
                *(['soft_inflation:=true',f'planning_inflation:={soft_cells*.05:.2f}'] if soft else []),
                'continuous:=true','occupancy_source:=rgbd','dynamic_depth:=true','ground_free:=true',
                'measured_approach:=true','stabilize_approach:=true','turn_replan:=true',
                'fx_:=128.0','fy_:=128.0','cx_:=64.0','cy_:=64.0'],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init()
            node = rclpy.create_node('test_floor_observations')
            try:
                depth=node.create_publisher(Image,'/real_world/normalized_depth',10)
                pose=node.create_publisher(Odometry,'/real_world/sensor_pose',10)
                grids=[]
                heartbeats=[]
                if room:
                    associations=[]
                    node.create_subscription(DetectionAssociation,'/detector/associations',associations.append,10)
                    client=node.create_client(ApplyObservation,'/real_world/objectnav/apply_observation')
                    base_pub=node.create_publisher(Odometry,'/localization/odom',10)
                    trigger=node.create_publisher(PoseStamped,'/move_base_simple/goal',10)
                node.create_subscription(ContinuousRoute,'/real_world/objectnav/route',heartbeats.append,10)
                from real_world_test_example.rgbd_grid_navigation import GridSensors
                inflated=[]
                if soft or strict:
                    node.create_subscription(OccupancyGrid,'/grid_map/inflated_grid',
                        lambda m:inflated.append(grid_from_message(m)),
                        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                guard=GridSensors('/tmp',measured_unknown=height20)
                guard.start(node)
                node.create_subscription(OccupancyGrid,'/grid_map/occupancy_grid',
                    lambda m: grids.append(grid_from_message(m)),
                    QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                def spin(seconds):
                    end=time.monotonic()+seconds
                    while time.monotonic()<end: rclpy.spin_once(node,timeout_sec=.02)
                end=time.monotonic()+15
                # The planner advertises subscriptions before it starts spinning.
                # An exposure sent during initialisation can expire in the queue.
                while not heartbeats or not depth.get_subscription_count() or not pose.get_subscription_count():
                    self.assertIsNone(child.poll())
                    self.assertLess(time.monotonic(),end)
                    spin(.1)
                frame=np.zeros((128,128),np.uint16)
                frame[44,101]=round(.76/4.99*65535)
                img=CvBridge().cv2_to_imgmsg(frame,'16UC1')
                img.header=Header(frame_id='camera_color_optical_frame',stamp=node.get_clock().now().to_msg())
                od=Odometry(header=Header(frame_id='world',stamp=img.header.stamp),
                            child_frame_id=img.header.frame_id)
                od.pose.pose.position.z=.76
                od.pose.pose.orientation.x=1.  # Optical axis points down.
                od.pose.pose.orientation.w=0.
                pose.publish(od)
                depth.publish(img)
                end=time.monotonic()+3
                while not grids:
                    self.assertIsNone(child.poll())
                    self.assertLess(time.monotonic(),end)
                    spin(.05)
                g=grids[-1]
                def state(x):
                    i,j=np.floor(([x,.12]-g['origin_xy_m'])/g['resolution_m']).astype(int)
                    return g['grid'][j,i]
                self.assertEqual(state(.22),0)
                self.assertEqual(state(.12),0 if visited else -1)
                self.assertEqual(state(-.22),0 if blind else -1)
                self.assertEqual(state(.62),0 if blind else -1)
                for _ in range(3):
                    stamp=node.get_clock().now().to_msg()
                    od.header.stamp=img.header.stamp=stamp
                    pose.publish(od)
                    depth.publish(img)
                    spin(.18)
                self.assertGreaterEqual(len(grids),3)
                self.assertEqual(guard.grid()['stamp_ns'],grids[-1]['stamp_ns'])
                if not height20:return

                def publish(arr):
                    msg=CvBridge().cv2_to_imgmsg(arr,'16UC1')
                    msg.header=Header(frame_id='camera_color_optical_frame',stamp=node.get_clock().now().to_msg())
                    od.header.stamp=msg.header.stamp
                    pose.publish(od)
                    depth.publish(msg)
                    stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                    end=time.monotonic()+2
                    while grids[-1]['stamp_ns']!=stamp or guard.grid()['stamp_ns']!=stamp:
                        self.assertLess(time.monotonic(),end)
                        spin(.02)
                    if binary:
                        before=grids[-2]['grid']
                        after=grids[-1]['grid']
                        self.assertFalse(np.any((before!=-1)&(after==-1)))
                    return grids[-1]

                if room:
                    # A below-floor outlier cannot veto other floor pixels in the
                    # same cell, create new free space, or hide a positive object.
                    mixed=frame.copy()
                    mixed[45,101]=round(.8004/4.99*65535)
                    mixed[44,27]=round(.86/4.99*65535)
                    g=publish(mixed)
                    self.assertEqual(state(.22),0)
                    self.assertEqual(guard.grid()['grid'][202,204],0)
                    self.assertEqual(guard.grid()['grid'][202,195],-1)
                    # The optical axis points down. Adjust image coordinates
                    # with depth so all three samples land in cell (204,202).
                    mixed[41,107]=round(.66/4.99*65535)
                    g=publish(mixed)
                    self.assertEqual(guard.grid()['grid'][202,204],50)
                    self.assertTrue(client.wait_for_service(timeout_sec=3.))
                    # Use a translated camera to catch accidental world-origin clipping.
                    od.pose.pose.position.x=1.
                    q=od.pose.pose.orientation
                    q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
                    view=np.full_like(frame,round(4.2/4.99*65535))
                    view[75:,:]=round(.82/4.99*65535)
                    xyz=np.array([[x,y,z] for x in np.arange(5.13,5.28,.04)
                                  for y in np.arange(-.10,.11,.04) for z in np.arange(.45,.73,.06)],np.float32)
                    for seq in range(2):
                        g=publish(view)
                        header=Header(stamp=od.header.stamp,frame_id='world')
                        obs=NavigationObservation(episode_token=42,observation_id=seq,itm_score=.4,
                            confidence_threshold=.4,camera_pose=od,robot_pose=Odometry(header=header))
                        obs.robot_pose.pose.pose.position.x=1.
                        obs.robot_pose.pose.pose.orientation.w=1.
                        obs.robot_pose.child_frame_id='base_link'
                        base_pub.publish(obs.robot_pose)
                        obs.depth=CvBridge().cv2_to_imgmsg(view,'16UC1')
                        obs.depth.header=header
                        det=obs.detections
                        det.header=header
                        det.episode_token=42
                        det.observation_id=seq
                        det.point_clouds=[create_cloud_xyz32(header,xyz)]
                        det.confidence_scores=[.76]
                        det.label_indices=[0]
                        f=client.call_async(ApplyObservation.Request(observation=obs))
                        rclpy.spin_until_future_complete(node,f,timeout_sec=3.)
                        self.assertTrue(f.done())
                        self.assertTrue(f.result().accepted,f.result().reason)
                        spin(.12)
                        self.assertEqual(len(associations),seq+1)
                        self.assertEqual(list(associations[-1].candidate_ids),[1],associations[-1].reasons)
                        self.assertEqual(list(associations[-1].reasons),['assigned'])
                        self.assertTrue(np.all(grids[-1]['grid'][:,300:]==-1))
                        self.assertTrue(np.all(guard.grid()['grid'][:,300:]==-1))
                        if seq==0:
                            # The shared FSM needs a synthetic trigger between
                            # its initial packet and subsequent observations.
                            end=time.monotonic()+3.
                            while heartbeats[-1].reason!='waiting_for_trigger':
                                self.assertLess(time.monotonic(),end)
                                publish(view)
                                obs.robot_pose.header.stamp=od.header.stamp
                                base_pub.publish(obs.robot_pose)
                                spin(.04)
                            trigger.publish(PoseStamped())
                            spin(.08)
                    return

                if residual:
                    floor=np.full_like(frame,round(.76/4.99*65535))
                    surface=np.full_like(frame,round(.55/4.99*65535))
                    g=publish(floor)
                    self.assertEqual(state(.12),0)
                    g=publish(surface)
                    self.assertEqual(state(.12),100)
                    # Background returns everywhere except near one previous
                    # high hit. No direct evidence that this cell is clear.
                    hole=floor.copy()
                    hole[30:40,89:99]=0
                    for _ in range(6):
                        spin(.11)
                        g=publish(hole)
                    self.assertEqual(state(.12),100)
                    for _ in range(6):
                        spin(.11)
                        g=publish(hole)
                    self.assertEqual(state(.12),0)
                    self.assertEqual(guard.grid()['grid'][202,202],100)
                    if soft:
                        spin(.12)
                        self.assertEqual(inflated[-1]['grid'][202,202],0)
                    # Even one new raw return, below the voxel filter threshold,
                    # must unsuppress the cell before the next route.
                    single=floor.copy()
                    single[35,93]=surface[35,93]
                    g=publish(single)
                    self.assertEqual(state(.12),100)
                    self.assertEqual(guard.grid()['grid'][202,202],100)
                    if soft:
                        spin(.12)
                        self.assertEqual(inflated[-1]['grid'][202,202],100)
                    for _ in range(5):
                        spin(.12)
                        g=publish(floor)
                    self.assertEqual(state(.12),0)
                    self.assertEqual(guard.grid()['grid'][202,202],0)
                    return

                if visited:
                    # One real floor pixel, otherwise a blind area. The disc
                    # follows the base origin, 15 cm ahead of the camera.
                    y,x=np.indices(g['grid'].shape)*.05-10.+.025
                    disc=(x-.15)**2+y**2 <= radius**2+1e-12
                    if blind:
                        sides=(abs(y)<.60) if compact else (y>=-.68)&(y<=.73)
                        disc|=(x>=-.58)&(x<=.78)&sides
                        self.assertEqual(guard.grid()['grid'][202,212],-1)
                    raw=guard.grid()['grid']
                    self.assertEqual(np.count_nonzero(raw==0),1)
                    np.testing.assert_array_equal(g['grid']==0,disc|(raw==0))
                    self.assertEqual(raw[202,202],-1)

                    # Move and rotate the mount 90 degrees. No filling along
                    # the unobserved jump. Include grid centers exactly at the radius.
                    od.pose.pose.position.x,od.pose.pose.position.y=1.025,.025
                    q=od.pose.pose.orientation
                    q.x=q.y=2**-.5
                    g=publish(frame)
                    disc|=(x-1.025)**2+(y-.175)**2 <= radius**2+1e-12
                    raw=guard.grid()['grid']
                    self.assertEqual(np.count_nonzero(raw==0),2)
                    np.testing.assert_array_equal(g['grid']==0,disc|(raw==0))
                    self.assertEqual(state(.62),0 if blind else -1)
                    if blind: self.assertEqual(state(1.52),-1)
                    od.pose.pose.position.x=od.pose.pose.position.y=0.
                    q.x,q.y=1.,0.
                    g=publish(frame)
                    np.testing.assert_array_equal(g['grid']==0,disc|(raw==0))
                    if radius>.25:
                        # Flat-room mode discards below-floor samples. Give
                        # this exposure real evidence elsewhere to publish.
                        mixed=np.full_like(frame,round(.86/4.99*65535))
                        mixed[41,107]=round(.66/4.99*65535)
                        g=publish(mixed)
                        self.assertEqual(guard.grid()['grid'][202,204],50)
                        self.assertEqual(guard.grid()['grid'][202,202],-1)
                        g=publish(np.full_like(frame,round(.55/4.99*65535)))
                        self.assertEqual(state(.12),100)
                        self.assertEqual(guard.grid()['grid'][202,202],100)
                        return

                # Low returns are distinct from unobserved cells even in
                # the operator-checked starting area. Only planning differs.
                for height in (.10,.20):
                    g=publish(np.full_like(frame,round((.76-height)/4.99*65535)))
                    self.assertEqual(state(.22),0 if observed else -1)
                    self.assertEqual(guard.grid()['grid'][202,204],50)
                    self.assertEqual(state(.62),0 if blind else -1)
                    if blind:
                        self.assertEqual(guard.grid()['grid'][202,212],-1)
                        # The second exposure visited (.875,.125), but the cell
                        # just behind the starting rectangle has never been seen.
                        self.assertEqual(state(.87),0)
                        self.assertEqual(state(-.63),-1)
                if observed:
                    # Missing depth cannot revoke prior visibility or clear a hazard.
                    other=np.zeros_like(frame)
                    other[44,20]=frame[44,101]
                    g=publish(other)
                    self.assertEqual(state(.22),0)
                    self.assertEqual(guard.grid()['grid'][202,204],50)
                    # The same pixel below floor level does not authorize driving.
                    g=publish(np.full_like(frame,round(.86/4.99*65535)))
                    self.assertEqual(state(.22),0 if binary else -1)
                    self.assertEqual(guard.grid()['grid'][202,204],50)
                    if binary:
                        # Repeated low observations cannot mask a new tall obstacle.
                        for _ in range(12):
                            g=publish(np.full_like(frame,round(.66/4.99*65535)))
                        self.assertEqual(state(.12),0)
                        self.assertEqual(guard.grid()['grid'][202,202],50)
                g=publish(frame)
                self.assertEqual(state(.22),0)
                self.assertEqual(guard.grid()['grid'][202,204],0)
                # A dense 21 cm surface populates the occupied layer.
                g=publish(np.full_like(frame,round(.55/4.99*65535)))
                self.assertEqual(state(.12),100)
                if strict:
                    until=time.monotonic()+2
                    while not inflated or inflated[-1]['stamp_ns']!=g['stamp_ns']:
                        self.assertLess(time.monotonic(),until)
                        spin(.02)
                    import cv2
                    y,x=np.ogrid[-9:10,-9:10]
                    expected=cv2.dilate((g['grid']==100).astype(np.uint8),(x*x+y*y<=81).astype(np.uint8))
                    np.testing.assert_array_equal(inflated[-1]['grid']==100,expected>0)
                    return
                if observed:
                    self.assertEqual(guard.grid()['grid'][202,202],100)
                    if visited:
                        g=publish(frame)
                        self.assertEqual(state(.12),100)  # Within the visited disc.
                        self.assertEqual(guard.grid()['grid'][202,202],100)
                    # One low view cannot erase a previously occupied surface.
                    g=publish(np.full_like(frame,round(.66/4.99*65535)))
                    self.assertEqual(state(.12),100)
                    self.assertEqual(guard.grid()['grid'][202,202],100)
                    if binary:
                        # Once the old high surface has been disproved by
                        # five deeper views, clearing must produce FREE, even
                        # when the independent clearance layer sees a drop.
                        for _ in range(5):
                            spin(.12)
                            g=publish(np.full_like(frame,round(.86/4.99*65535)))
                        self.assertEqual(state(.12),0)
                        self.assertEqual(guard.grid()['grid'][202,202],50)
                        g=publish(other)
                        self.assertEqual(state(.12),0)
                        self.assertEqual(guard.grid()['grid'][202,202],50)
                if soft:
                    end=time.monotonic()+2
                    while not inflated or inflated[-1]['stamp_ns']!=g['stamp_ns']:
                        self.assertLess(time.monotonic(),end)
                        spin(.02)
                    # Compare the complete inclusive Euclidean disc, including diagonals.
                    wall=g['grid']==100
                    self.assertTrue(wall.any())
                    expected=np.zeros_like(wall)
                    for i in range(-soft_cells,soft_cells+1):
                        for j in range(-soft_cells,soft_cells+1):
                            if i*i+j*j<=soft_cells**2:
                                expected |= np.roll(wall,(i,j),axis=(0,1))
                    np.testing.assert_array_equal(inflated[-1]['grid']==100,expected)
                    return

                # Two walls at distinct heights project to the same XY rays.
                # The unmeasured gap behind the first must remain unknown.
                od.pose.pose.position.x=3.
                q=od.pose.pose.orientation
                q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
                # Use the centre of column 304, away from rounding at 5.20 m.
                walls=np.full_like(frame,round(2.225/4.99*65535))
                walls[62:116,:]=round(.82/4.99*65535)
                g=publish(walls)
                line=g['grid'][201]
                self.assertEqual(line[276],100)
                self.assertEqual(line[290],-1)
                if not asynchronous:
                    self.assertEqual(line[304],100)
                    return
                # Camera at x=3m. A distant wall must not draw a ray or
                # artificial occupied ring, even in a translated world frame.
                self.assertEqual(line[304],-1)
                self.assertTrue(np.all(g['grid'][:,291:]==-1))
                od.pose.pose.position.x=4.4
                near=np.full_like(frame,round(.825/4.99*65535))
                g=publish(near)
                self.assertEqual(g['grid'][201,304],100)
                # Range is horizontal XY, not optical z. The middle of the
                # next wall lies within 1.5m but its sides are beyond range.
                od.pose.pose.position.x=6.
                wall=np.full_like(frame,round(1.425/4.99*65535))
                g=publish(wall)
                self.assertEqual(g['grid'][201,348],100)
                self.assertEqual(g['grid'][212,348],-1)
                self.assertEqual(g['grid'][201,276],100)
                self.assertEqual(guard.grid()['stamp_ns'],g['stamp_ns'])
            finally:
                node.destroy_node()
                rclpy.shutdown()
                if child.poll() is None:
                    os.killpg(child.pid,signal.SIGINT)
                    try: child.wait(timeout=10)
                    except subprocess.TimeoutExpired:
                        os.killpg(child.pid,signal.SIGKILL)
                        child.wait()

    def test_visual_deadline_preserves_separate_occupancy_gate(self):
        # No map, trigger or executor. A valid pose should get as far as the map check.
        with tempfile.TemporaryFile(mode='w+') as log:
            child = subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                'continuous:=true','occupancy_source:=rgbd','dynamic_depth:=true','odom_max_age_ms:=400',
                'fx_:=64.0','fy_:=64.0','cx_:=64.0','cy_:=64.0'],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init()
            node = rclpy.create_node('test_rgbd_odom_deadline')
            try:
                odom = node.create_publisher(Odometry,'/localization/odom',10)
                routes = []
                node.create_subscription(ContinuousRoute,'/real_world/objectnav/route',routes.append,10)
                end = time.monotonic()+15.
                while not routes or not odom.get_subscription_count():
                    self.assertLess(time.monotonic(),end)
                    rclpy.spin_once(node,timeout_sec=.05)
                for delay,reason in ((.32,'waiting_for_fresh_occupancy'),
                                     (.45,'waiting_for_fresh_rgbd_pose'),
                                     (.32,'waiting_for_fresh_occupancy')):
                    end = time.monotonic()+.8
                    routes.clear()
                    while time.monotonic()<end:
                        stamp = (node.get_clock().now()-Duration(seconds=delay)).to_msg()
                        msg = Odometry(header=Header(frame_id='world',stamp=stamp),child_frame_id='base_link')
                        msg.pose.pose.orientation.w=1.
                        odom.publish(msg)
                        rclpy.spin_once(node,timeout_sec=.02)
                    self.assertTrue(routes)
                    self.assertTrue(all(r.mode==0 for r in routes))
                    self.assertEqual(routes[-1].reason,reason)
            finally:
                node.destroy_node();rclpy.shutdown()
                if child.poll() is None:
                    os.killpg(child.pid,signal.SIGINT)
                    try:child.wait(timeout=10)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()

    def test_dynamic_depth_requires_clear_views_and_retains_neighbor_inflation(self):
        # No trigger or motor executor. A synthetic wall disappears on one side.
        with tempfile.TemporaryFile(mode='w+') as log:
            child = subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                'continuous:=true','occupancy_source:=rgbd','dynamic_depth:=true','planning_inflation:=0.475',
                'fx_:=128.0','fy_:=128.0','cx_:=64.0','cy_:=64.0'],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            rclpy.init()
            node = rclpy.create_node('test_observed_departure')
            try:
                depth=node.create_publisher(Image,'/real_world/normalized_depth',10)
                pose=node.create_publisher(Odometry,'/real_world/sensor_pose',10)
                grids={}
                for name in ('occupancy','inflated'):
                    node.create_subscription(OccupancyGrid,'/grid_map/'+name+'_grid',
                        lambda m,n=name: grids.update({n:grid_from_message(m)}),
                        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                def spin(s):
                    end=time.monotonic()+s
                    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
                end=time.monotonic()+15
                while not depth.get_subscription_count() or not pose.get_subscription_count():
                    self.assertLess(time.monotonic(),end)
                    spin(.1)
                spin(.4)
                bridge=CvBridge()
                wall=round(.82/4.99*65535)
                def send(left, count):
                    frame=np.full((128,128),wall,np.uint16)
                    frame[:,:64]=left
                    for _ in range(count):
                        img=bridge.cv2_to_imgmsg(frame,'16UC1')
                        img.header=Header(frame_id='camera_color_optical_frame',stamp=node.get_clock().now().to_msg())
                        od=Odometry(header=Header(frame_id='world',stamp=img.header.stamp),
                                    child_frame_id=img.header.frame_id)
                        od.pose.pose.position.z=.76
                        q=od.pose.pose.orientation
                        q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
                        pose.publish(od); depth.publish(img);spin(.13)
                def state(y,kind='occupancy'):
                    g=grids[kind]
                    x,y=np.floor(([.82,y]-g['origin_xy_m'])/g['resolution_m']).astype(int)
                    return g['grid'][y,x]
                send(wall,12)
                self.assertEqual(state(.22),100)
                send(65535,2)
                send(0,10)
                self.assertEqual(state(.22),100)
                send(65535,13)
                self.assertEqual(state(.22),0)
                self.assertEqual(state(-.22),100)
                self.assertEqual(state(.22,'inflated'),100)
                g=grids['occupancy']
                self.assertEqual(g['grid'][:,260:].max(),-1)
            finally:
                node.destroy_node();rclpy.shutdown()
                if child.poll() is None:
                    os.killpg(child.pid,signal.SIGINT)
                    try:child.wait(timeout=10)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()

    def test_depth_stream_is_independent_of_scans_and_delayed_semantic_updates(self):
        with tempfile.TemporaryFile(mode='w+') as log:
            child = subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                'continuous:=true','occupancy_source:=rgbd','fx_:=64.0','fy_:=64.0','cx_:=64.0','cy_:=64.0',
                'visual_recovery:=true','odom_max_age_ms:=400'],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            rclpy.init()
            node = rclpy.create_node('test_rgbd_occupancy')
            try:
                client = node.create_client(ApplyObservation, '/real_world/objectnav/apply_observation')
                base_pub = node.create_publisher(Odometry,'/localization/odom',10)
                status_pub = node.create_publisher(ContinuousStatus,'/real_world/objectnav/continuous_status',1)
                routes = []
                node.create_subscription(ContinuousRoute,'/real_world/objectnav/route',routes.append,10)
                depth = node.create_publisher(Image, '/real_world/normalized_depth', 10)
                pose = node.create_publisher(Odometry, '/real_world/sensor_pose', 10)
                grids = []
                node.create_subscription(OccupancyGrid, '/grid_map/occupancy_grid', grids.append,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                self.assertTrue(client.wait_for_service(timeout_sec=20.))
                def spin(seconds):
                    end = time.monotonic()+seconds
                    while time.monotonic()<end: rclpy.spin_once(node, timeout_sec=.02)
                def pair(metres=1.52):
                    img = CvBridge().cv2_to_imgmsg(np.full((128,128),round(metres/4.99*65535),np.uint16),'16UC1')
                    img.header = Header(frame_id='camera_color_optical_frame', stamp=node.get_clock().now().to_msg())
                    od = Odometry(header=Header(frame_id='world', stamp=copy.deepcopy(img.header.stamp)),
                                  child_frame_id=img.header.frame_id)
                    od.pose.pose.position.z = .76
                    q = od.pose.pose.orientation
                    q.x,q.y,q.z,q.w = -.5,.5,-.5,.5
                    return img,od
                def observe(img,od):
                    base = Odometry(header=od.header)
                    base.pose.pose.orientation.w = 1.
                    obs = NavigationObservation(episode_token=42, itm_score=.4, confidence_threshold=.45,
                        depth=img, camera_pose=od, robot_pose=base)
                    obs.detections.episode_token=obs.episode_token
                    obs.detections.header=copy.deepcopy(img.header)
                    f = client.call_async(ApplyObservation.Request(observation=obs))
                    rclpy.spin_until_future_complete(node, f, timeout_sec=4.)
                    self.assertTrue(f.done())
                    return f.result()
                spin(.5)
                self.assertEqual(node.count_subscribers('/real_world/front_scan'), 0)
                for fault in ('mismatch','wrong_frame','invalid','old','bad_pose'):
                    img,od = pair(0 if fault=='invalid' else 1.52)
                    if fault=='mismatch':od.header.stamp.nanosec ^= 1
                    if fault=='wrong_frame':od.child_frame_id='laser_front'
                    if fault=='old':
                        img.header.stamp.sec -= 2
                        od.header.stamp.sec -= 2
                    if fault=='bad_pose':od.pose.pose.orientation.x = float('nan')
                    depth.publish(img);pose.publish(od)
                    spin(.05)
                spin(1.1)
                self.assertFalse(grids)
                delayed = pair(.8)
                self.assertIn('fresh RGB-D',observe(*delayed).reason)
                # A valid exposure may age out before the semantic transaction.
                img,od = pair()
                depth.publish(img);pose.publish(od)
                spin(.65)
                self.assertIn('fresh RGB-D',observe(*delayed).reason)
                for _ in range(8):
                    img,od = pair()
                    depth.publish(img);pose.publish(od)
                    spin(.16)
                self.assertTrue(grids)
                result = observe(*delayed)
                self.assertTrue(result.accepted, result.reason)
                spin(1.2)
                grid = grid_from_message(grids[-1])
                self.assertEqual(grids[-1].header.stamp, img.header.stamp)
                def cells_near(x):
                    ix,iy = np.floor(([x,0.]-grid['origin_xy_m'])/grid['resolution_m']).astype(int)
                    return grid['grid'][iy-2:iy+3,ix-1:ix+2]
                self.assertTrue(np.any(cells_near(1.52)==100))
                self.assertTrue(np.all(cells_near(.8)==0))
                self.assertTrue(np.all(cells_near(-.8)==-1))
                def recovery_tick(reason='', stopped=False, token=42, previous=False):
                    img,od = pair()
                    base = Odometry(header=od.header,child_frame_id='base_link')
                    base.pose.pose.orientation.w=1.
                    base_pub.publish(base);depth.publish(img);pose.publish(od)
                    if reason:
                        status_pub.publish(ContinuousStatus(header=base.header,episode_token=token,
                            route_id=routes[-1].route_id-int(previous),reason=reason,stopped=stopped))
                    spin(.16)
                for _ in range(4):recovery_tick()
                self.assertEqual(routes[-1].reason,'waiting_for_trigger')
                self.assertEqual(routes[-1].episode_token,42)
                recovery_tick('visual_timeout')
                recovery_tick()
                self.assertEqual(routes[-1].reason,'visual_recovery')
                held=routes[-1].route_id
                recovery_tick('visual_ready',False)
                recovery_tick('visual_ready',True,43)
                recovery_tick('visual_ready',True,previous=True)
                self.assertEqual(routes[-1].route_id,held)
                recovery_tick('visual_ready',True)
                recovery_tick()
                self.assertGreater(routes[-1].route_id,held)
                self.assertEqual(routes[-1].reason,'waiting_for_trigger')
                self.assertTrue(all(r.mode==0 for r in routes))
            finally:
                node.destroy_node();rclpy.shutdown()
                if child.poll() is None:
                    os.killpg(child.pid,signal.SIGINT)
                    try: child.wait(timeout=10)
                    except subprocess.TimeoutExpired: os.killpg(child.pid,signal.SIGKILL);child.wait()
                log.seek(0)
                if child.returncode: print(log.read()[-1200:])
