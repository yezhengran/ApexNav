"""Actual ROS/C++ occupancy with synthetic laser/RGB-D; no devices or models."""
import copy
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import numpy as np
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from real_world_test_example.map_archive import MapArchive
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from plan_env.msg import NavigationObservation, DetectionAssociation
from plan_env.srv import ApplyObservation


class Front150MappingROS(unittest.TestCase):
    def test_laser_occupancy_camera_semantics_and_stale_barrier(self):
        with tempfile.TemporaryDirectory(prefix='front150-map-') as directory:
            root=Path(directory)
            with (root/'planner.log').open('w+') as log:
                child=subprocess.Popen(['ros2','launch','exploration_manager','objectnav_physical.launch.py',
                    'fx_:=64.0','fy_:=64.0','cx_:=64.0','cy_:=64.0'],
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                rclpy.init();node=rclpy.create_node('test_front150_map')
                archive=None
                try:
                    client=node.create_client(ApplyObservation,'/real_world/objectnav/apply_observation')
                    self.assertTrue(client.wait_for_service(timeout_sec=30.))
                    scan_pub=node.create_publisher(LaserScan,'/real_world/front_scan',10)
                    pose_pub=node.create_publisher(Odometry,'/real_world/laser_pose',10)
                    clouds={};associations=[];grids={}
                    archive=MapArchive(root/'archive')
                    def grid(kind,msg):
                        grids[kind]=msg;archive.add_grid(kind,msg)
                    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
                    for kind,topic in (('occupancy','occupancy_grid'),('inflated','inflated_grid')):
                        node.create_subscription(OccupancyGrid,'/grid_map/'+topic,
                            lambda m,k=kind:grid(k,m),qos)
                    def cloud(kind,msg):
                        clouds[kind]=point_cloud2.read_points_numpy(msg,field_names=('x','y'),skip_nans=True)
                    for kind in ('occupied','free','unknown'):
                        node.create_subscription(PointCloud2,'/grid_map/'+kind,lambda m,k=kind:cloud(k,m),10)
                    node.create_subscription(DetectionAssociation,'/detector/associations',associations.append,10)
                    def spin(seconds):
                        end=time.monotonic()+seconds
                        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
                    def call(req):
                        future=client.call_async(req)
                        rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
                        self.assertTrue(future.done());return future.result()
                    def request():
                        f=NavigationObservation();f.episode_token=time.time_ns();f.itm_score=.4;f.confidence_threshold=.45
                        f.depth=CvBridge().cv2_to_imgmsg(np.full((128,128),int(.8/4.99*65535),np.uint16),'16UC1')
                        f.depth.header.stamp=node.get_clock().now().to_msg();f.depth.header.frame_id='camera_color_optical_frame'
                        f.camera_pose.header=copy.deepcopy(f.depth.header);f.robot_pose.header=copy.deepcopy(f.depth.header)
                        f.robot_pose.pose.pose.orientation.w=1.
                        q=f.camera_pose.pose.pose.orientation;q.x=-.5;q.y=.5;q.z=-.5;q.w=.5
                        f.camera_pose.pose.pose.position.z=.76
                        return ApplyObservation.Request(observation=f)
                    self.assertIn('fresh laser',call(request()).reason)
                    mode=['normal']
                    def publish():
                        stamp=node.get_clock().now().to_msg()
                        scan=LaserScan();scan.header=Header(stamp=stamp,frame_id='laser_front')
                        scan.angle_min=-340*2*math.pi/1024;scan.angle_increment=2*math.pi/1024
                        scan.angle_max=scan.angle_min+681*scan.angle_increment
                        scan.range_min=.02;scan.range_max=5.6;scan.scan_time=.1
                        # Deliberately include side/rear rays: the C++ boundary must
                        # crop independently even if an upstream publisher is wrong.
                        scan.ranges=[2.]*682
                        pose=Odometry();pose.header=Header(stamp=copy.deepcopy(stamp),frame_id='world');pose.child_frame_id='laser_front'
                        pose.pose.pose.orientation.w=1.;pose.pose.pose.position.z=.25
                        if mode[0]=='invalid':scan.angle_increment=float('nan')
                        elif mode[0]=='mismatch':pose.header.stamp.nanosec=(stamp.nanosec+1)%10**9
                        pose_pub.publish(pose);scan_pub.publish(scan)
                    timer=node.create_timer(.1,publish);spin(1.5)
                    def near(kind,p,r=.1):
                        data=clouds.get(kind,np.empty((0,2)))
                        return len(data)>0 and np.any(np.linalg.norm(data-np.asarray(p),axis=1)<r)
                    self.assertTrue(near('occupied',[2.,0.]))
                    self.assertTrue(near('free',[1.,0.]))
                    self.assertFalse(near('occupied',[0.,2.]))
                    self.assertFalse(near('free',[0.,1.]))
                    self.assertTrue(near('unknown',[0.,1.]))
                    self.assertFalse(near('free',[-.5,0.]))
                    self.assertEqual(set(grids),{'occupancy','inflated'})
                    raw=grids['occupancy'];info=raw.info
                    self.assertEqual(len(raw.data),info.width*info.height)
                    self.assertEqual(raw.header.frame_id,'world')
                    self.assertAlmostEqual(info.resolution,.05)
                    def cell(x,y):
                        ix=int(math.floor((x-info.origin.position.x)/info.resolution))
                        iy=int(math.floor((y-info.origin.position.y)/info.resolution))
                        return raw.data[iy*info.width+ix]
                    self.assertEqual(cell(1.,.025),0)
                    self.assertEqual(cell(.025,1.),-1)  # Detect internal/ROS transposition.
                    self.assertEqual(cell(2.025,.025),100)
                    self.assertEqual(raw.data[-1],-1)  # Full map, including last row/column.
                    for bad in ('invalid','mismatch'):
                        mode[0]=bad;spin(.7)
                        self.assertIn('fresh laser',call(request()).reason,bad)
                    mode[0]='normal';spin(.3)
                    before=set(map(tuple,clouds['occupied']))
                    req=request();f=req.observation
                    # Elevated semantic cluster in otherwise laser-free space.
                    xyz=np.array([[x,y,z] for x in np.arange(.9,1.11,.04)
                        for y in np.arange(-.12,.13,.04) for z in np.arange(.8,1.01,.06)],np.float32)
                    f.detections.header=Header(stamp=f.depth.header.stamp,frame_id='world')
                    f.detections.episode_token=f.episode_token
                    f.detections.point_clouds=[point_cloud2.create_cloud_xyz32(f.detections.header,xyz)]
                    f.detections.confidence_scores=[.8];f.detections.label_indices=[0]
                    reply=call(req);self.assertTrue(reply.accepted,reply.reason)
                    spin(.4)
                    self.assertTrue(associations)
                    self.assertGreater(associations[-1].candidate_ids[0],0,associations[-1].reasons)
                    self.assertEqual(set(map(tuple,clouds['occupied'])),before)
                    self.assertFalse(near('occupied',[.8,0.]))
                    report=archive.close()
                    self.assertTrue(report['completed'])
                    with np.load(root/'archive/occupancy.npz',allow_pickle=False) as saved:
                        self.assertEqual(saved['grid'].shape,(info.height,info.width))
                    self.assertTrue((root/'archive/occupancy.pgm').exists())
                finally:
                    if archive is not None and not archive.index_file.closed:
                        archive.close('test exited before final assertions')
                    node.destroy_node();rclpy.shutdown()
                    os.killpg(child.pid,signal.SIGINT)
                    try:child.wait(timeout=10)
                    except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
                log.seek(0);text=log.read()
                self.assertIn('[Observation applied]',text)


if __name__=='__main__':unittest.main()
