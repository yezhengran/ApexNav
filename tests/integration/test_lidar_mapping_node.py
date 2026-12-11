"""Real ROS bridge over synthetic atomic files; no camera, CAN or lidar I/O."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String,Empty
from tests.unit.test_laser_sector import MOUNT,room_scan
from tests.unit.test_record_static_sensors import fixture
from tests.unit.test_environment_pose import pose


class LidarMappingBridgeROS(unittest.TestCase):
    def test_laser_pose_scan_and_freshness_without_camera(self):
        rclpy.init();node=rclpy.create_node('test_lidar_bridge');scans=[];odoms=[];statuses=[];stops=[]
        node.create_subscription(LaserScan,'/real_world/front_scan',scans.append,10)
        node.create_subscription(Odometry,'/localization/odom',odoms.append,10)
        node.create_subscription(String,'/real_world/localization_status',lambda m:statuses.append(json.loads(m.data)),10)
        node.create_subscription(Empty,'/real_world/objectnav/stop',stops.append,10)
        child=None
        try:
            with tempfile.TemporaryDirectory() as directory:
                root=Path(directory);(root/'laser-mount.json').write_text(json.dumps(MOUNT))
                meta=fixture()[0];history=[]
                def atomic(name,data):
                    p=root/(name+'.tmp');p.write_text(json.dumps(data));p.replace(root/(name+'.json'))
                with (root/'log').open('w+') as log:
                    child=subprocess.Popen([sys.executable,'-m','real_world_test_example.lidar_mapping_node',
                        '--run','--sensor-directory',str(root),'--seconds','6'],stdout=log,stderr=log)
                    begin=time.monotonic();sequence=0;last=0.
                    while child.poll() is None and time.monotonic()-begin<9:
                        now=time.monotonic()
                        if now-begin<3 and now-last>.05:
                            last=now;wall=time.time()
                            p=dict(pose(x=.02*(now-begin),sequence=sequence,mono=now,wall=wall),scan_profile='front150')
                            history.append(p);history=history[-30:]
                            atomic('environment-pose',dict(state='tracking',source='lidar',session_id='fixture',history=history))
                            scan=dict(index=sequence,receive_wall_s=wall,receive_monotonic_s=now,ranges_mm=room_scan(meta))
                            atomic('laser-scan',dict(metadata=meta,scan=scan,pose=p,scan_profile='front150',session_id='fixture'))
                            sequence+=1
                        rclpy.spin_once(node,timeout_sec=.01)
                    for _ in range(5):rclpy.spin_once(node,timeout_sec=.02)
                    log.seek(0);detail=log.read()
                    self.assertEqual(child.poll(),1,detail)  # Synthetic publisher deliberately stops.
                    self.assertGreater(len(scans),5,detail);self.assertGreater(len(odoms),5,detail)
                    self.assertTrue(np.isnan(scans[-1].ranges[0]));self.assertTrue(np.isfinite(scans[-1].ranges[340]))
                    self.assertAlmostEqual(odoms[-1].twist.twist.linear.x,.02,delta=.001)
                    self.assertTrue(all(s['source']=='lidar' for s in statuses))
                    self.assertEqual(statuses[-1]['state'],'stopped');self.assertTrue(stops)
                    self.assertIn('expired',detail)
        finally:
            if child is not None and child.poll() is None:child.terminate();child.wait(timeout=5)
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
