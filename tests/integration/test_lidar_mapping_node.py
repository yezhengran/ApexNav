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
    def exercise(self, delay=False, gap=False):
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
                    command=[sys.executable,'-m','real_world_test_example.lidar_mapping_node']
                    if delay:
                        script='''
import sys,time
from real_world_test_example import lidar_mapping_node as node
original=node.scan_geometry
calls=0
def delayed(data,mount,now_mono,now_wall):
    global calls
    calls+=1
    if calls==30:
        time.sleep(.22)
        now_mono,now_wall=time.monotonic(),time.time()
    return original(data,mount,now_mono,now_wall)
node.scan_geometry=delayed
raise SystemExit(node.main(sys.argv[1:]))
'''
                        command=[sys.executable,'-c',script]
                    child=subprocess.Popen([*command,'--run','--sensor-directory',str(root),'--seconds','6'],stdout=log,stderr=log)
                    begin=time.monotonic();sequence=0;last=0.
                    while child.poll() is None and time.monotonic()-begin<9:
                        now=time.monotonic()
                        if now-begin<3 and now-last>.05:
                            last=now;wall=time.time()
                            p=dict(pose(x=.02*(now-begin),sequence=sequence,mono=now,wall=wall),scan_profile='front150')
                            if gap:p['registration_profile']='front150_navigation'
                            history.append(p);history=history[-30:]
                            scan=dict(index=sequence,receive_wall_s=wall,receive_monotonic_s=now,ranges_mm=room_scan(meta))
                            # Delay publication, not acquisition; real missing
                            # sensor timestamps must still be rejected.
                            if not (gap and 1.<now-begin<1.45):
                                atomic('environment-pose',dict(state='tracking',source='lidar',session_id='fixture',history=history))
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
                    if gap:
                        self.assertGreater(odoms[-1].pose.pose.position.x,.05,detail)
                    if delay:
                        report=json.loads(detail.strip().splitlines()[-1])
                        self.assertTrue(report['snapshot_refreshes'],detail)
                        self.assertGreater(report['snapshot_refreshes'][0]['age_s'],.2)
                        self.assertGreater(len(scans),20,detail)
        finally:
            if child is not None and child.poll() is None:child.terminate();child.wait(timeout=5)
            node.destroy_node();rclpy.shutdown()

    def test_laser_pose_scan_and_freshness_without_camera(self):self.exercise()
    def test_delayed_map_read_refreshes_but_real_stream_loss_still_stops(self):self.exercise(delay=True)
    def test_navigation_transport_gap_resumes_but_persistent_loss_stops(self):self.exercise(gap=True)


if __name__=='__main__':unittest.main()
