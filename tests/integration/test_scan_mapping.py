"""Actual mapper/scan health with synthetic ROS sensors; no camera or CAN."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

from real_world_test_example.tracer_scan import check_health

SENSORS = r'''
import json, time, sys
import numpy as np
import rclpy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String
rclpy.init(); node=rclpy.create_node('synthetic_scan_sensors'); bridge=CvBridge()
op=node.create_publisher(Odometry,'/localization/odom',10)
pp=node.create_publisher(Odometry,'/real_world/sensor_pose',10)
dp=node.create_publisher(Image,'/real_world/normalized_depth',10)
sp=node.create_publisher(String,'/real_world/sensor_status',10)
tp=None
from pathlib import Path
try:
    while rclpy.ok():
        now=node.get_clock().now().to_msg()
        o=Odometry();o.header.stamp=now;o.header.frame_id='world';o.child_frame_id='base_link';o.pose.pose.orientation.w=1.;op.publish(o)
        p=Odometry();p.header=o.header;p.child_frame_id='camera_color_optical_frame'
        p.pose.pose.position.x=-.15;p.pose.pose.position.z=.76
        p.pose.pose.orientation.x=-.5;p.pose.pose.orientation.y=.5;p.pose.pose.orientation.z=-.5;p.pose.pose.orientation.w=.5
        d=bridge.cv2_to_imgmsg(np.full((48,64),round(2./4.99*65535),np.uint16),'16UC1');d.header=p.header
        pp.publish(p);dp.publish(d);sp.publish(String(data=json.dumps(dict(state='streaming'))))
        if Path(sys.argv[1]).exists() and tp is None:
            tp=node.create_publisher(Twist,'/test/unexpected_velocity',10)
        if tp is not None:tp.publish(Twist())
        rclpy.spin_once(node,timeout_sec=.05)
except KeyboardInterrupt:pass
finally:node.destroy_node();rclpy.shutdown()
'''

CHILD = r'''
import json, subprocess, sys
from real_world_test_example import scan_mapping_node
original=subprocess.Popen
sensor_code=sys.argv[1]; inject=sys.argv[2]
def launch(command, **kwargs):
    if 'real_world_test_example.sensor_node' in command:
        command=[sys.executable,'-c',sensor_code,inject]
    return original(command, **kwargs)
subprocess.Popen=launch
raise SystemExit(scan_mapping_node.main(sys.argv[3:]))
'''


class TestScanMapping(unittest.TestCase):
    def test_live_health_recording_and_unexpected_controller(self):
        for fault in (False, True):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory(prefix='apexnav-scan-map-test-') as tmp:
                root=Path(tmp); mount=root/'mount.json'; health=root/'health.json'; finish=root/'finish'
                mount.write_text(json.dumps(dict(translation_m=[-.15,0.,.76],quaternion_xyzw=[-.5,.5,-.5,.5])))
                with (root/'test.log').open('w+') as log:
                    child=subprocess.Popen([sys.executable,'-c',CHILD,SENSORS,str(root/'inject'),
                        '--run','--output',str(root/'output'),'--calibration',str(mount),
                        '--health',str(health),'--finish',str(finish),'--session','test',
                        '--intrinsics','60','60','32','24'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    try:
                        deadline=time.monotonic()+18; valid=False
                        while time.monotonic()<deadline and child.poll() is None:
                            try:
                                check_health(health,'test',time.time()); valid=True;break
                            except (OSError,ValueError,RuntimeError):time.sleep(.05)
                        log.flush();log.seek(0);detail=log.read()[-4000:]
                        if not valid:
                            for name in ('health.json','output/planner.log','output/sensors.log'):
                                path=root/name
                                if path.exists():detail += '\n'+name+': '+path.read_text()[-3000:]
                        self.assertTrue(valid, detail)
                        (root/('inject' if fault else 'finish')).touch()
                        child.wait(timeout=15)
                        self.assertEqual(child.returncode,1 if fault else 0,detail)
                        summary=json.loads((root/'output/summary.json').read_text())
                        self.assertGreater(summary['observations'],0)
                        self.assertGreater(summary['odometry_samples'],0)
                        self.assertFalse(summary['can_transmitter'])
                        self.assertFalse(summary['navigation_success'])
                        self.assertEqual(summary['trajectory_count'],0)
                        self.assertTrue((root/'output/observations.npz').is_file())
                        self.assertEqual(json.loads(health.read_text())['state'],'stopped')
                        if fault:self.assertIn('Unexpected velocity publisher',summary['error'])
                    finally:
                        if child.poll() is None:os.killpg(child.pid,signal.SIGTERM)
                        try:child.wait(timeout=10)
                        except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()


if __name__=='__main__':unittest.main()
