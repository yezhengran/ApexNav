"""Actual ROS request/receipt/stop loop with synthetic transport and geometry."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from std_msgs.msg import String, Empty

from tests.unit.test_action_execution import request

ROOT = Path(__file__).resolve().parents[2]
CHILD = r'''
import sys, time, struct
from types import SimpleNamespace
from real_world_test_example import action_executor_node as node, action_sensors, can_odometry, tracer_turn_10deg
from tests.unit.test_environment_pose import pose
class IO:
    instance=None
    def __init__(self):
        IO.instance=self; self.cancelled=False; self.events=[]; self.sock=SimpleNamespace(close=lambda:None)
        self.x=0.; self.v=0.; self.last=time.monotonic(); self.enabled_at=None
        self.feedback=SimpleNamespace(check=lambda *a,**k:None,wheels=lambda:(0,0),latest={0x211:((0,0),0)})
    def send(self,ident,payload):
        self.advance()
        if ident==0x111:self.v=struct.unpack('>hhhh',payload)[0]/1000
        if ident==0x421:self.enabled_at=time.monotonic()+.04
        self.events.append(dict(id=ident,v=self.v))
    def advance(self):
        now=time.monotonic(); self.x+=self.v*(now-self.last); self.last=now
    def receive(self,wait=0):
        time.sleep(wait); self.advance()
        if self.enabled_at is not None and time.monotonic()>=self.enabled_at:
            self.feedback.latest[0x211]=((0,1),0)
class Sensors:
    def __init__(self,*a,**k):self.self_mask=None
    def start(self):pass
    def close(self):pass
    def pose(self):
        io=IO.instance; io.advance()
        # Late pose error exercises final acceptance. This transport stub does
        # not model steering response, so it cannot simulate sustained drift.
        deviation=min(max((io.x-.20)/.04,0.),1.) if sys.argv[2]=='navigation' else 0.
        return pose(x=io.x,y=.05*deviation,angle=6*deviation,mono=time.monotonic())
    def check(self,pose,cmd):
        if sys.argv[2]=='obstacle' and cmd!=(0,0): raise RuntimeError('synthetic obstacle')
node.ActionCanIO=IO; action_sensors.ActionSensors=Sensors
node.can.validate_interface=lambda x:None
can_odometry.interface_info=lambda:{}
tracer_turn_10deg.require_idle_commands=lambda:None
node.can.stop_and_check=lambda io:(io.send(0x111,node.motion_payload(0,0)) or dict(stationary_feedback_verified=True))
raise SystemExit(node.main(['--execute','--task-token','42','--sensor-directory','synthetic',
    '--calibration','synthetic','--output',sys.argv[1],'--seconds','30',
    '--motion-profile','navigation' if sys.argv[2]=='navigation' else 'strict']))
'''


class ActionExecutorROS(unittest.TestCase):
    def exercise(self, fault):
        rclpy.init(); node=rclpy.create_node('test_physical_executor_peer')
        pub=node.create_publisher(String,'/real_world/objectnav/action_request',10)
        stop=node.create_publisher(Empty,'/real_world/objectnav/stop',10)
        receipts=[]
        node.create_subscription(String,'/real_world/objectnav/action_receipt',lambda m:receipts.append(json.loads(m.data)),10)
        try:
            with tempfile.TemporaryDirectory() as tmp:
                path=Path(tmp); run=path/'run'
                with (path/'child.log').open('w+') as log:
                    child=subprocess.Popen([sys.executable,'-c',CHILD,str(run),fault],cwd=ROOT,stdout=log,stderr=log)
                    try:
                        deadline=time.monotonic()+8
                        while pub.get_subscription_count()!=1 and child.poll() is None and time.monotonic()<deadline:
                            rclpy.spin_once(node,timeout_sec=.03)
                        self.assertEqual(pub.get_subscription_count(),1)
                        # Executor passive health phase finishes at two seconds.
                        until=time.monotonic()+2.2
                        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.03)
                        req=request(); req['issued_ns']=time.time_ns(); pub.publish(String(data=json.dumps(req)))
                        sent=time.monotonic(); cancelled=False
                        deadline=sent+17
                        while child.poll() is None and time.monotonic()<deadline:
                            rclpy.spin_once(node,timeout_sec=.02)
                            if fault=='stop' and not cancelled and time.monotonic()-sent>.6:
                                stop.publish(Empty()); cancelled=True
                        if child.poll() is None: child.terminate(); child.wait(timeout=4)
                        # Drain receipts already queued when child exited.
                        for _ in range(5):rclpy.spin_once(node,timeout_sec=.03)
                        log.seek(0); output=log.read()
                        self.assertTrue((run/'summary.json').is_file(),output)
                        result=json.loads((run/'summary.json').read_text())
                        self.assertEqual(len(receipts),1,output)
                        self.assertEqual(receipts[0]['task_token'],42)
                        self.assertTrue(receipts[0]['stopped'])
                        events=json.loads((run/'can-events.json').read_text())
                        self.assertEqual(events[-1]['v'],0.)
                        if fault in ('ok','navigation'):
                            self.assertEqual(receipts[0]['status'],'completed',output)
                            self.assertGreater(receipts[0]['measurement']['forward_m'],.24)
                            if fault=='navigation':
                                self.assertEqual(receipts[0]['motion_profile'],'navigation')
                                self.assertAlmostEqual(receipts[0]['measurement']['lateral_m'],.05)
                        else:
                            self.assertEqual(receipts[0]['status'],'failed',output)
                            self.assertFalse(result['completed'])
                        if fault=='obstacle':self.assertTrue(all(e['v']==0 for e in events))
                    finally:
                        if child.poll() is None:child.terminate(); child.wait(timeout=4)
        finally:
            node.destroy_node(); rclpy.shutdown()

    def test_environment_receipt_after_observed_stop(self):self.exercise('ok')
    def test_navigation_profile_allows_measured_error_and_still_stops(self):self.exercise('navigation')
    def test_obstacle_prevents_motor_command(self):self.exercise('obstacle')
    def test_ros_stop_interrupts_active_action(self):self.exercise('stop')
