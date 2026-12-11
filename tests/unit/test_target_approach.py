"""Direct target approach geometry and faults; no devices, ROS or cloud."""
import math
import io
import json
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from real_world_test_example import target_approach as approach
from real_world_test_example.action_execution import StopProbe
from real_world_test_example.laser_registration import transform
from tests.unit.test_environment_pose import pose
from tests.unit.test_laser_registration import room, observe


class TargetApproachTests(unittest.TestCase):
    def test_missing_revolution_build_fails_before_can_or_camera_access(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); plan=root/'plan.json'; plan.write_text('{}')
            output=root/'result'
            with (patch.object(approach,'load_plan',return_value=dict(target='plant')),
                  patch('real_world_test_example.probe_sensors.URG_REVOLUTION_BINARY',root/'missing'),
                  patch('real_world_test_example.probe_sensors.subprocess.Popen') as launch,
                  patch('real_world_test_example.can_odometry.interface_info') as interface,
                  patch.object(approach,'ActionCanIO') as can_io,
                  patch('sys.stdout',new_callable=io.StringIO)):
                code=approach.main(['--execute','--plan',str(plan),'--output',str(output),
                                    '--laser-self-mask',str(root/'mask.json')])
            self.assertEqual(code,1)
            result=json.loads((output/'summary.json').read_text())
            self.assertFalse(result['nonzero_command_sent'])
            self.assertIn('FileNotFoundError',result['error'])
            launch.assert_not_called();interface.assert_not_called();can_io.assert_not_called()

    def test_lidar_feedback_reaches_one_metre_goal_despite_yaw_gain_and_zero_can_odometry(self):
        p=pose(x=0.,mono=100.);p['yaw_rad']=0.
        goal=np.array([.92,-.098]);guard=approach.ApproachGuard(goal,p,(0,0),100.)
        x=y=yaw=0.;now=100.
        for sequence in range(2300):
            now+=.02;p=pose(x=x,mono=now,sequence=sequence+2);p['xy_m']=[x,y];p['yaw_rad']=yaw
            command,result=guard.command(p,(0,0),now)  # CAN cannot determine progress.
            if command==(0,0):break
            v,w=command[0]/1000,command[1]/1000*1.35
            x+=(v*math.cos(yaw)+w*.13*math.sin(yaw))*.02
            y+=(v*math.sin(yaw)-w*.13*math.cos(yaw))*.02
            yaw+=w*.02
        else:self.fail('Known synthetic approach did not finish')
        self.assertLess(result['remaining_m'],.035)
        self.assertLess(guard.length-result['progress_m'],.013)
        self.assertLess(now-100,45)
        self.assertLess(abs(result['lateral_m']),.03)

    def test_invalid_goal_pose_stall_and_deadline_stop(self):
        p=pose(x=0.,mono=100.)
        for goal in ([1.01,0],[-.2,0],[.2,.2]):
            with self.assertRaises(StopProbe):approach.ApproachGuard(goal,p,(0,0),100.)
        for failure in ('stale','stall','delay','lateral'):
            guard=approach.ApproachGuard([.5,0],p,(0,0),100.)
            with self.subTest(failure=failure),self.assertRaises(StopProbe):
                if failure=='stale':guard.command(p,(0,0),100.21)
                elif failure=='delay':guard.command(p,(0,0),100.11)
                elif failure=='lateral':
                    q=pose(x=.1,mono=100.02);q['xy_m'][1]=.11;guard.command(q,(0,0),100.02)
                else:
                    for i in range(110):
                        now=100+(i+1)*.02;guard.command(pose(x=0,mono=now),(0,0),now)

    def test_anchor_accounts_for_scanner_lever_arm_and_session_origin(self):
        base=transform(.04,-.02,.03);ex=transform(.15,.035,-.02)
        reference=room();current=observe(reference,np.linalg.inv(ex)@base@ex)
        meta=dict(angle_min_rad=-2.,angle_increment_rad=.006,count=682,model='test')
        livepose=pose(x=.01,mono=100.);livepose['xy_m']=[.01,.02];livepose['yaw_rad']=.005
        plan=dict(reference_scan_data=dict(metadata=meta,scan=dict(ranges_mm=[1])),
            laser_mount=dict(translation_m=[.15,.035,.25],yaw_rad=-.02),goal_reference_xy_m=[.9,-.1],
            plane_point_reference_xy_m=[1.6,0.],plane_normal_reference_xy=[1.,0.])
        live=dict(metadata=meta,scan=dict(ranges_mm=[2]),pose=livepose)
        with patch.object(approach,'scan_cloud',side_effect=lambda r,*_,**kw:{1:reference,2:current}[r[0]]):
            goal,point,normal,audit=approach.anchor_goal(plan,live)
        expected=transform(.01,.02,.005)@np.linalg.inv(base)
        np.testing.assert_allclose(goal,(expected@[.9,-.1,1.])[:2],atol=1e-5)
        np.testing.assert_allclose(point,(expected@[1.6,0.,1.])[:2],atol=1e-5)
        np.testing.assert_allclose(normal,expected[:2,:2]@[1.,0.],atol=1e-5)

    def exercise_runtime(self,fault):
        class IO:
            def __init__(self):
                self.cancelled=False;self.x=0.;self.v=0.;self.last=time.monotonic();self.events=[]
                self.feedback=SimpleNamespace(check=lambda *a,**k:None,wheels=lambda:(0,0))
            def advance(self):
                now=time.monotonic();self.x+=self.v*(now-self.last);self.last=now
            def receive(self,wait=0):time.sleep(wait);self.advance()
            def send(self,ident,payload):
                import struct
                self.advance();self.v=struct.unpack('>hhhh',payload)[0]/1000;self.events.append(self.v)
        io=IO()
        def sample():
            io.advance();return pose(x=io.x,mono=time.monotonic())
        def check(p,cmd):
            if fault and io.x>.005:raise StopProbe('obstacle')
        sensors=SimpleNamespace(pose=sample,check=check)
        guard=approach.ApproachGuard([.06,0.],sample(),(0,0),time.monotonic())
        def stop(io):
            io.send(0x111,approach.motion_payload(0,0));return dict(stationary_feedback_verified=True)
        with patch.object(approach.can,'stop_and_check',side_effect=stop):
            result=approach.execute_guard(io,sensors,guard)
        self.assertEqual(result['reached'],not fault,result)
        self.assertEqual(io.events[-1],0.)
        if not fault:self.assertTrue(result['environmental_stop_verified'])
        return result

    def test_runtime_reports_goal_only_after_stopping(self):self.exercise_runtime(False)
    def test_runtime_obstacle_stops_without_success(self):self.exercise_runtime(True)


if __name__=='__main__':unittest.main()
