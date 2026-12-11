"""Real actuator policy under synthetic pose/transport; no physical devices."""
import json
import math
from pathlib import Path
import struct
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example.action_execution import (ActionGuard, ObservedFloor, StopProbe,
    motion_payload, validate_request)
from real_world_test_example.action_executor_node import CommandWatchdog, ActionCanIO, Feedback, execute_action, main
from real_world_test_example.action_sensors import dense_points
from real_world_test_example.objectnav_node import budget_ledger
from tests.unit.test_environment_pose import pose


def request(action=1):
    return dict(task_token=42, request_id=1, action=action, issued_ns=100_000_000_000,
        forward_m=.25 if action == 1 else 0., yaw_rad=0. if action == 1 else math.pi/10*(1 if action==2 else -1),
        max_linear_m_s=.03, max_angular_rad_s=.1, max_duration_s=15.)


class ActionExecutionTests(unittest.TestCase):
    def test_turn_feedback_tolerance_keeps_forward_and_stop_checks(self):
        feedback = Feedback()
        with self.assertRaisesRegex(StopProbe, 'v=-8 mm/s'):
            feedback.update(0x221, struct.pack('>hhhh', -8, 70, 0, 0), 100.)
        feedback.turning = True
        for v in (-10, -8, 0, 8, 10):
            feedback.update(0x221, struct.pack('>hhhh', v, 70, 0, 0), 100.)
        for value in [(-11, 70, 0, 0), (11, 70, 0, 0), (0, 181, 0, 0),
                      (0, -181, 0, 0), (0, 70, 1, 0), (0, 70, 0, 1)]:
            with self.subTest(value=value), self.assertRaises(StopProbe):
                feedback.update(0x221, struct.pack('>hhhh', *value), 100.)
        feedback.update(0x211, struct.pack('>BBHHBB', 0, 1, 250, 0, 0, 0), 100.)
        feedback.update(0x311, struct.pack('>ii', 0, 0), 100.)
        feedback.update(0x221, struct.pack('>hhhh', -8, 0, 0, 0), 100.)
        with self.assertRaisesRegex(StopProbe, 'not stationary'):
            feedback.check(100., stationary=True)
        feedback.turning = False
        with self.assertRaisesRegex(StopProbe, 'linear_limit='):
            feedback.check(100.)

    def test_turn_tolerance_restored_after_fault_and_stop(self):
        io = Mock(cancelled=False)
        io.feedback = Feedback()
        io.feedback.latest = {0x211: ((0, 1, 250, 0, 0, 0), 100.),
                              0x221: ((0, 0, 0, 0), 100.), 0x311: ((0, 0), 100.)}
        sensors = Mock(); sensors.pose.return_value = pose()
        sensors.check.side_effect = StopProbe('synthetic obstacle')
        def receive(_):
            self.assertTrue(io.feedback.turning)
            io.feedback.update(0x221, struct.pack('>hhhh', -8, 70, 0, 0), 100.)
        io.receive.side_effect = receive
        watch = Mock()
        with patch('time.monotonic', return_value=100.), patch('time.sleep'), \
             patch('real_world_test_example.action_executor_node.can.stop_and_check',
                   return_value={'stationary_feedback_verified': True}):
            result = execute_action(request(2), io, sensors, watch)
        self.assertEqual(result['status'], 'failed')
        self.assertIn('synthetic obstacle', result['error'])
        self.assertFalse(io.feedback.turning)
        watch.send.assert_not_called()
        watch.trip.assert_called_once()

    def test_protocol_replay_identity_age_shape_and_units(self):
        r = request(); self.assertEqual(validate_request(r,42,0,r['issued_ns']),r)
        for key, bad in [('task_token',43), ('request_id',True), ('issued_ns',0),
                         ('forward_m',25), ('yaw_rad',1), ('max_linear_m_s',30),
                         ('max_angular_rad_s',float('nan')), ('action',0)]:
            with self.subTest(key=key), self.assertRaises(StopProbe):
                validate_request(dict(r, **{key:bad}),42,0,r['issued_ns'])
        with self.assertRaises(StopProbe): validate_request(r,42,1,r['issued_ns'])

    def test_wire_allows_only_bounded_actions_and_corrections(self):
        for v,w in [(0,100),(0,-100),(30,60),(30,-60),(0,0)]:
            raw=motion_payload(v,w); self.assertEqual(struct.unpack('>hhhh',raw),(v,w,0,0))
            ActionCanIO.validate_outgoing(0x111,raw)
        for v,w in [(-1,0),(31,0),(30,61),(0,101),(True,0)]:
            with self.assertRaises(StopProbe): motion_payload(v,w)
        with self.assertRaises(StopProbe): ActionCanIO.validate_outgoing(0x111,struct.pack('>hhhh',0,0,1,0))

    def test_environment_forward_not_wheels_drives_progress_and_correction(self):
        guard=ActionGuard(request(),pose(),(0,0),100.)
        cmd,_=guard.command(pose(x=.1,y=.01,angle=1),(250,250),100.02)
        self.assertGreater(cmd[0],0); self.assertLess(cmd[1],0)
        cmd,result=guard.command(pose(x=.249),(250,250),100.04)
        self.assertEqual(cmd,(0,0)); self.assertAlmostEqual(result['forward_m'],.249)

    def test_both_turn_signs_and_final_tolerance(self):
        for action,angle in [(2,17.8),(3,-17.8)]:
            guard=ActionGuard(request(action),pose(),(0,0),100.)
            self.assertEqual(guard.command(pose(angle),(0,0),100.02)[0],(0,0))
            guard.final(pose(angle),100.03)
            with self.assertRaises(StopProbe): guard.final(pose(angle=5),(100.04))

    def test_limits_and_no_fallback(self):
        for bad in [dict(pose(),source='can'), pose(mono=99),pose(x=.271),pose(y=.036),pose(angle=6)]:
            guard=ActionGuard(request(),pose(),(0,0),100.)
            with self.assertRaises(StopProbe): guard.command(bad,(0,0),100.02)
        guard=ActionGuard(request(),pose(),(0,0),100.)
        with self.assertRaises(StopProbe): guard.command(pose(),(0,0),100.11)
        guard=ActionGuard(request(),pose(),(0,0),100.)
        with self.assertRaises(StopProbe): guard.command(pose(),(401,401),100.02)

    def test_floor_unknown_obstacle_height_and_stale_are_rejected(self):
        scene=ObservedFloor()
        scene.frame_stamp=scene.scan_stamp=1000.
        with self.assertRaisesRegex(StopProbe,'Unobserved'): scene.check(pose(),(30,0),1000.)
        x,y=np.meshgrid(np.arange(-1,1,.02),np.arange(-1,1,.02))
        points=np.column_stack((x.ravel(),y.ravel(),np.zeros(x.size)))
        scene.update_depth(points,1000.1); scene.update_laser(np.empty((0,2)),1000.1)
        scene.check(pose(),(30,0),1000.1)
        # An elevated desk edge still blocks the full equipped robot envelope.
        scene.update_depth(np.array([[.3,0,.8]]),1000.2)
        with self.assertRaisesRegex(StopProbe,'Obstacle'): scene.check(pose(),(30,0),1000.2)
        with self.assertRaisesRegex(StopProbe,'stale'): scene.check(pose(),(0,0),1001.)

    def test_full_resolution_depth_does_not_erase_single_pixel_obstacle(self):
        depth=np.ones((100,100),np.float32)
        k=np.array([[100,0,50],[0,100,50],[0,0,1.]])
        points=dense_points(depth,k,np.eye(3),np.zeros(3))
        self.assertEqual(len(points),10000)
        np.testing.assert_allclose(points[1234],[-.16,-.38,1.])

    def test_watchdog_latch_prevents_nonzero_resume(self):
        io=Mock()
        with patch('time.monotonic',return_value=100.): watch=CommandWatchdog(io)
        with patch('time.monotonic',return_value=100.11):
            with self.assertRaises(StopProbe): watch.send(30,0)
        with patch('time.monotonic',return_value=100.12):
            with self.assertRaises(StopProbe): watch.send(30,0)
        self.assertTrue(all(call.args[1]==motion_payload(0,0) for call in io.send.call_args_list))

    def test_independent_watchdog_sends_zero_when_control_thread_stalls(self):
        io=Mock(); watch=CommandWatchdog(io); watch.start()
        try:
            time.sleep(.16)
            self.assertIsNotNone(watch.reason)
            self.assertTrue(io.send.called)
            with self.assertRaises(StopProbe):watch.send(30,0)
            self.assertTrue(all(c.args[1]==motion_payload(0,0) for c in io.send.call_args_list))
        finally:watch.close()

    def test_collision_failure_sends_no_nonzero_and_never_success_receipt(self):
        io=Mock(cancelled=False); io.feedback.wheels.return_value=(0,0)
        sensors=Mock(); sensors.pose.return_value=pose(); sensors.check.side_effect=StopProbe('blocked')
        watch=Mock()
        with patch('time.monotonic',return_value=100.), patch('time.sleep'), \
             patch('real_world_test_example.action_executor_node.can.stop_and_check',return_value={'stationary_feedback_verified':True}):
            result=execute_action(request(),io,sensors,watch)
        self.assertEqual(result['status'],'failed'); self.assertTrue(result['stopped'])
        watch.send.assert_not_called(); watch.trip.assert_called_once()

    def test_success_receipt_requires_environmental_stop(self):
        class Clock:
            now=100.
            def mono(self): self.now+=.005; return self.now
        clock=Clock(); io=Mock(cancelled=False); io.feedback.wheels.return_value=(0,0)
        sensors=Mock()
        def current():
            return pose(x=0 if clock.now<100.02 else .249, mono=clock.now)
        sensors.pose.side_effect=current
        with patch('time.monotonic',clock.mono), patch('time.sleep'), \
             patch('real_world_test_example.action_executor_node.can.stop_and_check',return_value={'stationary_feedback_verified':True}):
            result=execute_action(request(),io,sensors,Mock())
        self.assertEqual(result['status'],'completed',result)
        self.assertTrue(result['environmental_stop_verified'])
        self.assertEqual(result['pose_source'],'lidar')

    def test_shared_budget_never_reset_or_increased(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'budget.json'
            state=dict(limit_cny=1.,calls={'a':dict(charged_cny=.25)},spent_or_reserved_cny=.25)
            path.write_text(json.dumps(state)); before=path.read_bytes()
            args=SimpleNamespace(budget_ledger=path,budget_cny=1.,output=Path(tmp)/'new')
            self.assertEqual(budget_ledger(args),path)
            self.assertEqual(path.read_bytes(),before)
            args.budget_cny=.1
            with self.assertRaises(ValueError): budget_ledger(args)

    def test_preview_cannot_open_can(self):
        with patch('real_world_test_example.action_executor_node.ActionCanIO') as io:
            self.assertEqual(main([]),0)
        io.assert_not_called()
