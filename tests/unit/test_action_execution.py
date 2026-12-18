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


class PoseBacklogTests(unittest.TestCase):
    def test_only_bounded_navigation_age_can_wait_and_rolling_delay_is_bounded(self):
        from real_world_test_example.action_execution import PoseTimingError, PoseBacklogWait
        p=dict(pose(),scan_profile='front150',registration_profile='front150_navigation')
        wait=PoseBacklogWait()
        for age in (.3,.6):wait.hold(PoseTimingError(p,age,.2),100+age)
        with self.assertRaisesRegex(StopProbe,'one second'):
            wait.hold(PoseTimingError(p,.3,.2),101.31)
        wait.clear();wait.hold(PoseTimingError(p,.3,.2),102.)
        for row,age in [(p,-.01),(p,.751),(pose(),.3),(dict(p,source='rgbd'),.6)]:
            with self.subTest(row=row,age=age),self.assertRaises(PoseTimingError):
                PoseBacklogWait().hold(PoseTimingError(row,age,.2),100.)


def request(action=1):
    return dict(task_token=42, request_id=1, action=action, issued_ns=100_000_000_000,
        forward_m=.25 if action == 1 else 0., yaw_rad=0. if action == 1 else math.pi/10*(1 if action==2 else -1),
        max_linear_m_s=.03, max_angular_rad_s=.1, max_duration_s=15.)


class ActionExecutionTests(unittest.TestCase):
    def test_navigation_tolerates_motion_error_but_keeps_bounded_laser_motion(self):
        forward = ActionGuard(request(), pose(), (0,0), 100., motion_profile='navigation')
        forward.final(pose(x=.29, y=.07, angle=7), 100.02)
        with self.assertRaises(StopProbe):
            ActionGuard(request(), pose(), (0,0), 100.).final(pose(x=.29), 100.02)
        for bad in (pose(x=.321), pose(y=.081), pose(angle=10.1), pose(x=-.021),
                    pose(mono=99.79), dict(pose(), source='can'), dict(pose(), source='rgbd')):
            with self.subTest(bad=bad), self.assertRaises(StopProbe): forward.measure(bad, 100.)
        for action, angle in ((2,21.), (3,-21.)):
            turn = ActionGuard(request(action), pose(), (0,0), 100., motion_profile='navigation')
            turn.final(pose(angle, x=.10), 100.02)
            for bad in (pose(x=.121), pose(angle=25 if action == 2 else -25)):
                with self.assertRaises(StopProbe): turn.measure(bad, 100.02)
        with self.assertRaisesRegex(StopProbe, 'requires laser'):
            ActionGuard(request(), dict(pose(), source='rgbd', exposure_monotonic_s=100.),
                        (0,0), 100., motion_profile='navigation')

    def test_navigation_progress_wait_does_not_increase_command_or_time_limits(self):
        guard = ActionGuard(request(), pose(), (0,0), 100., motion_profile='navigation')
        for i in range(1,100):
            now=100+i*.02
            (v,w),_=guard.command(pose(mono=now), (0,0), now)
            self.assertLessEqual(v,30); self.assertLessEqual(abs(w),60)
        with self.assertRaisesRegex(StopProbe, 'Control loop'):
            guard.command(pose(mono=102.2), (0,0), 102.2)
        # Continuous fresh tracking without progress still times out at 3 s.
        guard = ActionGuard(request(), pose(), (0,0), 100., motion_profile='navigation')
        for i in range(1,150):
            now=100+i*.02; guard.command(pose(mono=now), (0,0), now)
        with self.assertRaisesRegex(StopProbe, 'No environmental progress'):
            guard.command(pose(mono=103.02), (0,0), 103.02)

    def test_navigation_feedback_keeps_stationary_and_fault_checks(self):
        feedback=Feedback(); feedback.motion_profile='navigation'; feedback.turning=True
        feedback.update(0x221,struct.pack('>hhhh',-16,210,0,0),100.)
        for value in [(21,0,0,0),(-21,0,0,0),(0,221,0,0),(0,0,1,0)]:
            with self.assertRaises(StopProbe):feedback.update(0x221,struct.pack('>hhhh',*value),100.)
        feedback.update(0x211,struct.pack('>BBHHBB',0,1,250,0,0,0),100.)
        feedback.update(0x311,struct.pack('>ii',0,0),100.)
        feedback.update(0x221,struct.pack('>hhhh',8,0,0,0),100.)
        with self.assertRaisesRegex(StopProbe,'not stationary'):feedback.check(100.,stationary=True)
        with self.assertRaisesRegex(StopProbe,'Missing/stale'):feedback.check(101.)
        with self.assertRaises(StopProbe):feedback.update(0x211,struct.pack('>BBHHBB',0,1,250,1,0,0),100.)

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

    def test_early_zero_discards_late_command_and_requires_resume_at_zero(self):
        io = Mock()
        with patch('time.monotonic', return_value=10.) as clock:
            w = CommandWatchdog(io, early_brake=True)
            clock.return_value = 10.078
            w._check_gap()
            self.assertTrue(w.inhibited)
            clock.return_value = 10.103
            self.assertFalse(w.send(0, 50, resume=True))
            self.assertTrue(w.inhibited)
            self.assertEqual(w.brake_count, 1)
            self.assertTrue(all(c.args[1] == bytes(8) for c in io.send.call_args_list))
            self.assertTrue(w.send(0, 0, resume=True))
            self.assertFalse(w.inhibited)
            self.assertTrue(w.send(0, 50))
            self.assertEqual(io.send.call_args.args[1], motion_payload(0, 50))

    def test_early_brake_does_not_allow_unverified_resume_or_long_gaps(self):
        for gap, early, message in ((.103, False, 'expired'), (.201, True, 'expired'),
                                    (.103, True, 'before replanning')):
            with self.subTest(gap=gap, early=early), patch('time.monotonic', return_value=1.) as clock:
                io = Mock()
                w = CommandWatchdog(io, early_brake=True)
                if early:
                    clock.return_value = 1.075
                    w._check_gap()
                clock.return_value = 1.+gap
                with self.assertRaisesRegex(StopProbe, message):
                    if not w.send(20, 0):
                        w.send(20, 0)
                with self.assertRaises(StopProbe):
                    w.send(0, 0, resume=True)
                self.assertTrue(all(c.args[1] == bytes(8) for c in io.send.call_args_list))

    def test_failed_early_brake_latches(self):
        io = Mock()
        io.send.side_effect = [OSError('send failed'), None]
        with patch('time.monotonic', return_value=10.) as clock:
            w = CommandWatchdog(io, early_brake=True)
            clock.return_value = 10.08
            with self.assertRaisesRegex(StopProbe, 'transmission failed'):
                w.send(20, 0)
            self.assertFalse(w.braked)
            self.assertEqual(w.brake_count, 0)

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
