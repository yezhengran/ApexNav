import copy
import json
import math
from pathlib import Path
import tempfile
import struct
import unittest
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example.environment_pose import BasePose, EnvironmentReceiver, relative_motion
from real_world_test_example.action_execution import PoseTimingError
from real_world_test_example.laser_registration import transform, LocalizationRejected
from real_world_test_example.laser_tracking import LaserTracker, LiveLaserStream
from real_world_test_example.tracer_environment_scan import EnvironmentScanGuard, EnvironmentDistanceGuard, StopProbe, main
from real_world_test_example import sensor_node
from tests.unit.test_record_static_sensors import fixture


def pose(angle=0., x=0., y=0., sequence=1, mono=100., wall=1000.):
    return dict(source='lidar', state='tracking', coordinate_frame='world', xy_m=[x, y],
        yaw_rad=math.radians(angle), sequence=sequence, receive_monotonic_s=mono,
        receive_wall_s=wall, matched=True, loop_closure=None)


class EnvironmentPoseTests(unittest.TestCase):
    def test_lever_arm_arc_does_not_become_base_translation(self):
        mount = dict(translation_m=[.15875, .035, .25], yaw_rad=-.024)
        converter = BasePose(mount)
        for angle in (5, 90, 180, 359, 360, 361):
            base = transform(yaw=math.radians(angle))
            laser = np.linalg.inv(converter.extrinsic)@base@converter.extrinsic
            raw = dict(pose(angle), xy_m=laser[:2, 2].tolist(), coordinate_frame='laser_unaligned')
            observed = converter.convert(raw)
            np.testing.assert_allclose(observed['xy_m'], [0, 0], atol=1e-12)
            self.assertAlmostEqual(observed['yaw_rad'], math.radians(angle))

    def test_real_translation_survives_mount_conversion(self):
        converter = BasePose(dict(translation_m=[.15, .03, .25], yaw_rad=.4))
        target = transform(.1, -.04, .3)
        laser = np.linalg.inv(converter.extrinsic)@target@converter.extrinsic
        raw = dict(pose(math.degrees(.3)), xy_m=laser[:2, 2].tolist(), coordinate_frame='laser_unaligned')
        np.testing.assert_allclose(converter.convert(raw)['xy_m'], [.1, -.04], atol=1e-12)

    def test_forward_and_lateral_are_start_body_coordinates(self):
        a, b = pose(90, 1, 2), pose(90, 1, 2.1)
        result = relative_motion(a, b)
        self.assertAlmostEqual(result['forward_m'], .1)
        self.assertAlmostEqual(result['lateral_m'], 0)
        b['source'] = 'can'
        with self.assertRaises(ValueError): relative_motion(a, b)

    def test_interpolation_unwrapped_yaw_and_failure_without_can_fallback(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'pose.json'
            history = [pose(179, mono=99.9, wall=999.9), pose(181, mono=100, wall=1000, sequence=2)]
            data = dict(state='tracking', source='lidar', session_id='a', history=history)
            path.write_text(json.dumps(data))
            receiver = EnvironmentReceiver(path)
            with patch('time.monotonic', return_value=100.05), patch('time.time', return_value=1000.05):
                self.assertAlmostEqual(receiver.sample(999.95)[3], math.pi)
                self.assertAlmostEqual(receiver.sample()[5], math.radians(20))
                with self.assertRaises(LookupError): receiver.sample(1000.01)
                data['session_id'] = 'b'; path.write_text(json.dumps(data))
                with self.assertRaisesRegex(ValueError, 'session'): receiver.sample()
            data['session_id'] = 'a'; path.write_text(json.dumps(data))
            with patch('time.monotonic', return_value=100.21), patch('time.time', return_value=1000.21):
                with self.assertRaisesRegex(PoseTimingError, 'expired'): receiver.sample()

    def test_backlog_is_explicit_and_session_or_clock_errors_cannot_recover(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'pose.json'
            history=[dict(pose(sequence=i,mono=100+i*.1,wall=1000+i*.1),
                scan_profile='front150',registration_profile='front150_navigation') for i in range(2)]
            data=dict(state='tracking',source='lidar',session_id='a',history=history,scan={'index':1})
            path.write_text(json.dumps(data));receiver=EnvironmentReceiver(path)
            for now,recoverable in [(100.4,True),(100.86,False),(100.09,False)]:
                with patch('time.monotonic',return_value=now),patch('time.time',return_value=now+900):
                    with self.assertRaises(PoseTimingError) as caught:receiver.sample()
                    self.assertEqual(caught.exception.transient,recoverable)
            with patch('time.monotonic',return_value=100.4),patch('time.time',return_value=1000.):
                with self.assertRaises(PoseTimingError) as caught:receiver.sample()
                self.assertFalse(caught.exception.transient)
            with patch('time.monotonic',return_value=100.12),patch('time.time',return_value=1000.12):
                receiver.sample();self.assertEqual(receiver.snapshot['scan']['index'],receiver.status['sequence'])
                data['session_id']='b';path.write_text(json.dumps(data))
                with self.assertRaisesRegex(ValueError,'session'):receiver.sample()

    def test_default_ros_source_requires_environmental_input(self):
        self.assertEqual(sensor_node.arguments([]).odometry_source, 'environment')
        with self.assertRaises(SystemExit):
            sensor_node.arguments(['--run', '--output', '/tmp/x', '--calibration', '/tmp/m'])

    def test_long_tracking_and_near_full_turn_closure(self):
        rows = fixture()
        tracker = LaserTracker(rows[0], scan_count=600, close_revolution=True)
        with patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()), \
             patch('real_world_test_example.laser_tracking.register_pair') as fit:
            tracker.update(rows[1], 100.01)
            tracker.yaw = math.radians(354)
            tracker.pose = transform(yaw=math.radians(-6))
            fit.side_effect = [(transform(yaw=math.radians(2)), {}), (transform(yaw=math.radians(-3)), {})]
            result = tracker.update(rows[2], 100.11)
            self.assertAlmostEqual(math.degrees(result['yaw_rad']), 357)
            self.assertIsNotNone(result['loop_closure'])
            self.assertIn('initial', fit.call_args.kwargs)
            # Sequence cap is explicit; no endless stream option.
            with self.assertRaises(ValueError): LaserTracker(rows[0], scan_count=601)

    def test_bad_closure_latches_instead_of_silently_correcting(self):
        rows = fixture(); tracker = LaserTracker(rows[0], scan_count=600, close_revolution=True)
        with patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()), \
             patch('real_world_test_example.laser_tracking.register_pair') as fit:
            tracker.update(rows[1], 100.01)
            tracker.yaw = math.radians(354); tracker.pose = transform(yaw=math.radians(-6))
            fit.side_effect = [(transform(yaw=math.radians(2)), {}), (transform(yaw=math.radians(2)), {})]
            with self.assertRaisesRegex(LocalizationRejected, 'closure disagrees'): tracker.update(rows[2], 100.11)
            with self.assertRaises(LocalizationRejected): tracker.sample(100.11)

    def test_stationary_keyframe_does_not_accumulate_pairwise_bias(self):
        rows = fixture(); tracker = LaserTracker(rows[0], keyframes=True)
        with patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()), \
             patch('real_world_test_example.laser_tracking.register_pair', return_value=(transform(.001, 0, .0001), {})):
            for row in rows[1:-1]: result = tracker.update(row, row['receive_monotonic_s'])
        self.assertAlmostEqual(result['xy_m'][0], .001)
        self.assertAlmostEqual(result['yaw_rad'], .0001)
        self.assertEqual(result['keyframe_index'], 0)

    def test_keyframe_switch_preserves_world_origin_and_unwrapped_yaw(self):
        rows = fixture(); tracker = LaserTracker(rows[0], keyframes=True)
        with patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()), \
             patch('real_world_test_example.laser_tracking.register_pair', return_value=(transform(yaw=math.radians(6)), {})):
            tracker.update(rows[1], 100)
            first = tracker.update(rows[2], 100.1)
            second = tracker.update(rows[3], 100.2)
        self.assertEqual(first['keyframe_index'], 1)
        self.assertAlmostEqual(math.degrees(second['yaw_rad']), 12)


class EnvironmentGuardTests(unittest.TestCase):
    def setUp(self):
        self.feedback = Mock(angle_rad=0.)
        self.feedback.wheels.return_value = (0, 0)
        self.guard = EnvironmentScanGuard(self.feedback, pose(), 100.)

    def test_can_360_does_not_complete_observed_300(self):
        self.feedback.angle_rad = 2*math.pi
        angular, result = self.guard.command(self.feedback, pose(300), 100.02)
        self.assertGreater(angular, 0)
        self.assertAlmostEqual(result['angle_deg'], 300)
        self.assertAlmostEqual(result['can_diagnostic_angle_deg'], 360)

    def test_environment_360_completes_regardless_of_can_bias(self):
        self.feedback.angle_rad = math.radians(310)
        current = dict(pose(359.7), loop_closure={'verified': True})
        self.assertEqual(self.guard.command(self.feedback, current, 100.02)[0], 0)

    def test_no_closure_cannot_complete_revolution(self):
        with self.assertRaisesRegex(StopProbe, 'closure'):
            self.guard.command(self.feedback, pose(360), 100.02)

    def test_loss_reverse_drift_nan_and_can_substitution_stop(self):
        cases = [pose(mono=99), pose(-2), pose(x=.121), pose(x=float('nan')), dict(pose(), source='can')]
        for current in cases:
            with self.subTest(current=current), self.assertRaises(StopProbe):
                self.guard.measure(self.feedback, current, 100.02)

    def test_deadline_stall_loop_delay_and_wheel_budget_stop(self):
        with self.assertRaises(StopProbe): self.guard.command(self.feedback, pose(), 100.11)
        self.guard.previous_tick = 145
        with self.assertRaises(StopProbe): self.guard.command(self.feedback, pose(mono=145), 145.01)
        self.guard = EnvironmentScanGuard(self.feedback, pose(), 100)
        self.guard.previous_tick = 102.01
        with self.assertRaisesRegex(StopProbe, 'progress'):
            self.guard.command(self.feedback, pose(mono=102), 102.02)
        self.guard = EnvironmentScanGuard(self.feedback, pose(), 100)
        self.feedback.wheels.return_value = (1101, -1101)
        with self.assertRaisesRegex(StopProbe, 'wheel travel'):
            self.guard.command(self.feedback, pose(), 100.02)

    def test_offline_cli_never_opens_transport(self):
        with patch('real_world_test_example.tracer_scan.ScanCanIO') as io:
            self.assertEqual(main([]), 0)
        io.assert_not_called()

    def test_forward_completion_and_limits_use_environment_not_wheels(self):
        guard = EnvironmentDistanceGuard(self.feedback, pose(), 100)
        self.feedback.wheels.return_value = (150, 150)
        self.assertGreater(guard.command(self.feedback, pose(x=.05), 100.02)[0], 0)
        self.assertEqual(guard.command(self.feedback, pose(x=.099), 100.04)[0], 0)
        for p in (pose(x=.116), pose(x=.05, y=.031), pose(4), pose(x=-.011)):
            with self.assertRaises(StopProbe): guard.measure(self.feedback, p, 100.05)

    def test_body_arc_is_reported_but_real_axle_drift_still_stops(self):
        origin = dict(pose(), drive_axle_offset_m=[.13, 0.])
        guard = EnvironmentScanGuard(self.feedback, origin, 100)
        angle = math.radians(90)
        current = dict(pose(90, x=.13*(1-math.cos(angle)), y=-.13*math.sin(angle)),
                       drive_axle_offset_m=[.13, 0.])
        measured = guard.measure(self.feedback, current, 100.01)
        self.assertGreater(measured['displacement_m'], .18)
        self.assertAlmostEqual(measured['drive_axle_displacement_m'], 0)
        current['xy_m'][0] += .121
        with self.assertRaisesRegex(StopProbe, 'axle drift'): guard.measure(self.feedback, current, 100.01)


class EnvironmentLifecycleTests(unittest.TestCase):
    def run_fake(self, can_fault=None, sensor_fault=None):
        from real_world_test_example import tracer_environment_scan as runner
        from tests.unit.test_tracer_laser_turn import FakeSensors
        from tests.unit.test_tracer_turn_10deg import FakeCan
        from tests.unit.test_tracer_move_10cm import Clock
        class Can(FakeCan):
            def send(self, ident, payload):
                runner.transport.ScanCanIO.validate_outgoing(ident, payload)
                self.events.append((self.clock.now, ident, payload))
                if ident == 0x111:
                    self.command = struct.unpack('>hhhh', payload)[1]
                    self.ever_moved |= bool(self.command)
                elif self.fault != 'no-mode': self.mode = payload[0]
        class Sensors(FakeSensors):
            def laser_pose(self):
                p = super().laser_pose()
                p['receive_wall_s'] = 1000+self.clock.now
                result = BasePose(dict(translation_m=[.16, .035, .25], yaw_rad=0.)).convert(p)
                result['loop_closure'] = {} if result['yaw_rad'] >= math.radians(355) else None
                return result
        clock = Clock(); can = Can(clock, can_fault, 'right-left')
        can.feedback = runner.transport.ScanFeedback()
        sensors = Sensors(clock, can, sensor_fault)
        with patch.object(runner, 'time', clock), patch.object(runner.forward, 'time', clock):
            result = runner.run_scan(can, sensors)
        self.assertTrue(sensors.closed)
        return result, can

    def test_full_revolution_stops_at_environmental_heading_with_can_bias(self):
        report, can = self.run_fake()
        self.assertTrue(report['completed'], report)
        self.assertTrue(report['environmental_stop_verified'])
        self.assertAlmostEqual(report['final_measurement']['angle_deg'], 360, delta=1)
        self.assertLess(report['final_measurement']['can_diagnostic_angle_deg'], 300)
        self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
        self.assertLess(report['motion_phase_s'], 45)

    def test_loss_cancel_loop_delay_bad_stop_and_bad_capture_fail_closed(self):
        for cf, sf in [('loss', None), ('cancel', None), ('delayed', None), ('bad-stop', None),
                       (None, 'laser-loss'), (None, 'camera-loss'), (None, 'laser-stall'), (None, 'bad-close')]:
            with self.subTest(can=cf, sensor=sf):
                report, can = self.run_fake(cf, sf)
                self.assertFalse(report['completed'], report)
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_missing_passive_feedback_never_sends(self):
        report, can = self.run_fake('no-feedback')
        self.assertFalse(report['completed'])
        self.assertEqual(can.events, [])


if __name__ == '__main__': unittest.main()
