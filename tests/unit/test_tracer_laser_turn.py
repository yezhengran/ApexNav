"""Observation-controlled turn and stop paths, using simulated clock/CAN only."""
import contextlib
import io
import json
import math
import struct
import unittest
from unittest.mock import patch

from real_world_test_example import tracer_laser_turn as probe
from real_world_test_example import tracer_move_10cm as forward
from tests.unit.test_tracer_turn_10deg import FakeCan, feedback
from tests.unit.test_tracer_move_10cm import Clock


def pose(now=10., angle=0., xy=(0., 0.), sequence=5):
    return dict(matched=True, sequence=sequence, receive_monotonic_s=now,
                xy_m=list(xy), yaw_rad=math.radians(angle), coordinate_frame='laser_unaligned')


class FakeSensors:
    def __init__(self, clock, can, fault=None):
        self.clock, self.can, self.fault = clock, can, fault
        self.started = None
        self.closed = False
        self.camera_started = False

    def start_camera(self): self.camera_started = True

    def camera_health(self):
        if self.fault == 'camera-start' or (self.fault == 'camera-loss' and self.can.ever_moved):
            raise RuntimeError('Camera unavailable')

    def start_laser(self): self.started = self.clock.now

    def laser_pose(self):
        if self.fault == 'laser-start' or self.clock.now-self.started < .2:
            raise LookupError('Waiting for first scan')
        if self.fault == 'laser-loss' and self.can.ever_moved:
            raise RuntimeError('Laser pose expired')
        sequence = int((self.clock.now-self.started-.2)/.1)
        angle = self.can.yaw*1.25
        if self.fault == 'stationary-drift': angle += .1
        if self.fault == 'laser-stall': angle = 0.
        p = pose(self.started+.2+sequence*.1, math.degrees(angle), sequence=sequence)
        # Sensor lever-arm displacement is retained, not forced to zero.
        p['xy_m'] = [.16*(math.cos(angle)-1)-.035*math.sin(angle),
                     .16*math.sin(angle)+.035*(math.cos(angle)-1)]
        return p

    def close(self):
        self.closed = True
        return dict(completed=self.fault != 'bad-close')


class LaserTurnTests(unittest.TestCase):
    def run_fake(self, can_fault=None, sensor_fault=None, target_deg=10):
        clock = Clock(); can = FakeCan(clock, can_fault, 'right-left')
        sensors = FakeSensors(clock, can, sensor_fault)
        with patch.object(probe, 'time', clock), patch.object(forward, 'time', clock):
            result = probe.run_probe(can, sensors, target_deg=target_deg)
        self.assertTrue(sensors.closed)
        return result, can

    def test_default_does_not_open_devices(self):
        with patch.object(probe, 'run_probe') as run, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(probe.main([]), 0)
        run.assert_not_called()
        self.assertFalse(json.loads(out.getvalue())['opens_device'])

    def test_observation_stops_when_can_underreports(self):
        report, can = self.run_fake()
        self.assertTrue(report['completed'], report)
        final = report['final_measurement']
        self.assertGreaterEqual(final['laser_angle_deg'], 9.5)
        self.assertLess(final['laser_angle_deg'], 11.)
        self.assertLess(final['angular_feedback_deg'], 9.)
        self.assertGreater(final['laser_displacement_m'], .02)
        self.assertEqual(report['heading_source'], 'laser_observation')
        self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
        commands = [struct.unpack('>hhhh', p) for _, ident, p in can.events if ident == 0x111]
        self.assertTrue(all(v == lateral == steering == 0 and 0 <= w <= 100 for v, w, lateral, steering in commands))
        self.assertLess(report['motion_phase_s'], 3)

    def test_smaller_probe_keeps_original_motion_budgets_and_uses_observed_angle(self):
        report, can = self.run_fake(target_deg=5)
        self.assertTrue(report['completed'], report)
        self.assertGreaterEqual(report['final_measurement']['laser_angle_deg'], 4.5)
        self.assertLess(report['final_measurement']['laser_angle_deg'], 6.)
        self.assertLess(report['command_integral_deg'], 12)
        self.assertLess(report['motion_phase_s'], 3)
        self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
        for target in (0, -5, 20):
            with self.assertRaises(ValueError):
                probe.ObservationTurnGuard(feedback(), pose(), 10., target_deg=target)

    def test_passive_failure_and_missing_camera_never_activate(self):
        for can_fault, sensor_fault in [('no-feedback', None), (None, 'camera-start')]:
            report, can = self.run_fake(can_fault, sensor_fault)
            self.assertFalse(report['completed'])
            self.assertEqual(can.events, [])

    def test_laser_start_or_unstable_origin_never_send_nonzero(self):
        for fault in ('laser-start', 'stationary-drift'):
            report, can = self.run_fake(sensor_fault=fault)
            self.assertFalse(report['completed'])
            self.assertFalse(report['nonzero_command_sent'])
            self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_sensor_loss_or_stall_stops_without_can_fallback(self):
        for fault in ('camera-loss', 'laser-loss', 'laser-stall'):
            with self.subTest(fault=fault):
                report, can = self.run_fake(sensor_fault=fault)
                self.assertFalse(report['completed'], report)
                self.assertTrue(report['nonzero_command_sent'])
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_can_faults_cancel_and_failed_stop_still_fail(self):
        for fault in ('no-mode', 'loss', 'reverse', 'chassis-fault', 'cancel', 'delayed', 'bad-stop'):
            with self.subTest(fault=fault):
                report, can = self.run_fake(can_fault=fault)
                self.assertFalse(report['completed'], report)
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_incomplete_sensor_shutdown_cannot_report_success(self):
        report, _ = self.run_fake(sensor_fault='bad-close')
        self.assertFalse(report['completed'])
        self.assertTrue(report['stop']['stationary_feedback_verified'])

    def test_stale_reverse_overshoot_or_translation_pose_rejected(self):
        for observed in (pose(9.7), pose(10.1), pose(angle=-2), pose(angle=14),
                         pose(xy=(.081, 0.)), pose(sequence=4), pose(angle=float('nan'))):
            data = feedback(); guard = probe.ObservationTurnGuard(data, pose(), 10.)
            with self.subTest(observed=observed), self.assertRaises(probe.StopProbe):
                guard.command(data, observed, 10.)

    def test_can_heading_alone_cannot_finish(self):
        data = feedback(); guard = probe.ObservationTurnGuard(data, pose(), 10.)
        data.angle_rad = math.radians(10)
        data.latest[0x311] = ((24, -24), 10.)
        angular, measured = guard.command(data, pose(), 10.)
        self.assertGreater(angular, 0)
        self.assertEqual(measured['laser_angle_deg'], 0)

    def test_independent_time_loop_command_and_travel_budgets(self):
        for what in ('time', 'delay', 'command', 'travel'):
            data = feedback(); guard = probe.ObservationTurnGuard(data, pose(), 10.)
            now = 10.
            if what == 'time': guard.started = 7.
            if what == 'delay': now = 10.101
            if what == 'command': guard.command_integral = math.radians(12)
            if what == 'travel': guard.travel = [51., 51.]
            with self.subTest(what=what), self.assertRaises(probe.StopProbe):
                guard.command(data, pose(now), now)


if __name__ == '__main__': unittest.main()
