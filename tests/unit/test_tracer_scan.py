"""Scan protocol, deadlines and fault stops, with simulated time/CAN only."""
import contextlib
import io
import json
import math
import struct
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from real_world_test_example import tracer_scan as scan
from real_world_test_example import tracer_turn_10deg as turn
from real_world_test_example import tracer_move_10cm as forward
from tests.unit.test_tracer_move_10cm import Clock
from tests.unit.test_tracer_turn_10deg import FakeCan, feedback


class FakeScanCan(FakeCan):
    def __init__(self, clock, fault=None):
        super().__init__(clock, fault, 'right-left')
        self.feedback=scan.ScanFeedback()

    def send(self, ident, payload):
        scan.ScanCanIO.validate_outgoing(ident,payload)
        self.events.append((self.clock.now,ident,payload))
        if ident==0x111:
            self.command=struct.unpack('>hhhh',payload)[1]
            self.ever_moved |= bool(self.command)
        elif self.fault!='no-mode':self.mode=payload[0]


class TestScan(unittest.TestCase):
    def fake(self, fault=None, health=None):
        clock = Clock()
        can = FakeScanCan(clock, fault)
        with patch.object(scan, 'time', clock), patch.object(forward, 'time', clock):
            report = scan.run_scan(can, health or (lambda: None))
        return report, can

    def test_full_revolution_is_bounded_and_stops(self):
        result, can = self.fake()
        self.assertTrue(result['completed'], result)
        self.assertAlmostEqual(result['final_measurement']['angle_rad'], 2*math.pi, delta=.02)
        self.assertLess(result['command_integral_deg'], 420)
        self.assertLess(max(result['accumulated_wheel_mm']), 950)
        self.assertTrue(result['stop']['stationary_feedback_verified'])
        self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
        for _, ident, payload in can.events:
            scan.ScanCanIO.validate_outgoing(ident, payload)
        moving=[t for t,ident,payload in can.events if ident==0x111 and payload!=bytes(8)]
        self.assertLess(moving[-1]-moving[0], 36.)

    def test_scan_speed_boundary_does_not_change_short_turn(self):
        self.assertEqual(scan.motion_payload(200).hex(),'000000c800000000')
        with self.assertRaises((ValueError,scan.StopProbe)):
            turn.TurnCanIO.validate_outgoing(0x111,scan.motion_payload(200))
        for value in (-1,201,True,.2,float('nan')):
            with self.subTest(value=value),self.assertRaises(ValueError):scan.motion_payload(value)
        for payload in (struct.pack('>hhhh',1,200,0,0),struct.pack('>hhhh',0,200,1,0),bytes(7)):
            with self.assertRaises((ValueError,scan.StopProbe)):
                scan.ScanCanIO.validate_outgoing(0x111,payload)
        scan.ScanFeedback.validate_value(0x221,(0,200,0,0))
        with self.assertRaises(scan.StopProbe):scan.ScanFeedback.validate_value(0x221,(0,281,0,0))

    def scaled_wheels(self, scale, target=60):
        class ScaledFeedback(scan.ScanFeedback):
            def update(self, ident, payload, stamp):
                if ident == 0x311:
                    payload = struct.pack('>ii', *(round(v*scale) for v in struct.unpack('>ii', payload)))
                super().update(ident, payload, stamp)
        clock = Clock(); can = FakeScanCan(clock); can.feedback = ScaledFeedback()
        with patch.object(scan, 'time', clock), patch.object(forward, 'time', clock):
            result = scan.run_scan(can, lambda: None, target)
        return result, can

    def test_heading_controls_stop_with_bounded_wheel_scale_difference(self):
        for target in (60, 360):
            for scale in (.89, 1.08):
                with self.subTest(target=target, scale=scale):
                    result, can = self.scaled_wheels(scale, target)
                    self.assertTrue(result['completed'], result)
                    self.assertAlmostEqual(math.degrees(result['final_measurement']['angle_rad']), target, delta=1.)
                    self.assertTrue(result['stop']['stationary_feedback_verified'])
                    self.assertLess(result['motion_phase_s'], 13 if target == 60 else 46)
                    self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_large_wheel_mismatch_still_stops_and_never_retries(self):
        for scale in (0., .6, 1.4, -1.):
            with self.subTest(scale=scale):
                result, can = self.scaled_wheels(scale)
                self.assertFalse(result['completed'], result)
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
                last = max(i for i, (_, ident, payload) in enumerate(can.events) if ident==0x111 and payload!=bytes(8))
                self.assertTrue(all(payload==bytes(8) for _, _, payload in can.events[last+1:]))

    def test_short_turn_budgets_and_invalid_target_do_not_expand(self):
        guard = scan.ScanGuard(feedback(), 10., 60)
        self.assertEqual(guard.timeout_s, 12.)
        self.assertEqual(guard.travel_limit_mm, 200)
        self.assertAlmostEqual(math.degrees(guard.command_limit_rad), 80.)
        with self.assertRaises(ValueError): scan.ScanGuard(feedback(), 10., 61)
        clock = Clock(); can = FakeScanCan(clock)
        with self.assertRaises(ValueError): scan.run_scan(can, lambda: None, float('nan'))
        self.assertEqual(can.events, [])

    def test_feedback_faults_never_resume(self):
        for fault in ('loss', 'cancel', 'delayed', 'reverse', 'stall', 'wrong-byte-order', 'chassis-fault', 'bad-stop'):
            with self.subTest(fault=fault):
                result, can = self.fake(fault)
                self.assertFalse(result['completed'], result)
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
                last = max(i for i, (_, ident, payload) in enumerate(can.events) if ident==0x111 and payload!=bytes(8))
                self.assertTrue(all(ident==0x111 and payload==bytes(8) for _, ident, payload in can.events[last+1:]))

    def test_missing_feedback_and_bad_health_before_activation_do_not_transmit(self):
        result, can = self.fake('no-feedback')
        self.assertFalse(result['completed'])
        self.assertEqual(can.events, [])
        def failure():
            raise scan.StopProbe('camera stale')
        result, can = self.fake(health=failure)
        self.assertFalse(result['completed'])
        self.assertEqual(can.events, [])

    def test_health_failure_while_moving_sends_zeros(self):
        clock = Clock()
        can = FakeScanCan(clock)
        def health():
            if can.ever_moved:
                raise scan.StopProbe('mapper died')
        with patch.object(scan, 'time', clock), patch.object(forward, 'time', clock):
            result = scan.run_scan(can, health)
        self.assertFalse(result['completed'])
        self.assertTrue(result['stop']['stationary_feedback_verified'])
        self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_scan_limits_are_independent(self):
        for mutation in ('deadline', 'delay', 'command', 'travel', 'translation', 'disagreement', 'overshoot', 'nan'):
            data = feedback()
            guard = scan.ScanGuard(data, 10)
            now = 10.02
            if mutation == 'deadline': guard.started = -80
            if mutation == 'delay': now = 10.11
            if mutation == 'command': guard.command_rad = scan.MAX_COMMAND_RAD+.01
            if mutation == 'travel': guard.travel_mm = [951, 951]
            if mutation == 'translation': data.latest[0x311] = (30, 30), now
            if mutation == 'disagreement': data.angle_rad = .2
            if mutation == 'overshoot': data.angle_rad = math.radians(366)
            if mutation == 'nan': data.angle_rad = float('nan')
            with self.subTest(mutation=mutation), self.assertRaises(scan.StopProbe):
                guard.command(data, now)

    def test_health_rejects_expiry_replay_errors_and_obstacle(self):
        valid = dict(session='abc', state='mapping', motion_publishers=[], trajectory_count=0,
                     wall_time=100., depth_stamp=100., odom_stamp=100., map_stamp=100., nearest_obstacle_m=1.)
        changes = [dict(session='old'), dict(state='error'), dict(motion_publishers=['/cmd_vel']),
                   dict(trajectory_count=1), dict(nearest_obstacle_m=.39)]
        changes += [{k: value} for k in ('wall_time','depth_stamp','odom_stamp','map_stamp')
                    for value in (98., 101., float('nan'), None)]
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'health.json'
            path.write_text(json.dumps(valid))
            scan.check_health(path, 'abc', 100.01)
            for change in changes:
                path.write_text(json.dumps({**valid, **change}))
                with self.subTest(change=change), self.assertRaises(scan.StopProbe):
                    scan.check_health(path, 'abc', 100.01)

    def test_default_opens_no_device(self):
        with patch.object(scan, 'ScanCanIO') as can, patch.object(scan, 'interface_info') as info, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(scan.main([]), 0)
        can.assert_not_called(); info.assert_not_called()
        self.assertFalse(json.loads(output.getvalue())['opens_can'])


if __name__ == '__main__':
    unittest.main()
