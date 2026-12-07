"""Bounded turn protocol and lifecycle faults, with simulated CAN and clock only."""
import contextlib
import io
import json
import math
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from real_world_test_example import tracer_move_10cm as forward
from real_world_test_example import tracer_turn_10deg as turn
from tests.unit.test_tracer_move_10cm import Clock, interface


def feedback(now=10., wheels=(0, 0), angular=0):
    result = turn.TurnFeedback()
    result.update(0x211, struct.pack('>BBHHBB', 0, 1, 250, 0, 0, 0), now)
    result.update(0x221, struct.pack('>hhhh', 0, angular, 0, 0), now)
    result.update(0x311, struct.pack('>ii', *wheels), now)
    return result


class TestTurnProtocol(unittest.TestCase):
    def test_golden_packet_and_invalid_commands(self):
        self.assertEqual(turn.motion_payload(100).hex(), '0000006400000000')
        self.assertEqual(turn.motion_payload(0), bytes(8))
        for value in (-1, 101, True, .1, float('nan'), float('inf'), '100'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                turn.motion_payload(value)

    def test_socket_whitelist_disallows_linear_negative_yaw_and_reserved_bytes(self):
        can = turn.TurnCanIO.__new__(turn.TurnCanIO)
        can.sock, can.events = Mock(), []
        can.sock.send.return_value = 16
        can.send(0x111, turn.motion_payload(100))
        self.assertEqual(forward.WIRE.unpack(can.sock.send.call_args.args[0]),
                         (0x111, 8, bytes.fromhex('0000006400000000')))
        can.sock.send.reset_mock()
        for payload in (struct.pack('>hhhh', 1, 100, 0, 0),
                        struct.pack('>hhhh', 0, -100, 0, 0),
                        struct.pack('>hhhh', 0, 101, 0, 0),
                        struct.pack('>hhhh', 0, 100, 1, 0), bytes(7)):
            with self.subTest(payload=payload), self.assertRaises((ValueError, turn.StopProbe)):
                can.send(0x111, payload)
        for ident in (0x211, 0x441, 0x80000111):
            with self.subTest(ident=ident), self.assertRaises(turn.StopProbe):
                can.send(ident, bytes(8))
        can.sock.send.assert_not_called()
        # The previously verified forward boundary still forbids every turn.
        with self.assertRaises(turn.StopProbe):
            forward.CanIO.validate_outgoing(0x111, turn.motion_payload(100))

    def test_transport_constructs_correct_feedback_and_error_filter(self):
        with patch.object(forward.socket, 'socket') as sock:
            can = turn.TurnCanIO()
            self.assertIsInstance(can.feedback, turn.TurnFeedback)
            sock.return_value.setsockopt.assert_any_call(
                forward.socket.SOL_CAN_RAW, 2, struct.pack('=I', 0x1FFFFFFF))
            sock.return_value.bind.assert_called_once_with(('can0',))

    def test_motorola_feedback_and_trapezoidal_integration(self):
        data = feedback(angular=100)
        for i in range(1, 11):
            data.update(0x221, bytes.fromhex('0000006400000000'), 10 + .1 * i)
        self.assertAlmostEqual(data.angle_rad, .1)
        data.update(0x221, bytes(8), 11.1)
        self.assertAlmostEqual(data.angle_rad, .105)
        self.assertEqual(data.latest[0x221][0], (0, 0, 0, 0))

    def test_bad_feedback_and_gap_fail_closed(self):
        for values in ((21, 0, 0, 0), (-21, 0, 0, 0), (0, 181, 0, 0),
                       (0, -181, 0, 0), (0, 25600, 0, 0), (0, 100, 0, 1)):
            with self.subTest(values=values), self.assertRaises(turn.StopProbe):
                feedback().update(0x221, struct.pack('>hhhh', *values), 10.02)
        for stamp in (9.9, 10.251):
            with self.subTest(stamp=stamp), self.assertRaises(turn.StopProbe):
                feedback().update(0x221, bytes(8), stamp)
        for ident in (0x111, 0x421, 0x20000001):
            with self.subTest(ident=ident), self.assertRaises(turn.StopProbe):
                feedback().update(ident, bytes(8), 10.02)


class TestTurnGuard(unittest.TestCase):
    def test_observed_channel_order_requires_explicit_selection(self):
        # Recorded first probe: channel deltas +4/-3 mm, positive angular yaw.
        for order in turn.WHEEL_ORDERS:
            data = feedback(wheels=(299, 284))
            guard = turn.TurnGuard(data, 10, order)
            data.latest[0x311] = (303, 281), 10.02
            data.angle_rad = math.radians(1.3929)
            measured = guard.measure(data)
            self.assertEqual(measured['raw_channel_delta_mm'], [4, -3])
            if order == 'left-right':
                with self.assertRaises(turn.StopProbe):
                    guard.command(data, 10.02)
            else:
                guard.command(data, 10.02)
                self.assertEqual(measured['wheel_delta_mm'], [-3, 4])
                self.assertAlmostEqual(measured['wheel_angle_deg'], 1.49096824)

    def test_invalid_order_never_activates(self):
        can = FakeCan(Clock())
        with self.assertRaises(ValueError):
            turn.run_probe(can, 'auto')
        self.assertEqual(can.events, [])

    def test_slowdown_and_either_estimate_stops(self):
        data = feedback()
        guard = turn.TurnGuard(data, 10)
        for deg, wheels, expected, stamp in ((0, (0, 0), 100, 10),
                (7, (-17, 17), 50, 10.02), (9.8, (-24, 24), 0, 10.04)):
            data.angle_rad = math.radians(deg)
            data.latest[0x311] = wheels, stamp
            self.assertEqual(guard.command(data, stamp)[0], expected)

    def test_direction_disagreement_translation_and_distance(self):
        for deg, wheels in ((-2, (5, -5)), (0, (-15, 15)),
                            (5, (0, 20)), (14, (-33, 33)), (10, (-36, 20))):
            data = feedback()
            guard = turn.TurnGuard(data, 10)
            data.angle_rad = math.radians(deg)
            data.latest[0x311] = wheels, 10.02
            with self.subTest(deg=deg, wheels=wheels), self.assertRaises(turn.StopProbe):
                guard.command(data, 10.02)

    def test_loop_delay_and_deadline(self):
        for now in (9.99, 10.101, 14):
            data = feedback()
            with self.subTest(now=now), self.assertRaises(turn.StopProbe):
                turn.TurnGuard(data, 10).command(data, now)

    def test_command_integral_is_independent_of_reported_progress(self):
        data = feedback()
        guard = turn.TurnGuard(data, 10)
        guard.command_rad = turn.MAX_COMMAND_RAD - .001
        guard.previous_command = 100
        with self.assertRaisesRegex(turn.StopProbe, 'command integral'):
            guard.command(data, 10.02)

    def test_accumulated_travel_rejects_oscillation_with_small_net_angle(self):
        data = feedback()
        guard = turn.TurnGuard(data, 10)
        # Alternating small wheel displacements cannot bypass the travel budget.
        for i in range(1, 10):
            wheel = 5 if i % 2 else 0
            data.latest[0x311] = (-wheel, wheel), 10 + i * .02
            data.angle_rad = 2 * wheel / turn.TRACK_MM
            if i == 9:
                with self.assertRaisesRegex(turn.StopProbe, 'Accumulated wheel travel'):
                    guard.command(data, 10 + i * .02)
            else:
                guard.command(data, 10 + i * .02)

    def test_wrapped_wheels_are_not_a_large_turn(self):
        data = feedback(wheels=(-2147483647, 2147483646))
        guard = turn.TurnGuard(data, 10)
        data.latest[0x311] = (2147483625, -2147483626), 10.02
        data.angle_rad = math.radians(10)
        _, measured = guard.command(data, 10.02)
        self.assertEqual(measured['wheel_delta_mm'], [-24, 24])


class FakeCan:
    def __init__(self, clock, fault=None, raw_order='left-right'):
        self.clock, self.fault = clock, fault
        self.raw_order = raw_order
        self.feedback = turn.TurnFeedback()
        self.cancelled, self.events = False, []
        self.command = self.mode = 0
        self.yaw = self.previous = 0.
        self.ever_moved = False

    def send(self, ident, payload):
        turn.TurnCanIO.validate_outgoing(ident, payload)
        self.events.append((self.clock.now, ident, payload))
        if ident == 0x111:
            self.command = struct.unpack('>hhhh', payload)[1]
            self.ever_moved |= bool(self.command)
        elif self.fault != 'no-mode':
            self.mode = payload[0]

    def receive(self, wait=forward.PERIOD):
        self.clock.sleep(wait)
        if self.fault == 'delayed' and self.command:
            self.clock.sleep(.11)
        now = self.clock.now
        angular = self.command
        if self.fault == 'reverse':
            angular *= -1
        if self.fault == 'stall':
            angular = 0
        self.yaw += angular * (now - self.previous) / 1000
        self.previous = now
        if self.fault == 'no-feedback' or (self.fault == 'loss' and self.ever_moved):
            return
        if self.fault == 'cancel' and self.ever_moved:
            self.cancelled = True
        wheel = round(self.yaw * turn.TRACK_MM / 2)
        reported = 25600 if self.fault == 'wrong-byte-order' and self.command else angular
        if self.fault == 'bad-stop' and self.ever_moved and not self.command:
            reported = 30
        state = 1 if self.fault == 'chassis-fault' and self.command else 0
        self.feedback.update(0x211, struct.pack('>BBHHBB', state, self.mode, 250, 0, 0, 0), now)
        self.feedback.update(0x221, struct.pack('>hhhh', 0, reported, 0, 0), now)
        channels = (-wheel, wheel) if self.raw_order == 'left-right' else (wheel, -wheel)
        self.feedback.update(0x311, struct.pack('>ii', *channels), now)


class TestTurnLifecycle(unittest.TestCase):
    def run_fake(self, fault=None, raw_order='left-right', wheel_order='left-right'):
        clock = Clock()
        can = FakeCan(clock, fault, raw_order)
        with patch.object(turn, 'time', clock), patch.object(forward, 'time', clock):
            result = turn.run_probe(can, wheel_order)
        return result, can

    def test_right_left_hardware_passes_only_with_matching_order(self):
        wrong, _ = self.run_fake(raw_order='right-left')
        self.assertFalse(wrong['completed'])
        self.assertLess(wrong['final_measurement']['wheel_angle_deg'], 0)
        correct, _ = self.run_fake(raw_order='right-left', wheel_order='right-left')
        self.assertTrue(correct['completed'], correct)
        self.assertEqual(correct['wheel_order'], 'right-left')
        self.assertGreater(correct['final_measurement']['raw_channel_delta_mm'][0], 0)
        self.assertLess(correct['final_measurement']['wheel_delta_mm'][0], 0)
        self.assertAlmostEqual(correct['final_measurement']['wheel_angle_deg'], 10, delta=.5)

    def test_right_left_mapping_preserves_fault_stops(self):
        for fault in ('reverse', 'loss', 'cancel', 'delayed', 'stall', 'bad-stop'):
            with self.subTest(fault=fault):
                result, can = self.run_fake(fault, 'right-left', 'right-left')
                self.assertFalse(result['completed'])
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))

    def test_nominal_left_turn_bounded_zero_and_independent_estimates(self):
        result, can = self.run_fake()
        self.assertTrue(result['completed'], result)
        final = result['final_measurement']
        self.assertAlmostEqual(final['angular_feedback_deg'], 10, delta=.5)
        self.assertAlmostEqual(final['wheel_angle_deg'], 10, delta=.5)
        self.assertEqual(final['center_distance_mm'], 0)
        self.assertTrue(result['stop']['stationary_feedback_verified'])
        self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
        active = [(t, struct.unpack('>hhhh', p)) for t, ident, p in can.events if ident == 0x111]
        self.assertTrue(all(v == side == steer == 0 and 0 <= w <= 100 for _, (v, w, side, steer) in active))
        moving = [t for t, values in active if values[1]]
        self.assertLess(moving[-1] - moving[0], 4)
        self.assertLess(can.clock.now, 11.1)

    def test_passive_failure_never_sends(self):
        result, can = self.run_fake('no-feedback')
        self.assertFalse(result['completed'])
        self.assertFalse(result['nonzero_command_sent'])
        self.assertEqual(can.events, [])

    def test_mode_failure_never_sends_nonzero(self):
        result, can = self.run_fake('no-mode')
        self.assertFalse(result['completed'])
        self.assertFalse(result['nonzero_command_sent'])
        self.assertTrue(all(ident != 0x111 or p == bytes(8) for _, ident, p in can.events))

    def test_faults_latch_stop_without_retry(self):
        for fault in ('loss', 'cancel', 'delayed', 'reverse', 'stall', 'wrong-byte-order', 'chassis-fault'):
            with self.subTest(fault=fault):
                result, can = self.run_fake(fault)
                self.assertFalse(result['completed'], result)
                self.assertTrue(result['nonzero_command_sent'])
                self.assertEqual(can.events[-1][1:], (0x111, bytes(8)))
                moving = [i for i, (_, ident, p) in enumerate(can.events) if ident == 0x111 and p != bytes(8)]
                self.assertTrue(all(ident == 0x111 and p == bytes(8)
                                    for _, ident, p in can.events[moving[-1] + 1:]))

    def test_nonstationary_finish_is_not_success(self):
        result, _ = self.run_fake('bad-stop')
        self.assertFalse(result['completed'])
        self.assertFalse(result['stop']['stationary_feedback_verified'])

    def test_default_is_offline(self):
        with patch.object(turn, 'TurnCanIO') as can, patch.object(turn, 'interface_info') as info, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            self.assertEqual(turn.main([]), 0)
        can.assert_not_called()
        info.assert_not_called()
        self.assertTrue(json.loads(output.getvalue())['no_can_socket_opened'])
        self.assertEqual(json.loads(output.getvalue())['wheel_order'], 'left-right')

    def test_invalid_interface_and_conflicting_process_never_open_can(self):
        for valid in (False, True):
            with tempfile.TemporaryDirectory() as tmp, patch.object(turn, 'TurnCanIO') as can, \
                    patch.object(turn, 'interface_info', return_value=interface(up=valid)), \
                    patch.object(turn, 'require_idle_commands', side_effect=turn.StopProbe('busy')), \
                    contextlib.redirect_stdout(io.StringIO()):
                output = Path(tmp) / 'report'
                self.assertEqual(turn.main(['--execute', '--output', str(output)]), 1)
                can.assert_not_called()
                self.assertFalse(json.loads((output / 'summary.json').read_text())['completed'])


if __name__ == '__main__':
    unittest.main()
