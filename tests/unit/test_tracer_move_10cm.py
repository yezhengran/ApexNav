"""Offline protocol/abort tests: no CAN device, root, ROS or physical motion."""
import contextlib
import io
import json
import struct
import time
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from real_world_test_example import tracer_move_10cm as probe
from real_world_test_example import can0_autosetup as config


def interface(up=True, modes=()):
    return {'ifname': 'can0', 'flags': ['UP'] if up else [],
            'linkinfo': {'info_kind': 'can', 'info_data': {
                'state': 'ERROR-ACTIVE' if up else 'STOPPED',
                'ctrlmode': list(modes), 'bittiming': {'bitrate': 500000},
                'restart_ms': 0}}}


def healthy(feedback, now=10, mode=1, wheels=(-7, -10), speed=0):
    feedback.update(0x211, struct.pack('>BBHHBB', 0, mode, 250, 0, 0, 1), now)
    feedback.update(0x221, struct.pack('>hhhh', speed, 0, 0, 0), now)
    feedback.update(0x311, struct.pack('>ii', *wheels), now)


class TestProtocol(unittest.TestCase):
    def test_wire_golden_bytes(self):
        self.assertEqual(probe.motion_payload(30).hex(), '001e000000000000')
        self.assertEqual(probe.motion_payload(0), bytes(8))
        self.assertEqual(probe.WIRE.size, 16)

    def test_reject_unbounded_and_noninteger_commands(self):
        for value in (-1, 31, 1670, True, 0.03, float('nan'), float('inf'), '30'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                probe.motion_payload(value)

    def test_signed_odometry_and_rollover(self):
        feedback = probe.Feedback()
        healthy(feedback)
        self.assertEqual(feedback.wheels(), (-7, -10))
        self.assertEqual(probe.delta32(-2147483640, 2147483640), 16)
        self.assertEqual(probe.delta32(2147483640, -2147483640), -16)
        feedback.check(10, commanded=True, stationary=True)

    def test_missing_stale_and_future_feedback(self):
        for age in (-0.01, 0.251):
            feedback = probe.Feedback()
            healthy(feedback)
            with self.subTest(age=age), self.assertRaises(probe.StopProbe):
                feedback.check(10 + age)
        with self.assertRaises(probe.StopProbe):
            probe.Feedback().check(10)

    def test_reject_fault_voltage_modes_on_receipt(self):
        for state, mode, battery, errors in ((2, 1, 250, 0), (0, 1, 250, 1),
                                           (0, 1, 224, 0), (0, 1, 301, 0),
                                           (0, 2, 250, 0), (0, 3, 250, 0)):
            with self.subTest(state=state, mode=mode, battery=battery, errors=errors):
                with self.assertRaises(probe.StopProbe):
                    probe.Feedback().update(0x211, struct.pack('>BBHHBB',
                        state, mode, battery, errors, 0, 1), 10)

    def test_reject_speed_turn_sideways_and_steering(self):
        for values in ((51, 0, 0, 0), (-6, 0, 0, 0), (0, 101, 0, 0),
                       (0, 0, 1, 0), (0, 0, 0, 1)):
            with self.subTest(values=values), self.assertRaises(probe.StopProbe):
                probe.Feedback().update(0x221, struct.pack('>hhhh', *values), 10)

    def test_stationary_and_commanded_requirements(self):
        feedback = probe.Feedback()
        healthy(feedback, mode=0)
        feedback.check(10, stationary=True)
        with self.assertRaises(probe.StopProbe):
            feedback.check(10, commanded=True)
        healthy(feedback, speed=10)
        with self.assertRaises(probe.StopProbe):
            feedback.check(10, stationary=True)

    def test_odom_jump_regression_and_rollover(self):
        for stamp, wheels in ((10.02, (200, 200)), (9.9, (-7, -10))):
            feedback = probe.Feedback()
            healthy(feedback)
            with self.subTest(stamp=stamp), self.assertRaises(probe.StopProbe):
                feedback.update(0x311, struct.pack('>ii', *wheels), stamp)
        feedback = probe.Feedback()
        healthy(feedback, wheels=(2147483647, 2147483647))
        feedback.update(0x311, struct.pack('>ii', -2147483648, -2147483648), 10.02)

    def test_error_flags_other_controller_and_bad_dlc(self):
        for can_id in (0x80000211, 0x40000211, 0x20000001, 0x111, 0x421):
            with self.subTest(can_id=can_id), self.assertRaises(probe.StopProbe):
                probe.Feedback().update(can_id, bytes(8), 10)
        with self.assertRaises(probe.StopProbe):
            probe.Feedback().update(0x311, bytes(7), 10)

    def test_send_whitelist_at_socket_boundary(self):
        can_io = probe.CanIO.__new__(probe.CanIO)
        can_io.sock = Mock()
        can_io.sock.send.return_value = 16
        can_io.events = []
        can_io.send(0x111, bytes.fromhex('001e000000000000'))
        packet = can_io.sock.send.call_args.args[0]
        self.assertEqual(probe.WIRE.unpack(packet), (0x111, 8, probe.motion_payload(30)))
        can_io.sock.send.reset_mock()
        for can_id, payload in ((0x111, bytes.fromhex('001f000000000000')),
                                (0x111, bytes.fromhex('0000000100000000')),
                                (0x421, bytes(8)), (0x441, bytes(8))):
            with self.subTest(can_id=can_id), self.assertRaises((probe.StopProbe, ValueError)):
                can_io.send(can_id, payload)
        can_io.sock.send.assert_not_called()

    def test_receive_uses_kernel_age_and_rejects_malformed_frames(self):
        for age, dlc, flags, accepted in ((0.01, 8, 0, True), (0.2, 8, 0, False),
                                         (0.01, 9, 0, False),
                                         (0.01, 8, probe.socket.MSG_TRUNC, False)):
            with self.subTest(age=age, dlc=dlc, flags=flags):
                can_io = probe.CanIO.__new__(probe.CanIO)
                can_io.sock, can_io.feedback, can_io.events = Mock(), probe.Feedback(), []
                stamp = time.time() - age
                sec = int(stamp)
                ancillary = [(probe.socket.SOL_SOCKET, 35,
                              struct.pack('@ll', sec, int((stamp - sec) * 1e9)))]
                can_io.sock.recvmsg.side_effect = [
                    (probe.WIRE.pack(0x311, dlc, bytes(8)), ancillary, flags, None),
                    BlockingIOError()]
                with patch.object(probe.select, 'select', return_value=([can_io.sock], [], [])):
                    if accepted:
                        can_io.receive(0)
                        self.assertEqual(can_io.feedback.wheels(), (0, 0))
                    else:
                        with self.assertRaises(probe.StopProbe):
                            can_io.receive(0)
                        self.assertFalse(can_io.feedback.latest)
                        if age > .10:
                            self.assertEqual(can_io.events[-1]['direction'],'rx_expired')


class TestDistance(unittest.TestCase):
    def test_slowdown_and_stop(self):
        guard = probe.DistanceGuard((-7, -10), 0)
        for distance, now, speed in ((0, 0, 30), (69, 1, 30), (70, 2, 15),
                                     (90, 3, 8), (100, 4, 0)):
            self.assertEqual(guard.command((distance - 7, distance - 10), now),
                             (speed, distance))

    def test_reverse_asymmetric_and_overshoot(self):
        for wheels in ((-4, 0), (20, 0), (116, 116)):
            with self.subTest(wheels=wheels), self.assertRaises(probe.StopProbe):
                probe.DistanceGuard((0, 0), 0).command(wheels, 0.1)

    def test_stall_and_deadline(self):
        for wheels, now in (((0, 0), 1.51), ((90, 90), 8)):
            with self.subTest(now=now), self.assertRaises(probe.StopProbe):
                probe.DistanceGuard((0, 0), 0).command(wheels, now)


class Clock:
    now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, duration):
        self.now += max(0, duration)


class FakeCan:
    def __init__(self, clock, fault=None):
        self.clock, self.fault = clock, fault
        self.feedback = probe.Feedback()
        self.cancelled = False
        self.events = []
        self.speed, self.position, self.mode, self.previous = 0, 0.0, 0, 0.0
        self.ever_moved = False

    def send(self, can_id, payload):
        self.events.append((can_id, payload))
        if can_id == 0x111:
            self.speed = struct.unpack('>hhhh', payload)[0]
            self.ever_moved |= self.speed != 0
        if can_id == 0x421:
            self.mode = payload[0]

    def receive(self, wait=probe.PERIOD):
        self.clock.sleep(wait)
        now = self.clock.now
        if self.fault == 'no-feedback':
            return
        self.position += self.speed * (now - self.previous)
        self.previous = now
        if self.fault == 'cancel' and self.ever_moved:
            self.cancelled = True
        if self.fault == 'loss' and self.ever_moved:
            return
        healthy(self.feedback, now, self.mode, (round(self.position),) * 2, self.speed)
        if self.fault == 'bad-stop' and self.ever_moved and self.speed == 0:
            self.feedback.latest[0x221] = (10, 0, 0, 0), now


class TestProbeLifecycle(unittest.TestCase):
    def test_stop_catches_up_to_live_feedback_instead_of_losing_one_frame_per_tick(self):
        clock=Clock()
        can=FakeCan(clock)
        # 200 Hz bus versus 50 Hz zero commands. The first 120 ms stall
        # leaves a queue which a one-frame-per-tick reader cannot escape.
        next_frame=-.12
        def receive(wait=probe.PERIOD):
            nonlocal next_frame
            if next_frame>clock.now:
                clock.sleep(min(wait,next_frame-clock.now))
            while next_frame<=clock.now:
                stamp=next_frame
                next_frame+=.005
                if clock.now-stamp>.1:raise probe.QueuedCanFrame('queued')
                healthy(can.feedback,stamp)
        can.receive=receive
        with patch.object(probe,'time',clock):
            report=probe.stop_and_check(can)
        self.assertTrue(report['stationary_feedback_verified'],report)
        self.assertGreater(report['expired_frames_during_stop'],0)
        self.assertLess(report['zero_command_duration_s'],1.2)
        self.assertTrue(all(event==(0x111,bytes(8)) for event in can.events))

    def test_expired_only_bus_cannot_confirm_stop_or_starve_zeros(self):
        clock=Clock();can=FakeCan(clock)
        healthy(can.feedback,clock.now)
        can.receive=Mock(side_effect=probe.QueuedCanFrame('queued'))
        with patch.object(probe,'time',clock):
            report=probe.stop_and_check(can)
        self.assertFalse(report['stationary_feedback_verified'])
        self.assertGreaterEqual(len(can.events),149)
        self.assertLessEqual(can.receive.call_count,len(can.events)*64)
        self.assertLess(clock.now,probe.STOP_TIMEOUT_S+.03)
        self.assertTrue(all(event==(0x111,bytes(8)) for event in can.events))

    def test_pre_stop_feedback_cannot_start_the_stillness_timer(self):
        clock=Clock();can=FakeCan(clock)
        healthy(can.feedback,-.01)
        def receive(wait):
            if clock.now>=.2:healthy(can.feedback,clock.now)
            if clock.now>=.4:can.feedback.latest[0x221]=(10,0,0,0),clock.now
        can.receive=receive
        with patch.object(probe,'time',clock), patch.object(probe,'STOP_TIMEOUT_S',.38):
            report=probe.stop_and_check(can)
        self.assertFalse(report['stationary_feedback_verified'])

    def run_fake(self, fault=None):
        clock = Clock()
        can = FakeCan(clock, fault)
        with patch.object(probe, 'time', clock):
            report = probe.run_probe(can)
        return report, can

    def test_nominal_100mm_zero_finish(self):
        report, can = self.run_fake()
        self.assertTrue(report['completed'], report)
        self.assertTrue(report['stop']['stationary_feedback_verified'])
        self.assertLessEqual(abs(report['final_estimated_distance_mm'] - 100), 1)
        self.assertEqual(can.events[-1], (0x111, bytes(8)))
        self.assertLessEqual(max(struct.unpack('>hhhh', payload)[0]
                                 for can_id, payload in can.events if can_id == 0x111), 30)

    def test_missing_preflight_never_transmits(self):
        report, can = self.run_fake('no-feedback')
        self.assertFalse(report['completed'])
        self.assertEqual(can.events, [])

    def test_cancel_and_lost_feedback_end_with_zero(self):
        for fault in ('cancel', 'loss'):
            with self.subTest(fault=fault):
                report, can = self.run_fake(fault)
                self.assertFalse(report['completed'])
                self.assertTrue(report['nonzero_command_sent'])
                self.assertEqual(can.events[-1], (0x111, bytes(8)))

    def test_cannot_report_success_without_stationary_feedback(self):
        report, _ = self.run_fake('bad-stop')
        self.assertFalse(report['completed'])
        self.assertFalse(report['stop']['stationary_feedback_verified'])

    def test_stop_waits_for_settling_without_relaxing_thresholds(self):
        clock = Clock()
        can = FakeCan(clock)
        receive = can.receive

        def settling(wait=probe.PERIOD):
            receive(wait)
            if clock.now < 1.5:
                can.feedback.latest[0x221] = (0, 35, 0, 0), clock.now

        can.receive = settling
        with patch.object(probe, 'time', clock):
            report = probe.stop_and_check(can)
        self.assertTrue(report['stationary_feedback_verified'])
        self.assertGreaterEqual(report['zero_command_duration_s'], 1.8)
        self.assertLess(report['zero_command_duration_s'], probe.STOP_TIMEOUT_S)
        self.assertTrue(all(event == (0x111, bytes(8)) for event in can.events))
        self.assertIn('Chassis is not stationary', report['errors'])

    def test_stop_remains_bounded_when_motion_feedback_persists(self):
        clock = Clock()
        can = FakeCan(clock, 'bad-stop')
        can.ever_moved = True
        with patch.object(probe, 'time', clock):
            report = probe.stop_and_check(can)
        self.assertFalse(report['stationary_feedback_verified'])
        self.assertGreaterEqual(clock.now, probe.STOP_TIMEOUT_S)
        self.assertLess(clock.now, probe.STOP_TIMEOUT_S + 0.03)
        self.assertTrue(all(event == (0x111, bytes(8)) for event in can.events))

    def test_default_does_not_open_socket(self):
        with patch.object(probe, 'CanIO') as can, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(probe.main([]), 0)
        can.assert_not_called()
        self.assertTrue(json.loads(out.getvalue())['no_can_socket_opened'])

    def test_down_interface_does_not_open_socket(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / 'report'
            with patch.object(probe, 'CanIO') as can, patch.object(probe.subprocess,
                    'check_output', return_value=json.dumps([interface(up=False)])), \
                    contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(probe.main(['--execute', '--output', str(output)]), 1)
            can.assert_not_called()
            self.assertFalse(json.loads((output / 'summary.json').read_text())['completed'])


class TestCanConfiguration(unittest.TestCase):
    def test_reject_inactive_listen_only_loopback_wrong_bitrate(self):
        invalid = [interface(up=False), interface(modes=['LISTEN-ONLY']),
                   interface(modes=['LOOPBACK'])]
        wrong_rate = interface()
        wrong_rate['linkinfo']['info_data']['bittiming']['bitrate'] = 250000
        invalid.append(wrong_rate)
        for info in invalid:
            with self.subTest(info=info), self.assertRaises(probe.StopProbe):
                probe.validate_interface(info)
            self.assertFalse(config.normal_interface(info))
        probe.validate_interface(interface())

    def test_setup_pins_identity_and_never_resets_active_link(self):
        with patch.object(config, 'device_identity', return_value='ABC'), \
                patch.object(config, 'interface_info', return_value=interface()), \
                patch.object(config, 'run') as run, contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(RuntimeError):
                config.setup('DIFFERENT')
            config.setup('ABC')
            run.assert_not_called()
        with patch.object(config, 'device_identity', return_value='ABC'), \
                patch.object(config, 'interface_info', return_value=interface(modes=['LISTEN-ONLY'])), \
                patch.object(config, 'run') as run:
            with self.assertRaises(RuntimeError):
                config.setup('ABC')
            run.assert_not_called()

    def test_setup_only_configures_fixed_can0(self):
        with patch.object(config, 'device_identity', return_value='ABC'), \
                patch.object(config, 'interface_info', side_effect=[interface(up=False), interface()]), \
                patch.object(config, 'run') as run, contextlib.redirect_stdout(io.StringIO()):
            config.setup('ABC')
        self.assertEqual([c.args[0] for c in run.call_args_list], [
            [config.IP, 'link', 'set', 'dev', 'can0', 'type', 'can', 'bitrate', '500000',
             'listen-only', 'off', 'loopback', 'off', 'restart-ms', '0'],
            [config.IP, 'link', 'set', 'dev', 'can0', 'up']])

    def test_serial_cannot_inject_service_or_rule(self):
        for serial in ('', '../abc', 'a\nExecStart=bad', 'a"', 'x y', 'x' * 65):
            with self.subTest(serial=serial), self.assertRaises(ValueError):
                config.assets(serial)
        assets = config.assets('ABC123')
        self.assertEqual(set(assets), {config.HELPER, config.UNIT, config.RULE})
        self.assertIn(b'--setup --serial ABC123', assets[config.UNIT])
        self.assertIn(b'ATTRS{serial}=="ABC123"', assets[config.RULE])

    def test_installer_does_not_replace_existing_different_file(self):
        with tempfile.TemporaryDirectory() as tmp:
            existing = Path(tmp) / 'unit'
            existing.write_bytes(b'existing config')
            with patch.object(config, 'assets', return_value={existing: b'new'}), \
                    patch.object(config, 'run') as run, self.assertRaises(RuntimeError):
                config.install('ABC')
            self.assertEqual(existing.read_bytes(), b'existing config')
            run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
