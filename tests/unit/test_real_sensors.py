"""Physical sensor geometry/clock and receive-only CAN checks without hardware."""
import io
import json
import math
import socket
import struct
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
from real_world_test_example.sensor_geometry import CameraMount, WheelOdometry, TimeAlignedOdometry, read_snapshot
from real_world_test_example.can_odometry import ReceiveOnlyOdometry, WIRE, interface_info, netlink_attributes
from real_world_test_example import sensor_node


class TestVisualPairs(unittest.TestCase):
    def test_camera_read_does_not_block_or_queue_behind_an_outstanding_read(self):
        started, release = threading.Event(), threading.Event()
        def slow(url):
            started.set()
            release.wait(2.)
            return b'frame'
        reader = sensor_node.SnapshotReader()
        try:
            with patch.object(sensor_node, 'snapshot_bytes', side_effect=slow) as fetch:
                self.assertIsNone(reader.poll('camera',10.))
                self.assertTrue(started.wait(.5))
                self.assertIsNone(reader.poll('camera',10.15))
                fetch.assert_called_once()
                release.set()
                reader.pending.result(timeout=.5)
                self.assertEqual(reader.poll('camera',10.16), b'frame')
        finally:
            release.set()
            reader.close()

    def frame(self, i):
        return dict(session_id='a', frame_number=i, stamp=10.+i*.1, depth_stamp=10.+i*.1+.004)

    def test_pipeline_retains_newer_pairs_while_waiting_for_depth_pose(self):
        q = sensor_node.VisualPairs()
        q.push(self.frame(0))
        with self.assertRaises(LookupError):
            q.take(9., 10.002, 10.10)
        for i in range(1, 12):
            q.push(self.frame(i))
            q.push(self.frame(i))
            p = q.take(9., self.frame(i)['stamp'], 10.06+i*.1)
            self.assertEqual(p['frame_number'], i-1)
            self.assertEqual(len(q.pending), 1)
        self.assertEqual(q.take(10.8, 11.11, 11.2)['frame_number'], 11)
        with self.assertRaises(LookupError):
            q.take(10.8, 11.11, 11.2)

    def test_freshest_complete_pair_only_and_no_extrapolation(self):
        q = sensor_node.VisualPairs()
        for i in range(10):
            q.push(self.frame(i))
        self.assertLessEqual(len(q.pending), 6)
        self.assertEqual(q.take(10.55, 10.85, 11.)['frame_number'], 8)
        with self.assertRaises(LookupError):
            q.take(10., 11., 11.41)  # the remaining pair has expired
        q.push(self.frame(14))
        with self.assertRaises(LookupError):
            q.take(11.402, 11.45, 11.47)  # RGB predates pose history

    def test_session_and_clock_changes_rejected(self):
        q = sensor_node.VisualPairs()
        q.push(self.frame(1))
        for bad in (self.frame(0), dict(self.frame(2),session_id='b'),
                    dict(self.frame(1),stamp=10.12), dict(self.frame(2),depth_stamp=10.1)):
            with self.assertRaises(ValueError):
                q.push(bad)


class TestSensorGeometry(unittest.TestCase):
    def mount(self, **extra):
        return dict(parent_frame='base_link', child_frame='camera_color_optical_frame',
            translation_m=[-.15, 0., .76], quaternion_xyzw=[-.5, .5, -.5, .5],
            diagnostic_only=True, source='test fixture', **extra)

    def snapshot(self, **extra):
        values = dict(rgb=np.zeros((12, 16, 3), np.uint8), depth=np.ones((12, 16), np.float32),
            intrinsic=[20., 0., 8., 0., 20., 6., 0., 0., 1.], distortion=[0.]*5,
            rgb_stamp=100., depth_stamp=100.02, schema_version=2, session_id='test',
            clock_domain='global_time', frame_number=10)
        values.update(extra)
        output = io.BytesIO(); np.savez(output, **values)
        return output.getvalue()

    def test_diagnostic_mount_is_explicit_and_rotates_with_base(self):
        with self.assertRaises(ValueError):
            CameraMount.from_dict(self.mount())
        mount = CameraMount.from_dict(self.mount(), True)
        position, quaternion = mount.world_pose(1., 2., math.pi/2)
        np.testing.assert_allclose(position, [1., 1.85, .76])
        from real_world_test_example.target_perception import quaternion_matrix
        # Camera optical forward points along world +y after the base turns left.
        np.testing.assert_allclose(quaternion_matrix(quaternion)@np.array([0., 0., 1.]),
                                   [0., 1., 0.], atol=1e-12)

    def test_bad_mount_units_rotation_and_frame_rejected(self):
        for key, value in [('translation_m', [-15, 0, 76]),
                           ('quaternion_xyzw', [0, 0, 0, 0]), ('parent_frame', 'world'),
                           ('source', '')]:
            data = self.mount(); data[key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                CameraMount.from_dict(data, True)

    def test_snapshot_requires_camera_clock_freshness_and_alignment(self):
        frame = read_snapshot(self.snapshot(), 100.1)
        self.assertEqual(frame['frame_number'], 10)
        for extra in ({'schema_version': 1}, {'clock_domain': 'hardware_clock'},
                      {'rgb_stamp': 98.}, {'rgb_stamp': 101.}, {'depth_stamp': 100.08},
                      {'rgb_stamp': float('nan')}, {'depth': np.ones((12, 16), np.uint16)},
                      {'depth': np.ones((11, 16), np.float32)}):
            with self.subTest(extra=list(extra)), self.assertRaises(ValueError):
                read_snapshot(self.snapshot(**extra), 100.1)

    def test_wheel_straight_motion_wrap_and_exposure_interpolation(self):
        odom = WheelOdometry()
        odom.update(1., [2**31-10, 0], 0.)
        odom.update(1.1, [-2**31+10, 20], 0.)
        self.assertAlmostEqual(odom.at(1.05)[1], .01)
        self.assertAlmostEqual(odom.at(1.1)[1], .02)
        with self.assertRaises(ValueError):
            odom.at(1.11)  # No camera-time extrapolation.

    def test_wheel_turn_uses_reported_radians_per_second(self):
        odom = WheelOdometry()
        odom.update(1., [0, 0], .2)
        odom.update(1.1, [10, 30], .2)
        _, x, y, yaw, linear, angular = odom.at(1.1)
        self.assertAlmostEqual(yaw, .02)
        self.assertAlmostEqual(x, .02*math.cos(.01))
        self.assertAlmostEqual(y, .02*math.sin(.01))
        self.assertAlmostEqual(linear, .2)
        self.assertAlmostEqual(angular, .2)

    def test_wheel_gaps_jumps_and_clock_regression_fail(self):
        for stamp, wheels in ((1., [0, 0]), (.9, [0, 0]), (1.3, [0, 0]), (1.01, [100, 100])):
            odom = WheelOdometry(); odom.update(1., [0, 0], 0.)
            with self.subTest(stamp=stamp, wheels=wheels), self.assertRaises(ValueError):
                odom.update(stamp, wheels, 0.)

    def test_native_angular_integration_covers_rates_between_wheel_packets(self):
        odom = TimeAlignedOdometry()
        odom.update_angular(1., 0.)
        odom.update_wheels(1.01, [0, 0])
        self.assertFalse(odom.history)  # No extrapolation of the newest rate.
        odom.update_angular(1.02, .4)
        odom.update_angular(1.04, 0.)
        odom.update_wheels(1.05, [10, 10])
        odom.update_angular(1.06, .4)
        # Native integral at 1.05=.009, local origin at 1.01=.001 radians.
        self.assertAlmostEqual(odom.history[-1][3], .008)
        self.assertAlmostEqual(odom.history[-1][5], .2)
        self.assertAlmostEqual(odom.history[-1][1], .01*math.cos(.004))
        with self.assertRaises(ValueError): odom.at(1.051)

    def test_aligned_heading_does_not_use_wheel_difference(self):
        odom = TimeAlignedOdometry()
        odom.update_wheels(.99, [0, 0])  # Discard startup packet without rates.
        odom.update_angular(1., .2)
        odom.update_wheels(1., [0, 0])
        odom.update_wheels(1.1, [10, -10])
        odom.update_angular(1.1, .2)
        self.assertAlmostEqual(odom.history[-1][3], .02)
        self.assertEqual(odom.history[-1][1:3], (0., 0.))

    def test_aligned_odometry_rejects_missing_rates_gaps_and_regressions(self):
        for stamp in (1., .9, 1.251, float('nan')):
            odom = TimeAlignedOdometry(); odom.update_angular(1., 0.)
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                odom.update_angular(stamp, 0.)
        odom = TimeAlignedOdometry(); odom.update_wheels(1., [0, 0])
        odom.update_wheels(1.2, [0, 0])
        with self.assertRaises(ValueError): odom.update_wheels(1.26, [0, 0])

    def test_node_preview_does_not_open_hardware(self):
        with patch('builtins.print') as output, patch('socket.socket') as socket:
            self.assertEqual(sensor_node.main([]), 0)
        socket.assert_not_called()
        self.assertFalse(json.loads(output.call_args.args[0])['starts_motion'])


class TestReceiveOnlyCan(unittest.TestCase):
    def test_interface_query_is_getlink_only_and_parses_kernel_can_attributes(self):
        def attr(kind, payload):
            size = len(payload)+4
            return struct.pack('=HH', size, kind)+payload+bytes((-size)%4)
        data = (attr(1, struct.pack('=I', 500000))+attr(4, struct.pack('=I', 0))
                +attr(5, struct.pack('=II', 0, 0)))
        body = struct.pack('=BBHiII', 0, 0, 280, 6, 1, 0)
        body += attr(18, attr(1, b'can\0')+attr(2, data))
        response = struct.pack('=IHHII', 16+len(body), 16, 0, 1, 0)+body
        owner = self
        class Route:
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def settimeout(self, value): pass
            def bind(self, value): owner.assertEqual(value, (0, 0))
            def sendto(self, request, address):
                owner.assertEqual(struct.unpack_from('=IHHII', request), (32, 18, 1, 1, 0))
                owner.assertEqual(struct.unpack_from('=BBHiII', request, 16), (0, 0, 0, 6, 0, 0))
                owner.assertEqual(address, (0, 0))
            def recv(self, length): return response
        with patch('socket.if_nametoindex', return_value=6), patch('socket.socket', return_value=Route()) as create:
            info = interface_info()
        create.assert_called_once_with(socket.AF_NETLINK, socket.SOCK_RAW, socket.NETLINK_ROUTE)
        self.assertEqual(info['linkinfo']['info_data']['bittiming']['bitrate'], 500000)
        self.assertEqual(info['flags'], ['UP'])
        for value in (b'\x00', struct.pack('=HH', 3, 1), struct.pack('=HH', 10, 1)):
            with self.assertRaises(ValueError): netlink_attributes(value)

    def test_receive_stream_has_no_send_capability_and_keeps_local_origin(self):
        receiver = ReceiveOnlyOdometry()
        now = time.time()
        messages = [(0x211, struct.pack('>BBHHBB', 0, 1, 270, 0, 0, 0), now-.03),
                    (0x221, bytes(8), now-.03)]
        messages += [(0x311, struct.pack('>ii', 100, 100), now-dt) for dt in (.03, .02, .01)]
        messages += [(0x221, bytes(8), now-.005)]  # Covers queued wheel stamps.
        owner = self
        class Socket:
            def __enter__(self): return self
            def __exit__(self, *args): pass
            def setsockopt(self, level, option, value):
                if level==socket.SOL_CAN_RAW and option==socket.CAN_RAW_FILTER:
                    filters = list(struct.iter_unpack('=II', value))
                    owner.assertEqual([f[0] for f in filters], [0x211, 0x221, 0x311])
                    for ident, mask in filters:
                        # Linux routes masks containing CAN_ERR_FLAG to error lists.
                        owner.assertEqual(mask & 0x20000000, 0)
                        owner.assertEqual(mask & 0xC00007FF, 0xC00007FF)
            def bind(self, address):
                if address!=('can0',): raise AssertionError('Wrong device')
            def recvmsg(self, *args):
                ident, payload, timestamp = messages.pop(0)
                if not messages: receiver.stop.set()
                ns = int(timestamp*1e9)
                return WIRE.pack(ident, 8, payload), [(1, 35, struct.pack('@ll', ns//10**9, ns%10**9))], 0, None
        sock = Socket()
        with patch('socket.socket', return_value=sock), patch('select.select', return_value=([sock], [], [])):
            receiver._receive()
        self.assertIsNone(receiver.error)
        self.assertTrue(receiver.ready.is_set())
        self.assertEqual(receiver.sample()[1:4], (0., 0., 0.))
        self.assertFalse(hasattr(sock, 'send'))

    def test_latched_fault_and_stale_feedback_are_not_returned_as_positions(self):
        receiver = ReceiveOnlyOdometry()
        receiver.error = 'bus off'
        with self.assertRaisesRegex(RuntimeError, 'bus off'): receiver.sample()
        receiver.error = None
        receiver.ready.set()
        receiver.latest = {ident: (time.time()-1, None) for ident in (0x211, 0x221, 0x311)}
        with self.assertRaisesRegex(RuntimeError, 'feedback lost'): receiver.sample()


if __name__=='__main__':
    unittest.main()
