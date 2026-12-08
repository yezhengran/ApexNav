import contextlib
import copy
import io
import json
import math
from pathlib import Path
import stat
import tempfile
import unittest
from unittest import mock
from urllib.error import URLError

from real_world_test_example import record_static_sensors as recorder


def fixture():
    meta = dict(type='metadata', model='URG-04LX-UG01', frame='laser_unaligned',
                count=682, scan_period_s=.1, range_min_m=.02, range_max_m=5.6,
                starts_motion=False, time_is_synchronized=False,
                angle_min_rad=-340*2*math.pi/1024, angle_increment_rad=2*math.pi/1024)
    scans = [dict(type='scan', index=i, sensor_ms=(2**24-200+i*100) % 2**24,
                  receive_wall_s=1000+i*.1, receive_monotonic_s=100+i*.1,
                  ranges_mm=[1000]*682) for i in range(50)]
    summary = dict(type='summary', completed=True, scans=50, stop_acknowledged=True,
                   sensor_idle=True, signal=0, starts_motion=False, error=None)
    return [meta, *scans, summary]


def encode(rows):
    return ('\n'.join(json.dumps(row) for row in rows)+'\n').encode()


class StaticSensorTests(unittest.TestCase):
    def test_default_does_not_open_hardware_or_stdin(self):
        with mock.patch.object(recorder, 'record') as run, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(recorder.main([]), 0)
        run.assert_not_called()
        self.assertFalse(json.loads(out.getvalue())['opens_device'])

    def test_full_capture_accepts_device_tick_wrap(self):
        scans, summary = recorder.validate_laser(encode(fixture()), 999, 1006)
        self.assertEqual(len(scans), 50)
        self.assertTrue(summary['sensor_idle'])

    def test_partial_failed_or_wrong_geometry_rejected(self):
        cases = []
        rows = fixture(); del rows[2]; cases.append(rows)
        rows = fixture(); rows[-1]['sensor_idle'] = False; cases.append(rows)
        rows = fixture(); rows[-1]['stop_acknowledged'] = False; cases.append(rows)
        rows = fixture(); rows[-1]['signal'] = 2; cases.append(rows)
        rows = fixture(); rows[-1]['error'] = 'failure'; cases.append(rows)
        rows = fixture(); rows[0]['angle_increment_rad'] *= -1; cases.append(rows)
        rows = fixture(); rows[0]['frame'] = 'base_link'; cases.append(rows)
        for rows in cases:
            with self.subTest(last=rows[-1], first=rows[0]):
                with self.assertRaises(ValueError):
                    recorder.validate_laser(encode(rows), 999, 1006)

    def test_stale_missing_repeated_and_invalid_scans_rejected(self):
        rows = fixture()
        with self.assertRaises(ValueError):
            recorder.validate_laser(encode(rows), 1010, 1020)
        changes = [('sensor_ms', rows[1]['sensor_ms']), ('receive_wall_s', 999),
                   ('receive_monotonic_s', float('nan')), ('index', 7),
                   ('ranges_mm', [1000]*681), ('ranges_mm', [262144]*682),
                   ('ranges_mm', [True]*682)]
        for key, value in changes:
            data = copy.deepcopy(rows)
            data[2][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                recorder.validate_laser(encode(data), 999, 1006)

    def test_invalid_range_codes_preserved_not_called_free(self):
        rows = fixture()
        rows[1]['ranges_mm'][:4] = [0, 6, 7, 15]
        scans, _ = recorder.validate_laser(encode(rows), 999, 1006)
        self.assertEqual(scans[0]['ranges_mm'][:4], [0, 6, 7, 15])

    def test_overlap_requires_both_rgb_and_depth_inside_interval(self):
        scans = fixture()[1:-1]
        frames = [dict(rgb_stamp=1001, depth_stamp=1001.01),
                  dict(rgb_stamp=999.99, depth_stamp=1000.01),
                  dict(rgb_stamp=1004.89, depth_stamp=1004.91),
                  dict(rgb_stamp=1006, depth_stamp=1006)]
        self.assertEqual(recorder.overlap_count(frames, scans), 1)

    def test_root_or_nonpipe_rejected_before_hardware(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'never-created'
            with mock.patch.object(recorder.os, 'geteuid', return_value=0), self.assertRaises(ValueError):
                recorder.record(path, 'unused', 0)
            with (mock.patch.object(recorder.os, 'geteuid', return_value=1000),
                  mock.patch.object(recorder.os, 'fstat', return_value=mock.Mock(st_mode=stat.S_IFREG)),
                  self.assertRaises(ValueError)):
                recorder.record(path, 'unused', 0)
            self.assertFalse(path.exists())

    def test_can_start_failure_cleans_up_and_never_starts_camera(self):
        with (tempfile.TemporaryDirectory() as tmp,
              mock.patch.object(recorder.os, 'geteuid', return_value=1000),
              mock.patch.object(recorder.os, 'fstat', return_value=mock.Mock(st_mode=stat.S_IFIFO)),
              mock.patch.object(recorder.socket, 'socket'),
              mock.patch('real_world_test_example.can_odometry.ReceiveOnlyOdometry') as receive,
              mock.patch.object(recorder.subprocess, 'Popen') as popen,
              contextlib.redirect_stdout(io.StringIO())):
            receive.return_value.start.side_effect = RuntimeError('CAN unavailable')
            path = Path(tmp)/'capture'
            self.assertEqual(recorder.record(path, 'unused', 0), 1)
            report = json.loads((path/'summary.json').read_text())
            self.assertFalse(report['completed'])
            self.assertFalse(report['starts_motion'])
            receive.return_value.close.assert_called_once()
            popen.assert_not_called()

    def simulate_record(self, *, stream=True, camera_delay=0, camera_exits=False, track_laser=False):
        clock = [0.]
        chunks = iter([encode(fixture()), b''])

        def camera_reply(*args, **kwargs):
            if clock[0] < camera_delay:
                raise URLError('Camera still starting')
            response = mock.MagicMock()
            response.__enter__.return_value.read.return_value = b'fake snapshot'
            return response

        def snapshot(*args):
            return dict(session_id='one', frame_number=int(clock[0]*100)+1,
                        stamp=1000+clock[0], depth_stamp=1000+clock[0])

        with (tempfile.TemporaryDirectory() as tmp,
              mock.patch.object(recorder.os, 'geteuid', return_value=1000),
              mock.patch.object(recorder.os, 'fstat', return_value=mock.Mock(st_mode=stat.S_IFIFO)),
              mock.patch.object(recorder.os, 'read', side_effect=lambda *_: next(chunks)),
              mock.patch.object(recorder.socket, 'socket'),
              mock.patch.object(recorder.select, 'select', side_effect=lambda *_:
                                ([9] if stream and clock[0] >= 5 else [], [], [])),
              mock.patch.object(recorder.time, 'time', side_effect=lambda: 1000+clock[0]),
              mock.patch.object(recorder.time, 'monotonic', side_effect=lambda: clock[0]),
              mock.patch.object(recorder.time, 'sleep', side_effect=lambda s: clock.__setitem__(0, clock[0]+s)),
              mock.patch('real_world_test_example.can_odometry.ReceiveOnlyOdometry') as receive,
              mock.patch('real_world_test_example.sensor_geometry.read_snapshot', side_effect=snapshot),
              mock.patch.object(recorder, 'urlopen', side_effect=camera_reply),
              mock.patch.object(recorder.subprocess, 'Popen') as popen,
              contextlib.redirect_stdout(io.StringIO())):
            receive.return_value.sample.side_effect = lambda: (1000+clock[0], 0, 0, 0, 0, 0)
            popen.return_value.poll.return_value = 1 if camera_exits else None
            path = Path(tmp)/'capture'
            code = recorder.record(path, 'fake-camera-python', 9, track_laser)
            report = json.loads((path/'summary.json').read_text())
            receive.return_value.close.assert_called_once()
            if not camera_exits:
                popen.return_value.terminate.assert_called_once()
            return code, report

    def test_complete_pipeline_records_overlap_and_releases_camera(self):
        code, report = self.simulate_record()
        self.assertEqual(code, 0)
        self.assertGreaterEqual(report['overlapping_rgbd_frames_by_receipt_interval'], 5)
        self.assertFalse(report['time_is_synchronized'])
        self.assertFalse(report['navigation_ready'])

    def test_blocked_pipe_has_deadline_and_closes_camera(self):
        code, report = self.simulate_record(stream=False)
        self.assertEqual(code, 1)
        self.assertLess(report['elapsed_s'], 20.1)
        self.assertIn('deadline', report['errors'][0])

    def test_late_camera_and_exited_camera_do_not_report_success(self):
        code, report = self.simulate_record(camera_delay=5)
        self.assertEqual(code, 1)
        self.assertIn('Insufficient overlapping', report['errors'][0])
        code, report = self.simulate_record(camera_exits=True)
        self.assertEqual(code, 1)
        self.assertIn('Camera process exited', report['errors'][0])

    def test_live_tracking_rejects_buffered_stale_stream_and_cleans_up(self):
        code, report = self.simulate_record(track_laser=True)
        self.assertEqual(code, 1)
        self.assertTrue(report['live_laser_tracking'])
        self.assertEqual(report['tracked_laser_frames'], 0)
        self.assertIn('stale', report['laser_tracking_error'])


if __name__ == '__main__':
    unittest.main()
