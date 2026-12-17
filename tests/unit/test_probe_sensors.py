"""Bounded worker transport/cleanup and stale health; no device I/O."""
import io
import hashlib
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch

from real_world_test_example import probe_sensors as sensors
from tests.unit.test_record_static_sensors import fixture, encode


class ProbeSensorTests(unittest.TestCase):
    def test_navigation_registration_is_forwarded_without_launching_devices(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(sensors,'LiveLaserStream') as stream:
            session=sensors.ProbeSensors(Path(tmp),navigation=True,close_revolution=False,
                scan_profile='front150',registration_profile='front150_navigation')
            session.laser=Mock(stdout=io.BytesIO(b'')); session.laser_started_wall=1000.
            stream.return_value.records=[]
            session._record_laser()
            self.assertEqual(stream.call_args.kwargs['registration_profile'],'front150_navigation')
        with tempfile.TemporaryDirectory() as tmp, self.assertRaises(ValueError):
            sensors.ProbeSensors(Path(tmp),registration_profile='front150_navigation')

    def test_constructor_and_close_without_start_never_launch(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(sensors.subprocess, 'Popen') as launch:
            session = sensors.ProbeSensors(Path(directory))
            report = session.close()
        launch.assert_not_called()
        self.assertFalse(report['completed'])

    def test_published_pose_cannot_be_mutated_and_expiry_is_checked_at_use(self):
        with tempfile.TemporaryDirectory() as directory:
            session = sensors.ProbeSensors(Path(directory))
            session.latest_pose = dict(receive_monotonic_s=100., xy_m=[1., 2.], yaw_rad=0.)
            with patch.object(sensors.time, 'monotonic', return_value=100.05):
                result = session.laser_pose(); result['xy_m'][0] = 99
                self.assertEqual(session.laser_pose()['xy_m'][0], 1.)
            with patch.object(sensors.time, 'monotonic', return_value=100.21), self.assertRaisesRegex(RuntimeError, 'expired'):
                session.laser_pose()
            session.laser_error = 'registration failed'
            with self.assertRaisesRegex(RuntimeError, 'registration failed'): session.laser_pose()

    def test_missing_stale_exited_and_failed_camera_are_not_healthy(self):
        with tempfile.TemporaryDirectory() as directory:
            session = sensors.ProbeSensors(Path(directory))
            with self.assertRaises(LookupError): session.camera_health()
            session.latest_frame = dict(rgb_stamp=100., depth_stamp=100.01)
            session.camera = Mock(); session.camera.poll.return_value = None
            with patch.object(sensors.time, 'time', return_value=100.2): session.camera_health()
            with patch.object(sensors.time, 'time', return_value=100.51), self.assertRaises(RuntimeError): session.camera_health()
            session.camera.poll.return_value = 1
            with self.assertRaises(RuntimeError): session.camera_health()
            session.camera_error = 'camera session changed'
            with self.assertRaisesRegex(RuntimeError, 'session changed'): session.camera_health()

    def test_laser_binary_change_refused_before_launch(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(sensors.subprocess, 'Popen') as launch:
            binary = Path(directory)/'binary'; binary.write_bytes(b'unreviewed')
            session = sensors.ProbeSensors(Path(directory))
            with patch.object(sensors, 'URG_BINARY', binary), self.assertRaisesRegex(RuntimeError, 'Unreviewed'):
                session.start_laser()
        launch.assert_not_called()

    def test_revolution_default_uses_reviewed_600_scan_build(self):
        with tempfile.TemporaryDirectory() as directory, patch.object(sensors.subprocess, 'Popen') as launch:
            binary = Path(directory)/'urg_capture_revolution'
            binary.write_bytes(b'reviewed 600-scan executable')
            digest = hashlib.sha256(binary.read_bytes()).hexdigest()
            manifest = dict(source_sha256=hashlib.sha256(sensors.URG_SOURCE.read_bytes()).hexdigest(),
                            binary_sha256=digest)
            binary.with_suffix('.json').write_text(json.dumps(manifest))
            session = sensors.ProbeSensors(Path(directory), revolution=True, close_revolution=False)
            with patch.object(sensors, 'URG_REVOLUTION_BINARY', binary):
                self.assertEqual(session.validate_laser_binary(), (binary, digest))
                self.assertEqual(session.scan_count, 600)
                for field in ('source_sha256', 'binary_sha256'):
                    with self.subTest(field=field):
                        bad = dict(manifest); bad[field] = '0'*64
                        binary.with_suffix('.json').write_text(json.dumps(bad))
                        with self.assertRaises(RuntimeError): session.start_laser()
                binary.with_suffix('.json').unlink()
                with self.assertRaises(FileNotFoundError): session.start_laser()
        launch.assert_not_called()

    def test_owned_group_shutdown_has_finite_escalation(self):
        proc = Mock(pid=54321, returncode=-9)
        proc.wait.side_effect = [subprocess.TimeoutExpired('owned', 1), subprocess.TimeoutExpired('owned', 2), -9]
        proc.poll.return_value = -9
        errors = []
        with patch.object(sensors.os, 'killpg') as kill:
            sensors.ProbeSensors._end_process(proc, 6, errors, 'laser')
        self.assertEqual(kill.call_args_list[0].args, (54321, signal.SIGINT))
        self.assertEqual(kill.call_args_list[1].args, (54321, signal.SIGKILL))
        self.assertTrue(any('forced' in item for item in errors))

    def test_registration_failure_keeps_draining_to_verified_laser_stop(self):
        class RejectingStream:
            def __init__(self): self.error = None; self.records = []; self.calls = 0
            def feed(self, line):
                self.calls += 1
                if self.calls == 3:
                    self.error = 'bad geometry'
                    raise ValueError(self.error)
            def finish(self): raise AssertionError('Failed stream cannot finish as valid')
        stream = RejectingStream(); raw = encode(fixture())
        with tempfile.TemporaryDirectory() as directory:
            session = sensors.ProbeSensors(Path(directory))
            session.laser_started_wall = 999.
            session.laser = Mock(stdout=io.BytesIO(raw))
            with (patch.object(sensors, 'LiveLaserStream', return_value=stream),
                  patch.object(sensors.time, 'time', return_value=1006.)):
                session._record_laser()
            self.assertEqual(bytes(session.raw), raw)
            self.assertEqual((Path(directory)/'laser.jsonl').read_bytes(), raw)
            self.assertTrue(session.laser_summary['sensor_idle'])
            self.assertIn('bad geometry', session.laser_error)
            self.assertIsNone(session.latest_pose)
            self.assertEqual(stream.calls, 3)

    def test_failed_laser_stop_is_recorded_even_after_tracking_failure(self):
        rows = fixture(); rows[-1]['sensor_idle'] = False
        with tempfile.TemporaryDirectory() as directory:
            session = sensors.ProbeSensors(Path(directory)); session.laser_started_wall = 999.
            session.laser = Mock(stdout=io.BytesIO(encode(rows)))
            stream = Mock(error='already rejected', records=[])
            with (patch.object(sensors, 'LiveLaserStream', return_value=stream),
                  patch.object(sensors.time, 'time', return_value=1006.)):
                session._record_laser()
            self.assertIsNone(session.laser_summary)
            self.assertIn('verification failed', session.laser_error)

    def test_finalization_failure_keeps_original_tracking_error_and_both_records(self):
        rows=fixture();rows[-1]['sensor_idle']=False
        stream=Mock(error=None,records=[])
        def reject(_):
            stream.error='bad geometry'
            raise ValueError('bad geometry')
        stream.feed.side_effect=reject
        with tempfile.TemporaryDirectory() as directory:
            session=sensors.ProbeSensors(Path(directory),scan_profile='front150')
            session.laser_started_wall=999.;session.laser=Mock(stdout=io.BytesIO(encode(rows)))
            with patch.object(sensors,'LiveLaserStream',return_value=stream),patch.object(sensors.time,'time',return_value=1006.):
                session._record_laser()
            self.assertEqual(session.laser_error,'ValueError: bad geometry')
            errors=json.loads((Path(directory)/'laser-errors.json').read_text())
            self.assertEqual([v['stage'] for v in errors],['tracking','capture_finalize'])
            self.assertIn('verification failed',errors[1]['error'])
            state=json.loads((Path(directory)/'environment-pose.json').read_text())
            self.assertEqual(state['error'],session.laser_error)
            self.assertEqual(state['state'],'stopped')


if __name__ == '__main__': unittest.main()


class NavigationCameraGapTests(unittest.TestCase):
    def exercise(self, schedule, navigation):
        from tests.unit.test_real_sensors import TestSensorGeometry
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory); (root/'frames').mkdir()
            state=SimpleNamespace(mono=100., wall=1000., index=0)
            with patch.object(sensors.time,'monotonic',lambda:state.mono):
                session=sensors.ProbeSensors(root,navigation=navigation,close_revolution=False)
            session.camera=Mock();session.camera.poll.return_value=None
            session.quit_camera=Mock();session.quit_camera.is_set.side_effect=lambda:state.index>=len(schedule)
            def opened(*args,**kwargs):
                elapsed,age=schedule[state.index];state.index+=1
                state.mono=100.+elapsed;state.wall=1000.+elapsed
                raw=TestSensorGeometry().snapshot(rgb_stamp=state.wall-age,
                    depth_stamp=state.wall-age+.01,frame_number=state.index)
                return io.BytesIO(raw)
            with (patch.object(sensors,'urlopen',opened),
                  patch.object(sensors.time,'monotonic',lambda:state.mono),
                  patch.object(sensors.time,'time',lambda:state.wall)):
                session._record_camera()
            return session.frames,session.camera_gaps,session.camera_error

    def test_navigation_gap_discards_invalid_pair_without_resetting_session(self):
        frames,gaps,error=self.exercise([(0.,.1),(.4,1.),(.8,.1)],True)
        self.assertIsNone(error)
        self.assertEqual([f['frame_number'] for f in frames],[1,3])
        self.assertEqual(len(gaps),1)
        self.assertGreater(gaps[0]['rgb_age_s'],.5)

    def test_persistent_gap_or_strict_probe_still_fails(self):
        for navigation,elapsed in [(True,2.1),(False,.4)]:
            frames,_,error=self.exercise([(0.,.1),(elapsed,1.)],navigation)
            self.assertEqual(len(frames),1)
            self.assertIn('SnapshotTimingError',error)
