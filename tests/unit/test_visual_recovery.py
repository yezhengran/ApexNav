"""Offline guards for delayed visual odometry and sampled RGB-D recording."""
import contextlib
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from real_world_test_example import navigation_session, probe_sensors
from real_world_test_example.action_execution import PoseBacklogWait, PoseTimingError, StopProbe
from real_world_test_example.continuous_executor import VisualRecovery


class VisualRecoveryTests(unittest.TestCase):
    def test_profile_defaults_and_opt_out(self):
        parse = navigation_session.arguments
        default = parse([])
        self.assertTrue(default.visual_recovery)
        self.assertEqual((default.odom_max_age_ms, default.rgbd_interval_ms), (400, 200))
        for flags in (['--no-visual-recovery', '--rgbd-interval-ms', '100'],
                      ['--localization-source', 'lidar'], ['--control-mode', 'discrete']):
            args = parse(flags)
            self.assertFalse(args.visual_recovery)
            self.assertEqual(args.rgbd_interval_ms, 100)
        for flags in (['--localization-source', 'lidar', '--visual-recovery'],
                      ['--scene-policy', 'classic', '--rgbd-interval-ms', '200']):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                parse(flags)

    def test_only_delayed_adaptive_pose_may_wait_longer_at_zero(self):
        pose = dict(source='rgbd', scan_profile='front150', localization_mode='rgbd_direct',
                    adaptive_visual=True, visual_recovery=True)
        wait = PoseBacklogWait()
        error = PoseTimingError(pose, .85, .4)
        wait.hold(error, 10.)
        wait.hold(error, 11.1)
        with self.assertRaises(StopProbe):
            wait.hold(error, 12.01)
        for age in [-.001, float('nan'), float('inf'), 2.01]:
            self.assertFalse(PoseTimingError(pose, age, .4).transient)
        for key in ['visual_recovery', 'adaptive_visual']:
            self.assertFalse(PoseTimingError({**pose, key: False}, .85, .4).transient)

    def test_new_samples_quiet_feedback_and_revised_route_are_all_required(self):
        recovery = VisualRecovery()
        feedback = SimpleNamespace(last_motion_stamp=10.2, latest={0x221: (None, 10.6)})
        path = dict(id=5, mode=1, reason='navigation')
        hold = dict(id=6, mode=0, reason='visual_recovery')
        pose = dict(sequence=8, exposure_monotonic_s=9.5)
        self.assertTrue(recovery.hold(10., pose, path, False))
        pose.update(sequence=9, exposure_monotonic_s=10.1)
        for _ in range(4):
            self.assertTrue(recovery.hold(10.2, pose, hold, False))
        self.assertEqual(recovery.poses, 1)
        self.assertTrue(recovery.hold(10.3, pose, hold, True))
        self.assertEqual(recovery.poses, 0)
        for index in (10, 11, 12):
            pose.update(sequence=index, exposure_monotonic_s=10.6 + (index-10)*.1)
            self.assertTrue(recovery.hold(pose['exposure_monotonic_s']+.01, pose, hold, False))
            self.assertEqual(recovery.status(hold, True, feedback, pose), 'visual_timeout')
        feedback.latest[0x221] = (None, 10.8)
        self.assertEqual(recovery.status(hold, False, feedback, pose), 'visual_timeout')
        self.assertEqual(recovery.status(hold, True, feedback, pose), 'visual_ready')
        self.assertTrue(recovery.hold(10.85, pose, hold, False))
        self.assertTrue(recovery.hold(10.87, pose, path, False))
        revised = dict(path, id=7)
        self.assertTrue(recovery.hold(10.9, pose, revised, False))
        self.assertFalse(recovery.hold(10.92, pose, revised, False))
        self.assertEqual((recovery.count, recovery.completed), (1, 1))

    def test_stale_map_cannot_release_or_extend_the_deadline(self):
        recovery = VisualRecovery()
        route = dict(id=1, mode=0, reason='waiting_for_fresh_occupancy')
        for second in (0, 1, 2):
            pose = dict(sequence=second, exposure_monotonic_s=second)
            self.assertTrue(recovery.hold(second, pose, route, False))
        with self.assertRaisesRegex(StopProbe, 'Visual recovery timed out'):
            recovery.hold(3., dict(sequence=3, exposure_monotonic_s=3.), route, False)

    def test_storage_uses_exposures_and_keeps_pose_input_at_full_rate(self):
        from tests.unit.test_real_sensors import TestSensorGeometry
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'frames').mkdir()
            session = probe_sensors.ProbeSensors(root, navigation=True, scan_profile='front150',
                registration_profile='front150_navigation', select_frames=True, visual_recovery=True,
                visual_mount=SimpleNamespace(quaternion=[0.,0.,0.,1.],translation=[0.,0.,.76]),
                rgbd_interval_ms=200)
            session.camera = Mock()
            session.camera.poll.return_value = None
            session.quit_camera = Mock()
            session._record_visual_pose = Mock()
            session._publish_visual = Mock()
            session.quit_camera.is_set.side_effect = lambda: session.camera_inputs >= 8
            def wall():
                return 1000. + .1*session.camera_inputs
            def fetch(*args, **kwargs):
                return io.BytesIO(TestSensorGeometry().snapshot(rgb_stamp=wall()-.08,
                    depth_stamp=wall()-.07, frame_number=1+session.camera_inputs))
            with patch.object(probe_sensors, 'urlopen', fetch), patch.object(probe_sensors.time, 'time', wall):
                session._record_camera()
            self.assertIsNone(session.camera_error)
            self.assertEqual(session._record_visual_pose.call_count, 8)
            self.assertEqual([r['frame_number'] for r in session.frames], [1,3,5,7])
            self.assertEqual(session.latest_frame['frame_number'], 8)
            self.assertEqual(len(list((root/'frames').glob('*.npz'))), 4)
