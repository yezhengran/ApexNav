"""Known-pose and reference switching tests. No ROS, camera, or actuators."""
from contextlib import redirect_stderr, redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from real_world_test_example import navigation_session, lidar_navigation, rgbd_odometry as ro
from real_world_test_example.probe_sensors import ProbeSensors
from tests.unit.test_rgbd_navigation import feature_pair, mount


def image(number):
    return dict(depth_stamp=10.+number/10., frame_number=number, session_id='fixed',
                depth=np.ones((48,64),np.float32))


def transform(dx=0., weak=False):
    delta = np.eye(4)
    delta[2,3] = dx
    return delta, dict(raw_matches=100, filtered_matches=30 if weak else 0,
                       matches=70 if weak else 100, inliers=65 if weak else 95)


class RobustVisualTests(unittest.TestCase):
    def test_separate_flag_reaches_direct_camera_worker_only(self):
        self.assertFalse(navigation_session.arguments([]).robust_visual)
        self.assertTrue(navigation_session.arguments(['--robust-visual']).robust_visual)
        with self.assertRaises(SystemExit), redirect_stderr(io.StringIO()):
            navigation_session.arguments(['--localization-source','lidar','--robust-visual'])
        with self.assertRaises(ValueError):
            ro.RgbdOdometry(mount(), robust_visual=True)
        output = io.StringIO()
        with redirect_stdout(output):
            lidar_navigation.main(['--scans','9000','--with-camera','--select-frames',
                '--visual-calibration','offline','--registration-profile','front150_navigation',
                '--robust-visual'])
        self.assertTrue(json.loads(output.getvalue())['robust_visual'])
        with tempfile.TemporaryDirectory() as tmp:
            probe = ProbeSensors(Path(tmp), navigation=True, select_frames=True,
                registration_profile='front150_navigation', scan_profile='front150',
                visual_mount=mount(), robust_visual=True)
            self.assertTrue(probe.visual.robust_visual)
            self.assertIsNone(probe.camera)

    def test_repeated_descriptors_with_wrong_locations_and_known_motion(self):
        delta = np.eye(4)
        delta[:3,:3] = cv2.Rodrigues(np.array([0.,.025,0.]))[0]
        a,b = feature_pair(delta)
        # Every second feature is a visually identical corner at the wrong location.
        b.descriptors[::2] = np.roll(b.descriptors[::2], 27, axis=0)
        with self.assertRaises(ro.InsufficientView):
            ro.register_features(a,b)
        result, quality = ro.register_features(a,b,filter_repeats=True)
        self.assertGreater(quality['filtered_matches'], 80)
        self.assertGreaterEqual(quality['inliers'], 95)
        np.testing.assert_allclose(result, delta, atol=1e-6)

    def test_no_agreement_between_cells_is_not_a_pose(self):
        centers = np.array([(40.+i*80,40.+j*80) for i in range(4) for j in range(3)])
        uv = np.repeat(centers, 12, axis=0)
        shifts = np.zeros_like(uv)
        shifts[::2,0] = 60.
        shifts[1::2,0] = -60.
        with self.assertRaises(ro.InsufficientView):
            ro.consistent_flow(uv, uv+shifts, 600.)
        self.assertTrue(ro.consistent_flow(uv, uv+2., 600.).all())

    def test_filter_cannot_bypass_depth_consistency(self):
        a,b = feature_pair(np.eye(4))
        b.points *= 1.2
        with self.assertRaisesRegex(ro.RgbdRejected,'consistency'):
            ro.register_features(a,b,filter_repeats=True)

    def exercise(self, fits, recover_gaps=False):
        self.tracker = ro.RgbdOdometry(mount(),select_frames=True,robust_visual=True,
                                       recover_gaps=recover_gaps)
        self.enter_patch = patch.object(ro,'Features',side_effect=lambda f: SimpleNamespace(frame=f))
        self.enter_patch.start()
        self.addCleanup(self.enter_patch.stop)
        matching = patch.object(ro,'register_features',side_effect=fits)
        self.addCleanup(matching.stop)
        self.match = matching.start()
        self.step(0)

    def step(self, i):
        f = image(i)
        return self.tracker.update(f,f['depth_stamp']+.01,i/10.)

    def test_weak_support_promotes_early_but_good_key_is_retained(self):
        self.exercise([transform(), transform(weak=True), transform()])
        self.step(1)
        self.assertEqual(self.tracker.key.frame['frame_number'],0)
        self.assertTrue(self.step(2)['quality']['adaptive_promotion'])
        self.assertEqual(self.step(3)['quality']['reference_frame'],2)

    def test_one_retry_uses_previous_valid_world_transform_and_promotes(self):
        self.exercise([transform(.01), ro.InsufficientView('poor'), transform(.01)])
        self.step(1)
        p = self.step(2)
        self.assertEqual(self.match.call_count,3)
        self.assertAlmostEqual(p['xy_m'][0],.02)
        self.assertEqual(p['quality']['reference_frame'],1)
        self.assertEqual(p['quality']['retry_reason'],'poor')
        self.assertEqual(self.tracker.key.frame['frame_number'],2)

    def test_skipped_frame_never_becomes_reference(self):
        self.exercise([transform(),ro.InsufficientView('key'),ro.InsufficientView('previous'),
                       ro.InsufficientView('poor'),transform()])
        self.step(1)
        self.assertIsNone(self.step(2))
        self.assertEqual(self.step(3)['quality']['reference_frame'],1)
        self.assertEqual(self.match.call_count,5)

    def test_hard_fault_is_latched_without_retry(self):
        self.exercise([transform(),ro.RgbdRejected('invalid geometry')])
        self.step(1)
        with self.assertRaisesRegex(ro.RgbdRejected,'invalid geometry'):
            self.step(2)
        with self.assertRaisesRegex(ro.RgbdRejected,'latched'):
            self.step(3)
        self.assertEqual(self.match.call_count,2)

    def test_retry_must_pass_motion_jump_gate(self):
        self.exercise([transform(),ro.InsufficientView('poor'),transform(.20)])
        self.step(1)
        with self.assertRaisesRegex(ro.RgbdRejected,'jump'):
            self.step(2)
        self.assertEqual(self.tracker.last['frame_number'],1)

    def test_short_gap_reuses_last_good_transform_and_preserves_origin(self):
        self.exercise([transform(.01),transform(.02),transform(.01)],True)
        self.step(1)
        p=self.step(7)
        self.assertAlmostEqual(p['quality']['gap_s'],.6)
        self.assertEqual(p['quality']['reference_frame'],1)
        self.assertAlmostEqual(p['xy_m'][0],.03)
        self.assertEqual(self.step(8)['quality']['reference_frame'],7)
        self.assertFalse(self.tracker.rematching)

    def test_gap_with_low_support_may_wait_without_chaining_failed_exposures(self):
        self.exercise([transform(),ro.InsufficientView('low support'),transform()],True)
        self.step(1)
        self.assertIsNone(self.step(7))
        self.assertEqual(self.tracker.last['frame_number'],1)
        self.assertEqual(self.step(8)['quality']['reference_frame'],1)

    def test_cadence_skip_does_not_mask_a_gap_in_accepted_poses(self):
        self.exercise([transform(),transform()],True)
        self.step(1)
        early=dict(image(2),depth_stamp=10.15)
        self.assertIsNone(self.tracker.update(early,10.16,.16))
        p=self.tracker.update(dict(image(7),depth_stamp=10.62),10.63,.63)
        self.assertAlmostEqual(p['quality']['gap_s'],.52)
        self.assertEqual(p['quality']['reference_frame'],1)

    def test_gap_retry_cannot_renew_selection_deadline(self):
        self.exercise([transform(),ro.InsufficientView('bad')],True)
        self.step(1)
        self.assertIsNone(self.step(7))
        with self.assertRaisesRegex(ro.RgbdRejected,'selection timed out'):
            self.step(11)
        self.assertEqual(self.match.call_count,2)

    def test_extended_gap_does_not_expand_motion_tolerance(self):
        self.exercise([transform(),transform(.12)],True)
        self.step(1)
        with self.assertRaisesRegex(ro.RgbdRejected,'motion jump'):
            self.step(15)

    def test_gap_fails_closed_for_legacy_or_invalid_input(self):
        for enabled,frame in [(False,image(7)),(True,image(17)),(True,dict(image(7),session_id='other')),
                             (True,dict(image(7),frame_number=1)),(True,dict(image(7),depth_stamp=10.))]:
            with self.subTest(enabled=enabled,frame=frame['frame_number']):
                tracker=ro.RgbdOdometry(mount(),select_frames=True,robust_visual=True,recover_gaps=enabled)
                with (patch.object(ro,'Features',side_effect=lambda f: SimpleNamespace(frame=f)),
                      patch.object(ro,'register_features',return_value=transform()) as match):
                    tracker.update(image(0),10.,10.)
                    tracker.update(image(1),10.1,10.1)
                    with self.assertRaisesRegex(ro.RgbdRejected,'discontinuity'):
                        tracker.update(frame,frame['depth_stamp'],frame['depth_stamp'])
                    self.assertTrue(tracker.failed)
                    self.assertEqual(match.call_count,1)
