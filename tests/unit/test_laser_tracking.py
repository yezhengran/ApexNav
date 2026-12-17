"""Clock, data loss and latched invalidation; no sensor or motion I/O."""
import contextlib
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from real_world_test_example.laser_registration import (BidirectionalConsistencyRejected, Cloud,
    LocalizationRejected, NumericalConvergenceRejected, POLICIES, transform)
from real_world_test_example.laser_tracking import LaserTracker, LiveLaserStream
from real_world_test_example import replay_laser_pose
from tests.unit.test_record_static_sensors import fixture, encode


class LaserTrackingTests(unittest.TestCase):
    def test_adaptive_age_uses_five_beam_support_and_hysteresis(self):
        t = LaserTracker(self.rows[0], keyframes=True, max_keyframe_scans=10, adaptive_keyframes=True,
            scan_profile='front150', laser_mount=dict(parent_frame='base_link',yaw_rad=0.),
            registration_profile='front150_navigation')
        counts = iter([70,48,47,48,55,56,50,50,50,50,50,50,50,50,50])
        def cloud(*args,stats,**kwargs):
            stats.update(five_beam=next(counts),three_beam=30)
            return object()
        with (patch('real_world_test_example.laser_tracking.scan_cloud',side_effect=cloud),
              patch('real_world_test_example.laser_tracking.register_pair',return_value=(np.eye(3),{}))):
            results = [t.update(r,r['receive_monotonic_s']) for r in self.rows[1:16]]
        self.assertEqual([r['keyframe_age_limit'] for r in results], [10,10,4,4,4]+[10]*10)
        self.assertEqual([r['keyframe_index'] for r in results], [0]*4+[4]*10+[14])
        with self.assertRaises(ValueError):
            LaserTracker(self.rows[0],adaptive_keyframes=True,keyframes=True,max_keyframe_scans=10)

    def reference_tracker(self, profile='front150_navigation', frames=2, resolution=False):
        tracker=LaserTracker(fixture()[0],keyframes=True,max_keyframe_scans=10,
            scan_profile='front150',laser_mount=dict(parent_frame='base_link',yaw_rad=0.),
            registration_profile=profile,allow_resolution_fallback=resolution)
        with (patch('real_world_test_example.laser_tracking.scan_cloud',side_effect=lambda *a,**k:object()),
              patch('real_world_test_example.laser_tracking.register_pair',return_value=(transform(.01,0,.01),{}))):
            for row in fixture()[1:1+frames]:tracker.update(row,row['receive_monotonic_s'])
        return tracker

    def test_navigation_references_previous_fresh_scan_with_same_quality_gates(self):
        tracker=self.reference_tracker(); previous=tracker.previous; before=tracker.pose.copy()
        rejected=BidirectionalConsistencyRejected(.05,.01,POLICIES['front150_navigation'])
        delta=transform(.01,.002,.01);row=fixture()[3]
        with (patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
              patch('real_world_test_example.laser_tracking.register_pair',side_effect=[rejected,(delta,{})]) as fit):
            result=tracker.update(row,row['receive_monotonic_s'])
        np.testing.assert_allclose(tracker.pose,before@delta)
        self.assertIs(fit.call_args.args[1],previous)
        self.assertEqual(fit.call_args.kwargs['quality_profile'],'front150_navigation')
        self.assertEqual(result['keyframe_index'],2)
        self.assertEqual(result['quality']['reference_fallback']['accepted_reference_index'],1)

    def test_iteration_cap_references_adjacent_scan_only_after_numerical_fallback(self):
        tracker = self.reference_tracker(resolution=True)
        before, previous = tracker.pose.copy(), tracker.previous
        row, delta = fixture()[3], transform(.006, -.002, .003)
        with (patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
              patch('real_world_test_example.laser_tracking.register_pair',
                    side_effect=[NumericalConvergenceRejected('cap'), (delta, dict(inliers=57))]) as fit):
            result = tracker.update(row, row['receive_monotonic_s'])
        self.assertEqual(fit.call_count, 2)
        self.assertIs(fit.call_args.args[1], previous)
        self.assertNotIn('initial', fit.call_args.kwargs)
        self.assertEqual(fit.call_args.kwargs['quality_profile'], 'front150_navigation')
        self.assertTrue(fit.call_args.kwargs['allow_resolution_fallback'])
        np.testing.assert_allclose(tracker.pose, before @ delta)
        self.assertEqual(result['keyframe_index'], 2)
        self.assertEqual(result['quality']['inliers'], 57)
        diagnostic = result['quality']['reference_fallback']
        self.assertEqual(diagnostic['rejection_type'], 'NumericalConvergenceRejected')
        self.assertEqual((diagnostic['rejected_keyframe_index'], diagnostic['accepted_reference_index']), (0,1))

    def test_iteration_cap_preserves_other_profiles_and_latches_failed_adjacent_fit(self):
        for kind in ('disabled', 'legacy', 'same_reference', 'second_failure'):
            tracker = self.reference_tracker('front150_relaxed' if kind=='legacy' else 'front150_navigation',
                frames=1 if kind=='same_reference' else 2, resolution=kind!='disabled')
            row = fixture()[tracker.sequence+2]
            before, key = tracker.pose.copy(), tracker.key_cloud
            with (self.subTest(kind=kind),patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
                  patch('real_world_test_example.laser_tracking.register_pair',
                        side_effect=NumericalConvergenceRejected('cap')) as fit):
                with self.assertRaisesRegex(LocalizationRejected, 'cap'):
                    tracker.update(row,row['receive_monotonic_s'])
                self.assertEqual(fit.call_count, 2 if kind=='second_failure' else 1)
                self.assertIs(tracker.key_cloud, key)
                np.testing.assert_array_equal(tracker.pose, before)
                with self.assertRaises(LocalizationRejected): tracker.sample(row['receive_monotonic_s'])

    def test_failed_alternative_does_not_change_reference_pose_or_unlatch(self):
        tracker=self.reference_tracker();before=tracker.pose.copy();reference=tracker.key_cloud
        row=fixture()[3]
        with (patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
              patch('real_world_test_example.laser_tracking.register_pair',side_effect=[
                  BidirectionalConsistencyRejected(.05,.01,POLICIES['front150_navigation']),
                  LocalizationRejected('Degenerate adjacent scan')]) as fit):
            with self.assertRaisesRegex(LocalizationRejected,'Bidirectional.*Degenerate'):tracker.update(row,row['receive_monotonic_s'])
        self.assertEqual(fit.call_count,2)
        np.testing.assert_array_equal(tracker.pose,before)
        self.assertIs(tracker.key_cloud,reference)
        self.assertEqual(tracker.sequence,1)
        with self.assertRaises(LocalizationRejected):tracker.sample(row['receive_monotonic_s'])

    def test_reference_alternative_never_bypasses_profile_clock_or_other_rejections(self):
        for kind in ('legacy','same_reference','stale','geometry'):
            tracker=self.reference_tracker('front150_relaxed' if kind=='legacy' else 'front150_navigation',
                frames=1 if kind=='same_reference' else 2)
            row=fixture()[tracker.sequence+2]
            error=(LocalizationRejected('bad geometry') if kind=='geometry' else
                BidirectionalConsistencyRejected(.05,.01,POLICIES['front150_navigation']))
            with (self.subTest(kind=kind),patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
                  patch('real_world_test_example.laser_tracking.register_pair',side_effect=error) as fit):
                with self.assertRaises(LocalizationRejected):tracker.update(row,row['receive_monotonic_s']+(.8 if kind=='stale' else 0))
                self.assertEqual(fit.call_count,0 if kind=='stale' else 1)

    def test_navigation_integrates_bounded_backlog_but_never_makes_old_pose_fresh(self):
        from real_world_test_example.action_execution import validate_pose, PoseTimingError
        from real_world_test_example.environment_pose import BasePose
        rows=fixture(); now=[100.01]
        stream=LiveLaserStream(clock=lambda:now[0],keyframes=True,scan_profile='front150',
            laser_mount=dict(parent_frame='base_link',yaw_rad=0.),registration_profile='front150_navigation')
        stream.feed(encode(rows[:1]))
        with patch('real_world_test_example.laser_tracking.register_pair',return_value=(np.eye(3),{})):
            for row,age in zip(rows[1:5],[.01,.35,.26,.17]):
                now[0]=row['receive_monotonic_s']+age
                stream.feed(encode([row]))
        self.assertEqual(len(stream.records),4)
        converter=BasePose(dict(translation_m=[.15,0.,.25],yaw_rad=0.))
        old=converter.convert(stream.records[1])
        with self.assertRaises(PoseTimingError) as caught:validate_pose(old,100.45)
        self.assertTrue(caught.exception.transient)
        validate_pose(converter.convert(stream.records[-1]),100.47)
        now[0]=rows[5]['receive_monotonic_s']+.751
        with self.assertRaises(LocalizationRejected):stream.feed(encode([rows[5]]))
        with self.assertRaises(LocalizationRejected):stream.feed(b'')

    def test_keyframe_age_refreshes_only_successful_pose_and_is_opt_in(self):
        rows=fixture()
        for maximum in (0,10):
            tracker=LaserTracker(rows[0],keyframes=True,max_keyframe_scans=maximum)
            with (patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
                  patch('real_world_test_example.laser_tracking.register_pair',return_value=(np.eye(3),{}))):
                for row in rows[1:12]:tracker.update(row,row['receive_monotonic_s'])
            self.assertEqual(tracker.key_index,maximum)
            old=tracker.key_cloud
            with (patch('real_world_test_example.laser_tracking.scan_cloud',return_value=object()),
                  patch('real_world_test_example.laser_tracking.register_pair',side_effect=LocalizationRejected('bad scene'))):
                with self.assertRaises(LocalizationRejected):tracker.update(rows[12],rows[12]['receive_monotonic_s'])
            self.assertIs(tracker.key_cloud,old)
            with self.assertRaises(LocalizationRejected):tracker.sample(rows[12]['receive_monotonic_s'])
        for opts in (dict(max_keyframe_scans=10),dict(keyframes=True,max_keyframe_scans=1)):
            with self.assertRaises(ValueError):LaserTracker(rows[0],**opts)

    def setUp(self):
        self.rows = fixture()
        self.scan = self.rows[1]
        self.tracker = LaserTracker(self.rows[0])

    def test_invalid_metadata_rejected(self):
        for key, value in [('count', 681), ('frame', 'base_link'),
                           ('angle_increment_rad', -.006), ('time_is_synchronized', True)]:
            data = dict(self.rows[0], **{key: value})
            with self.subTest(key=key), self.assertRaises(LocalizationRejected):
                LaserTracker(data)

    def test_missing_sample_cannot_be_used_as_zero_pose(self):
        with self.assertRaises(LocalizationRejected):
            self.tracker.sample(100)

    def test_old_future_duplicate_gap_and_bad_tick_latch_failure(self):
        for kind in ('old', 'future', 'duplicate', 'gap', 'tick', 'queue'):
            tracker = LaserTracker(self.rows[0])
            # No fitting occurs in these cases; dummy projection isolates clocks.
            with patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()):
                tracker.update(self.scan, 100.01)
                second = copy.deepcopy(self.rows[2]); now = 100.11
                if kind == 'old': now = 100.31
                if kind == 'future': now = 100.09
                if kind == 'duplicate': second = self.scan
                if kind == 'gap': second['index'] = 2
                if kind == 'tick': second['sensor_ms'] = self.scan['sensor_ms']
                if kind == 'queue': second['receive_monotonic_s'] = 100.001; second['sensor_ms'] = (self.scan['sensor_ms']+250) % 2**24
                with self.subTest(kind=kind), self.assertRaises(LocalizationRejected):
                    tracker.update(second, now)
                with self.assertRaises(LocalizationRejected):
                    tracker.update(self.rows[2], 100.11)
                with self.assertRaises(LocalizationRejected):
                    tracker.sample(100.11)

    def test_expired_pose_invalidates_even_after_data_resumes(self):
        with patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()):
            self.tracker.update(self.scan, 100.01)
            with self.assertRaises(LocalizationRejected):
                self.tracker.sample(100.201)
            with self.assertRaises(LocalizationRejected):
                self.tracker.update(self.rows[2], 100.11)

    def test_tick_wrap_and_pose_composition_no_can_or_zero_fallback(self):
        with (patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()),
              patch('real_world_test_example.laser_tracking.register_pair', return_value=(transform(.01, -.02, .03), {}))):
            first = self.tracker.update(self.scan, 100.01)
            self.assertFalse(first['matched'])
            for row in self.rows[2:5]: result = self.tracker.update(row, row['receive_monotonic_s']+.01)
            self.assertAlmostEqual(result['yaw_rad'], .09)
            expected = np.linalg.matrix_power(transform(.01, -.02, .03), 3)
            np.testing.assert_allclose(result['xy_m'], expected[:2, 2])
            result['xy_m'][0] = 999
            self.assertLess(self.tracker.sample(100.31)['xy_m'][0], .1)

    def test_bad_registration_latches_without_updating_pose(self):
        with (patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()),
              patch('real_world_test_example.laser_tracking.register_pair', side_effect=LocalizationRejected('Degenerate'))):
            self.tracker.update(self.scan, 100.01)
            with self.assertRaises(LocalizationRejected): self.tracker.update(self.rows[2], 100.11)
            with self.assertRaises(LocalizationRejected): self.tracker.sample(100.11)
            self.assertEqual(self.tracker.sequence, 0)

    def test_cycle_option_is_explicit_and_does_not_bypass_failure_latch(self):
        for enabled in (False, True):
            tracker = LaserTracker(self.rows[0], resolve_small_cycles=enabled, allow_resolution_fallback=enabled)
            with (patch('real_world_test_example.laser_tracking.scan_cloud', return_value=object()),
                  patch('real_world_test_example.laser_tracking.register_pair',
                        side_effect=LocalizationRejected('bad geometry')) as fit):
                tracker.update(self.rows[1], 100.01)
                with self.assertRaises(LocalizationRejected): tracker.update(self.rows[2], 100.11)
                self.assertEqual(fit.call_args.kwargs['resolve_small_cycles'], enabled)
                self.assertEqual(fit.call_args.kwargs['allow_resolution_fallback'], enabled)
                with self.assertRaises(LocalizationRejected): tracker.sample(100.11)

    def test_replay_default_is_offline_and_output_cannot_overwrite_source(self):
        with patch.object(replay_laser_pose, 'replay') as run, contextlib.redirect_stdout(io.StringIO()) as out:
            self.assertEqual(replay_laser_pose.main([]), 0)
        run.assert_not_called()
        self.assertFalse(json.loads(out.getvalue())['opens_device'])
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'laser.jsonl'; path.write_bytes(encode(self.rows))
            with self.assertRaises(FileExistsError):
                replay_laser_pose.main(['--laser-jsonl', str(path), '--output', str(path)])
            self.assertEqual(path.read_bytes(), encode(self.rows))

    def test_failed_replay_keeps_partial_and_stops_on_first_rejection(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'laser.jsonl'; path.write_bytes(encode(self.rows))
            with (patch.object(replay_laser_pose.registration, 'scan_cloud', return_value=object()),
                  patch.object(replay_laser_pose.registration, 'register_pair',
                      side_effect=[(np.eye(3), {}), LocalizationRejected('bad scene')]) as fit):
                report = replay_laser_pose.replay(path)
            self.assertFalse(report['completed'])
            self.assertEqual(report['accepted_pairs'], 1)
            self.assertEqual(report['errors'][0]['index'], 2)
            self.assertEqual(fit.call_count, 2)

    def test_live_stream_fragments_all_frames_and_stop_confirmation(self):
        now = [100.01]
        stream = LiveLaserStream(clock=lambda: now[0])
        with patch('real_world_test_example.laser_tracking.register_pair', return_value=(np.eye(3), {})):
            for row in self.rows:
                if row['type'] == 'scan': now[0] = row['receive_monotonic_s']+.01
                block = (json.dumps(row)+'\n').encode()
                stream.feed(block[:17]); stream.feed(block[17:])
                stream.check_fresh()
            stream.finish()
        self.assertEqual(len(stream.records), 50)
        self.assertLess(max(r['receipt_to_result_seconds'] for r in stream.records), .011)

    def test_live_stream_accounts_for_processing_latency(self):
        times = iter([100.01, 100.201])
        stream = LiveLaserStream(clock=lambda: next(times))
        stream.feed(encode(self.rows[:1]))
        with self.assertRaisesRegex(LocalizationRejected, 'expired'):
            stream.feed(encode(self.rows[1:2]))
        self.assertEqual(stream.records, [])
        with self.assertRaises(LocalizationRejected): stream.feed(b'')

    def test_live_stream_gap_invalidates_without_waiting_for_next_frame(self):
        now = [100.01]; stream = LiveLaserStream(clock=lambda: now[0])
        stream.feed(encode(self.rows[:2]))
        now[0] = 100.201
        with self.assertRaisesRegex(LocalizationRejected, 'expired'): stream.check_fresh()
        with self.assertRaises(LocalizationRejected): stream.finish()

    def test_live_stream_partial_or_bad_stop_cannot_pass(self):
        stream = LiveLaserStream(clock=lambda: 100.01)
        stream.feed(encode(self.rows[:2]))
        with self.assertRaises(LocalizationRejected): stream.finish()
        with self.assertRaisesRegex(LocalizationRejected, 'Incomplete'):
            stream.feed(encode(self.rows[-1:]))


if __name__ == '__main__':
    unittest.main()
