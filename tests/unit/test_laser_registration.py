"""Synthetic geometric checks; never connect a sensor or CAN socket."""
import math
import unittest
from unittest.mock import patch

import numpy as np

from real_world_test_example.laser_registration import (
    Cloud, LocalizationRejected, register_pair, scan_cloud, transform, _small_cycle,
)
from real_world_test_example import laser_registration as registration


def room():
    a = np.linspace(-1.4, 1.4, 100)
    b = np.linspace(.3, 2., 100)
    return Cloud(np.concatenate((np.column_stack((np.full(100, 2.), a)),
                                 np.column_stack((b, np.full(100, 1.5))),
                                 np.column_stack((b*.7, np.full(100, -1.7))))),
                 np.repeat([[1., 0.], [0., 1.], [0., 1.]], 100, axis=0))


def observe(cloud, pose):
    return Cloud((cloud.points-pose[:2, 2])@pose[:2, :2], cloud.normals@pose[:2, :2])


class LaserRegistrationTests(unittest.TestCase):
    def test_resolution_fallback_recovers_motion_only_after_iteration_cap(self):
        previous = room(); expected = transform(.025, -.018, .04)
        current = observe(previous, expected)
        original = registration._fit
        calls = []
        def capped_once(source, target, initial, **kwargs):
            calls.append(kwargs)
            if len(calls) == 1:
                raise registration.NumericalConvergenceRejected('Registration did not converge')
            return original(source, target, initial, **kwargs)
        with patch.object(registration, '_fit', side_effect=capped_once):
            result, quality = register_pair(current, previous, allow_resolution_fallback=True)
        np.testing.assert_allclose(result, expected, atol=1e-5)
        self.assertEqual(quality['numerical_fallback'], 'range_resolution')
        self.assertEqual(len(calls), 3)  # failed strict, one numerical retry, independent reverse
        self.assertTrue(calls[1]['resolution_tolerance'])
        self.assertLess(quality['closure_translation_m'], 1e-5)

    def test_resolution_fallback_is_opt_in_and_never_retries_bad_geometry(self):
        cloud = room()
        for error, enabled, attempts in (
                (registration.NumericalConvergenceRejected('cap'), False, 1),
                (registration.NumericalConvergenceRejected('cap'), True, 2),
                (LocalizationRejected('bad geometry'), True, 1)):
            with patch.object(registration, '_fit', side_effect=error) as fit:
                with self.assertRaises(LocalizationRejected):
                    register_pair(cloud, cloud, allow_resolution_fallback=enabled)
                self.assertEqual(fit.call_count, attempts)
        for source, target in (
                (Cloud(cloud.points[:100], cloud.normals[:100]), Cloud(cloud.points[:100], cloud.normals[:100])),
                (Cloud(cloud.points+[4., 4.], cloud.normals), cloud)):
            with self.assertRaises(LocalizationRejected):
                register_pair(source, target, allow_resolution_fallback=True)

    def test_resolution_fallback_retains_bidirectional_rejection(self):
        with patch.object(registration, '_fit', side_effect=[
                registration.NumericalConvergenceRejected('cap'),
                (transform(.01), {}), (transform(.01), {})]):
            with self.assertRaisesRegex(LocalizationRejected, 'Bidirectional'):
                register_pair(room(), room(), allow_resolution_fallback=True)

    def test_repeated_small_cycle_on_noisy_uneven_surfaces_recovers_known_motion(self):
        rng = np.random.default_rng(169)
        a, b = rng.uniform(-1.4, 1.4, 100), rng.uniform(.3, 2., 100)
        points = np.concatenate((np.column_stack((np.full(100, 2.), a)),
                                 np.column_stack((b, np.full(100, 1.5))),
                                 np.column_stack((b*.7, np.full(100, -1.7)))))
        points += rng.normal(0, .003, points.shape)
        normals = np.repeat([[1., 0.], [0., 1.], [0., 1.]], 100, axis=0)
        angle = rng.normal(0, .08, 300); c, s = np.cos(angle), np.sin(angle)
        normals = np.column_stack((c*normals[:, 0]-s*normals[:, 1],
                                   s*normals[:, 0]+c*normals[:, 1]))
        previous = Cloud(points, normals)
        expected = transform(.005, -.002, .006)
        current = observe(previous, expected)
        current = Cloud(current.points+rng.normal(0, .004, current.points.shape), current.normals)
        with self.assertRaisesRegex(LocalizationRejected, 'did not converge'):
            register_pair(current, previous)  # Original method remains the default.
        result, quality = register_pair(current, previous, resolve_small_cycles=True)
        self.assertLess(np.linalg.norm(result[:2, 2]-expected[:2, 2]), .001)
        self.assertLess(abs(math.atan2(result[1, 0], result[0, 0])-.006), .0005)
        self.assertEqual(quality['convergence'], 'bounded_cycle')
        self.assertEqual(quality['cycle_period'], 2)
        self.assertLess(quality['closure_translation_m'], .001)

    def test_cycle_must_repeat_and_remain_below_translation_and_angle_bounds(self):
        a, b = transform(), transform(.0002, 0, .0001)
        chosen, _ = _small_cycle([(a, 2.), (b, 1.), (a, 2.), (b, 1.)])
        np.testing.assert_array_equal(chosen, b)
        for other in (transform(.000501, 0, 0), transform(0, 0, .000201)):
            self.assertIsNone(_small_cycle([(a, 2.), (other, 1.), (a, 2.), (other, 1.)]))
        drift = transform(.000002, 0, 0)
        self.assertIsNone(_small_cycle([(a, 2.), (b, 1.), (drift@a, 2.), (drift@b, 1.)]))
        self.assertIsNone(_small_cycle([(a, 2.), (b, 1.), (a, 2.)]))

    def test_three_and_four_state_cycles_choose_observed_lowest_cost_pose(self):
        for period in (3, 4):
            states = [(transform(i*.0001, 0, i*.00004), float(period-i)) for i in range(period)]
            chosen, quality = _small_cycle(states+states)
            np.testing.assert_array_equal(chosen, states[-1][0])
            self.assertEqual(quality['cycle_period'], period)
            # An incomplete second period and a slowly drifting cycle are not convergence.
            self.assertIsNone(_small_cycle(states+states[:-1]))
            drifted = [(transform(.000002)@p, c) for p, c in states]
            self.assertIsNone(_small_cycle(states+drifted))

    def test_cycle_diameter_not_just_individual_steps_is_bounded(self):
        for states in ([transform(-.0003), transform(), transform(.0003)],
                       [transform(yaw=-.00011), transform(), transform(yaw=.00011)]):
            history = [(p, 1.) for p in states]*2
            self.assertIsNone(_small_cycle(history))
        # A non-repeating narrow cluster is not a cycle either.
        self.assertIsNone(_small_cycle([(transform(i*.00001), 1.) for i in range(8)]))

    def test_cycle_option_does_not_admit_degenerate_or_nonoverlapping_geometry(self):
        cloud = room()
        for source, target, reason in (
                (Cloud(cloud.points[:100], cloud.normals[:100]),
                 Cloud(cloud.points[:100], cloud.normals[:100]), 'Degenerate'),
                (Cloud(cloud.points+[4., 4.], cloud.normals), cloud, 'overlap')):
            with self.assertRaisesRegex(LocalizationRejected, reason):
                register_pair(source, target, resolve_small_cycles=True)

    def test_recovers_translation_and_yaw_with_correct_direction(self):
        previous = room()
        expected = transform(.028, -.019, math.radians(2.3))
        observed, quality = register_pair(observe(previous, expected), previous)
        np.testing.assert_allclose(observed, expected, atol=1e-5)
        self.assertLess(quality['closure_translation_m'], 1e-5)
        self.assertFalse(quality['navigation_ready'])
        self.assertEqual(quality['coordinate_frame'], 'laser_unaligned')

    def test_rotation_about_base_preserves_sensor_lever_arm_motion(self):
        base_to_sensor = transform(.16, .035, -.02)
        base_motion = transform(0., 0., .05)
        sensor_motion = np.linalg.inv(base_to_sensor)@base_motion@base_to_sensor
        previous = room()
        result, _ = register_pair(observe(previous, sensor_motion), previous)
        self.assertGreater(np.linalg.norm(result[:2, 2]), .005)
        np.testing.assert_allclose(base_to_sensor@result@np.linalg.inv(base_to_sensor), base_motion, atol=1e-5)

    def test_stationary_noise_is_bounded_without_can_prior(self):
        previous = room()
        noise = np.random.default_rng(51).normal(0, .003, previous.points.shape)
        result, quality = register_pair(Cloud(previous.points+noise, previous.normals), previous)
        self.assertLess(np.linalg.norm(result[:2, 2]), .002)
        self.assertLess(abs(math.atan2(result[1, 0], result[0, 0])), .002)
        self.assertLess(quality['median_residual_m'], .004)

    def test_outliers_do_not_force_motion(self):
        previous = room()
        p = previous.points.copy()
        p[::10] += [3., 2.]
        result, quality = register_pair(Cloud(p, previous.normals), previous)
        np.testing.assert_allclose(result, np.eye(3), atol=1e-6)
        self.assertLess(quality['overlap'], 1.)

    def test_single_wall_and_parallel_corridor_rejected(self):
        previous = room()
        for selection in (slice(0, 100), slice(100, None)):
            degenerate = Cloud(previous.points[selection], previous.normals[selection])
            with self.subTest(selection=selection), self.assertRaisesRegex(LocalizationRejected, 'Degenerate'):
                register_pair(degenerate, degenerate)

    def test_missing_overlap_does_not_return_identity(self):
        previous = room()
        shifted = Cloud(previous.points+[4., 4.], previous.normals)
        with self.assertRaisesRegex(LocalizationRejected, 'overlap'):
            register_pair(shifted, previous)

    def test_invalid_or_large_prior_rejected(self):
        previous = room()
        cases = [np.full((3, 3), np.nan), np.diag([2., 1., 1.]), np.eye(4),
                 transform(.13, 0., 0.), transform(0., 0., math.radians(11))]
        for initial in cases:
            with self.subTest(initial=initial), self.assertRaises(LocalizationRejected):
                register_pair(previous, previous, initial)

    def test_nonfinite_or_missing_cloud_rejected(self):
        previous = room()
        for p, n in [(previous.points[:10], previous.normals[:10]),
                     (previous.points*np.nan, previous.normals),
                     (previous.points, previous.normals*2)]:
            with self.assertRaises(LocalizationRejected):
                register_pair(Cloud(p, n), previous)

    def test_laser_windows_do_not_bridge_invalid_returns_or_change_input(self):
        angle = -.7+np.arange(240)*.006
        raw = np.rint(2000/np.cos(angle)).astype(int)
        raw[115:125] = 7
        original = raw.copy()
        cloud = scan_cloud(raw, -.7, .006)
        np.testing.assert_array_equal(raw, original)
        self.assertTrue(np.all(np.abs(cloud.points[:, 0]-2) < .001))
        self.assertTrue(np.all(np.abs(cloud.normals[:, 0]) > .99))
        bearings = np.arctan2(cloud.points[:, 1], cloud.points[:, 0])
        self.assertFalse(np.any((bearings >= angle[113]) & (bearings <= angle[126])))

    def test_invalid_or_only_near_far_ranges_rejected(self):
        for raw in ([7]*682, [299]*682, [5600]*682, [True]*682, [1000.]*682, [-1]*682):
            with self.subTest(sample=raw[0]), self.assertRaises(LocalizationRejected):
                scan_cloud(raw, -2., .006)


if __name__ == '__main__':
    unittest.main()
