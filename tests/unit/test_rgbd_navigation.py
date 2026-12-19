"""Known geometry, expiry, source isolation and collision tests; no hardware."""
import copy
import io
import json
import math
from pathlib import Path
import tempfile
import time
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from real_world_test_example import rgbd_approach as approach
from real_world_test_example.action_execution import validate_pose, StopProbe
from real_world_test_example.environment_pose import EnvironmentReceiver, relative_motion
from real_world_test_example.rgbd_odometry import Features, RgbdOdometry, RgbdRejected, extrinsic, register_features, feature_depths
from real_world_test_example.rgbd_sensors import RgbdFloor, RgbdSensors, observed_ground
from real_world_test_example.sensor_geometry import CameraMount
from real_world_test_example.target_perception import evidence_images
from PIL import Image
from real_world_test_example.target_approach import ApproachGuard, execute_guard


def mount():
    return CameraMount(np.array([-.15, 0., .76]), np.array([-.5, .5, -.5, .5]), True)


def feature_pair(delta, seed=7):
    """Independent known 3-D scene/projected image correspondences."""
    rng = np.random.default_rng(seed)
    reference = np.column_stack((rng.uniform(-.9, .9, 200), rng.uniform(-.6, .6, 200), rng.uniform(1.4, 3., 200)))
    current = (reference-delta[:3, 3])@delta[:3, :3]
    k = np.array([[450., 0, 320], [0, 450., 240], [0, 0, 1.]])
    descriptors = rng.integers(0, 256, (len(reference), 32), dtype=np.uint8)
    def make(points):
        pixels = cv2.projectPoints(points, np.zeros(3), np.zeros(3), k, np.zeros(5))[0][:, 0]
        return SimpleNamespace(points=points, uv=pixels, k=k, distortion=np.zeros(5), descriptors=descriptors.copy())
    return make(reference), make(current)


def frame(number=1, stamp=100., session='a'):
    return dict(frame_number=number, depth_stamp=stamp, session_id=session)


def pose(x=0., yaw=0., now=100., sequence=2):
    return dict(source='rgbd', state='tracking', coordinate_frame='world', matched=True, sequence=sequence,
        session_id='a', xy_m=[x, 0.], yaw_rad=yaw, receive_monotonic_s=now,
        receive_wall_s=now+1000, exposure_monotonic_s=now, exposure_wall_s=now+1000,
        camera_world=np.eye(4).tolist())


class RgbdNavigationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls): cv2.setNumThreads(1)

    def test_batched_feature_depths_match_scalar_rule_at_edges_holes_and_discontinuities(self):
        rng = np.random.default_rng(93)
        for dtype in (np.float32, np.float64):
            depth = rng.normal(2., .01, (40, 60)).astype(dtype)
            depth[::4, ::3] = np.nan; depth[::3, ::5] = 0
            depth[:, 25:35] = .2; depth[10:15] = 4.8; depth[30:] = .21
            pixels = np.c_[rng.uniform(0, 59, 1000), rng.uniform(0, 39, 1000)]
            pixels = np.r_[pixels, [[0,0],[59,39],[0,20],[59,20],[1.5,2.5],[25,20]]]
            expected = []
            for u, v in pixels:
                x, y = int(round(u)), int(round(v))
                patch = depth[max(0,y-1):y+2, max(0,x-1):x+2]
                valid = patch[np.isfinite(patch) & (patch > .2) & (patch < 4.8)]
                expected.append(np.median(valid) if len(valid) >= 5 and np.ptp(valid) < .08 else np.nan)
            np.testing.assert_array_equal(feature_depths(depth, pixels), expected)
        self.assertEqual(feature_depths(depth, np.empty((0, 2))).size, 0)

    def test_independent_pnp_recovers_known_translation_and_rotation(self):
        delta = np.eye(4)
        delta[:3, :3] = cv2.Rodrigues(np.array([.02, .07, -.015]))[0]
        delta[:3, 3] = [.02, -.015, .08]
        got, quality = register_features(*feature_pair(delta))
        np.testing.assert_allclose(got, delta, atol=1e-6)
        self.assertGreater(quality['inliers'], 190)

    def test_depth_scale_disagreement_rejected(self):
        a, b = feature_pair(np.eye(4))
        b.points *= 1.2
        with self.assertRaises(RgbdRejected): register_features(a, b)

    def test_sparse_or_spatially_concentrated_matches_rejected(self):
        a, b = feature_pair(np.eye(4))
        for item in (a, b):
            item.points[:, :2] *= .02
            item.uv[:, 0] = item.points[:, 0]/item.points[:, 2]*450+320
            item.uv[:, 1] = item.points[:, 1]/item.points[:, 2]*450+240
        with self.assertRaises(RgbdRejected): register_features(a, b)

    def test_untextured_depth_cannot_invent_identity(self):
        f = dict(rgb=np.zeros((480, 640, 3), np.uint8), depth=np.ones((480, 640), np.float32),
                 intrinsic=np.eye(3), distortion=np.zeros(5))
        with self.assertRaises(RgbdRejected): Features(f)

    def test_camera_lever_arm_removed_and_full_camera_pose_preserved(self):
        ex = extrinsic(mount()); body = np.eye(4)
        body[:3, :3] = cv2.Rodrigues(np.array([0., 0., .04]))[0]
        body[:3, 3] = [.015, .003, 0.]
        delta = np.linalg.inv(ex)@body@ex
        a, b = feature_pair(delta)
        tracker = RgbdOdometry(mount())
        with patch('real_world_test_example.rgbd_odometry.Features', side_effect=[a, b]):
            first = tracker.update(frame(), 100., 10.)
            got = tracker.update(frame(2, 100.2), 100.2, 10.2)
        self.assertFalse(first['matched']); self.assertTrue(got['matched'])
        np.testing.assert_allclose(got['xy_m'], [.015, .003], atol=1e-6)
        self.assertAlmostEqual(got['yaw_rad'], .04, places=6)
        np.testing.assert_allclose(got['camera_world'], body@ex, atol=1e-6)

    def test_planar_pose_integrates_local_motion_despite_vertical_and_tilt_drift(self):
        ex=extrinsic(mount())
        local=np.eye(4)
        local[:3,:3]=cv2.Rodrigues(np.array([0.,.01,0.]))[0]
        local[:3,3]=[.003,0.,.007]
        step=np.linalg.inv(ex)@local@ex
        def run(planar):
            tracker=RgbdOdometry(mount(),planar_odometry=planar)
            with patch('real_world_test_example.rgbd_odometry.Features'), patch.object(
                    tracker,'_match',side_effect=lambda *_:(tracker.world_camera@step,step,{},False)):
                for n in range(15):
                    t=100.+n*.1
                    result=tracker.update(frame(n+1,t),t,t)
            return result
        with self.assertRaisesRegex(RgbdRejected,'planar-motion'):
            run(False)
        pose=run(True)
        np.testing.assert_allclose(pose['xy_m'],[.042,0.],atol=1e-9)
        self.assertAlmostEqual(pose['yaw_rad'],0.)
        self.assertAlmostEqual(pose['camera_world'][2][3],.76)

    def test_planar_mode_still_rejects_instantaneous_jump_and_invalid_transform(self):
        for value in (.15,float('nan')):
            tracker=RgbdOdometry(mount(),planar_odometry=True)
            with patch('real_world_test_example.rgbd_odometry.Features'):
                tracker.update(frame(),100.,10.)
                world=tracker.world_camera.copy()
                world[2,3]+=value
                with patch.object(tracker,'_match',return_value=(world,np.eye(4),{},False)):
                    with self.assertRaisesRegex(RgbdRejected,'motion jump'):
                        tracker.update(frame(2,100.1),100.1,10.1)

    def test_gap_repeat_session_and_quality_failure_latch(self):
        for second in (frame(1, 100.2), frame(2, 100.7), frame(2, 100.2, 'b')):
            tracker = RgbdOdometry(mount())
            a, b = feature_pair(np.eye(4))
            with patch('real_world_test_example.rgbd_odometry.Features', side_effect=[a, b]):
                tracker.update(frame(), 100., 10.)
                with self.assertRaises(RgbdRejected): tracker.update(second, second['depth_stamp'], 10.2)
                with self.assertRaisesRegex(RgbdRejected, 'latched'): tracker.update(frame(3, 100.3), 100.3, 10.3)

    def test_camera_jump_rejected_without_can_fallback(self):
        delta = np.eye(4); delta[2, 3] = .2
        a, b = feature_pair(delta); tracker = RgbdOdometry(mount())
        with patch('real_world_test_example.rgbd_odometry.Features', side_effect=[a, b]):
            tracker.update(frame(), 100., 10.)
            with self.assertRaisesRegex(RgbdRejected, 'jump'): tracker.update(frame(2, 100.2), 100.2, 10.2)

    def test_progress_source_and_exposure_age_are_enforced(self):
        p = pose(); validate_pose(p, 100.49)
        p['receive_monotonic_s'] = 100.6  # New publication cannot refresh old exposure.
        with self.assertRaises(StopProbe): validate_pose(p, 100.51)
        for change in (dict(source='can'), dict(source='lidar'), dict(session_id='b')):
            with self.assertRaises(ValueError): relative_motion(pose(), dict(pose(), **change))
        self.assertEqual(relative_motion(pose(), pose(.1))['source'], 'rgbd')

    def test_rgbd_receiver_publishes_exposure_based_motion_and_camera_pose(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'pose.json'; a, b = pose(now=99.8), pose(.01, now=100., sequence=3)
            b['camera_world'][0][3] = .01
            path.write_text(json.dumps(dict(source='rgbd', state='tracking', session_id='a', history=[a, b])))
            receiver = EnvironmentReceiver(path)
            with patch('time.time', return_value=1100.1), patch('time.monotonic', return_value=100.1):
                sample = receiver.sample(1099.9)
                self.assertAlmostEqual(sample[1], .005)
                self.assertAlmostEqual(sample[4], .05)
                xyz, q = receiver.camera_at(1099.9)
                np.testing.assert_allclose(xyz, [.005, 0, 0], atol=1e-10)
                np.testing.assert_allclose(q, [0, 0, 0, 1])

    def test_depth_only_map_needs_no_scan_but_retains_unknown_and_obstacles(self):
        scene = RgbdFloor(initial_front=.6, initial_sides=.4)
        scene.update_depth(np.array([[.9, 0, 0.]]), 100.)
        scene.check(pose(), (30, 0), 100.1)
        self.assertIsNone(scene.scan_stamp)
        with self.assertRaises(StopProbe): scene.check(pose(1.5), (30, 0), 100.1)
        with self.assertRaises(StopProbe): scene.check(pose(), (30, 0), 100.51)
        scene.update_depth(np.array([[.3, 0, .05]]), 100.2)
        with self.assertRaisesRegex(StopProbe, 'Obstacle'): scene.check(pose(), (30, 0), 100.21)

    def test_unseeded_map_never_assumes_clear_floor(self):
        scene = RgbdFloor()
        scene.update_depth(np.array([[1., 0, 0.]]), 100.)
        with self.assertRaisesRegex(StopProbe, 'Unobserved'): scene.check(pose(), (0, 0), 100.1)

    def test_rgbd_metric_drives_full_approach_even_with_zero_wheel_increment(self):
        guard = ApproachGuard([.9, 0], pose(), (0, 0), 100.)
        x = 0.
        for i in range(2200):
            now = 100+(i+1)*.02
            command, result = guard.command(pose(x, now=now, sequence=i+3), (0, 0), now)
            if command == (0, 0): break
            x += command[0]/1000*.02
        else: self.fail('RGB-D goal not reached')
        self.assertEqual(result['source'], 'rgbd')
        self.assertLess(result['remaining_m'], .013)
        self.assertLess(now-100., 45)

    def test_extended_distance_is_explicit_bounded_and_completes_before_existing_deadline(self):
        with self.assertRaises(StopProbe): ApproachGuard([1.17, 0], pose(), (0, 0), 100.)
        for invalid in (0.9, 1.21, float('nan'), float('inf')):
            with self.assertRaises(StopProbe):
                ApproachGuard([1.17, 0], pose(), (0, 0), 100., max_distance=invalid)
            with self.assertRaises(ValueError): approach.distance_ceiling(invalid)
        guard = ApproachGuard([1.2, 0], pose(), (0, 0), 100., max_distance=1.2)
        x = 0.
        for i in range(2250):
            now = 100+(i+1)*.02
            command, result = guard.command(pose(x, now=now, sequence=i+3), (0, 0), now)
            if command == (0, 0): break
            self.assertLessEqual(command[0], 30)
            self.assertLessEqual(abs(command[1]), 60)
            x += command[0]/1000*.02
        else: self.fail('Extended RGB-D approach missed the unchanged 45 s deadline')
        self.assertEqual(result['source'], 'rgbd')
        self.assertLess(result['remaining_m'], .013)
        self.assertLess(now-100., 45)
        with self.assertRaises(StopProbe):
            guard.measure(pose(1.23, now=now), now)

    def test_extended_distance_retains_independent_command_wheel_and_time_limits(self):
        for kind in ('command', 'wheel', 'deadline'):
            guard = ApproachGuard([1.17, 0], pose(), (0, 0), 100., max_distance=1.2)
            wheels, now = (0, 0), 100.02
            if kind == 'command': guard.integral[0] = 1.301
            if kind == 'wheel': wheels = (1601, 0)
            if kind == 'deadline': guard.started = 55.
            with self.assertRaises(StopProbe): guard.command(pose(now=now), wheels, now)

    def test_runtime_rgbd_failure_sends_stop(self):
        class IO:
            cancelled = False
            def __init__(self):
                self.events = []
                self.feedback = SimpleNamespace(check=lambda *a, **k: None, wheels=lambda: (0, 0))
            def receive(self, *args): pass
            def send(self, ident, payload): self.events.append((ident, payload))
        hardware = IO(); now = time.monotonic()
        guard = ApproachGuard([.2, 0], pose(now=now), (0, 0), now)
        sensors = SimpleNamespace(pose=lambda: pose(now=time.monotonic()),
            check=lambda *args: (_ for _ in ()).throw(StopProbe('RGB-D stream lost')))
        def stop(io):
            io.send(0x111, bytes(8)); return dict(stationary_feedback_verified=True)
        with patch.object(approach.can, 'stop_and_check', side_effect=stop):
            result = execute_guard(hardware, sensors, guard)
        self.assertFalse(result['reached']); self.assertFalse(result['nonzero_command_sent'])
        self.assertEqual(hardware.events[-1], (0x111, bytes(8)))

    def test_offline_entry_never_starts_camera_can_or_laser(self):
        a, _ = feature_pair(np.eye(4))
        with (patch.object(approach, 'load_plan', return_value=dict(target='plant', reference_frame={})),
              patch.object(approach, 'Features', return_value=a),
              patch.object(approach, 'RgbdSensors') as sensors,
              patch.object(approach, 'ActionCanIO') as hardware,
              patch('sys.stdout', new_callable=io.StringIO)):
            self.assertEqual(approach.main(['--plan', 'unused']), 0)
            sensors.assert_not_called(); hardware.assert_not_called()

    def test_support_goal_uses_rgbd_surface_and_preserves_half_metre_standoff(self):
        f = dict(rgb=np.zeros((480, 640, 3), np.uint8), depth=np.full((480, 640), 1.85, np.float32),
            intrinsic=np.array([[450., 0, 320], [0, 450., 240], [0, 0, 1.]]), distortion=np.zeros(5))
        goal, plane, normal, audit = approach.support_goal(extrinsic(mount()), f, [0, -.2, 2.], np.zeros(2))
        np.testing.assert_allclose(goal, [.98625, 0.], atol=1e-6)
        self.assertAlmostEqual(float((plane-goal)@normal)-.21375, .5)
        self.assertGreater(audit['support_point_count'], 300)
        f['depth'][:] = 0
        with self.assertRaises(StopProbe): approach.support_goal(extrinsic(mount()), f, [0, -.2, 2.], np.zeros(2))

    def test_farther_support_requires_explicit_cap_and_still_preserves_standoff(self):
        f = dict(depth=np.full((480, 640), 2.03, np.float32),
            intrinsic=np.array([[450., 0, 320], [0, 450., 240], [0, 0, 1.]]), distortion=np.zeros(5))
        with self.assertRaises(StopProbe):
            approach.support_goal(extrinsic(mount()), f, [0, -.2, 2.2], np.zeros(2))
        goal, plane, normal, _ = approach.support_goal(extrinsic(mount()), f, [0, -.2, 2.2],
            np.zeros(2), max_forward_m=1.2)
        self.assertAlmostEqual(float(np.linalg.norm(goal)), 1.16625, places=6)
        self.assertAlmostEqual(float((plane-goal)@normal)-.21375, .5)
        f['depth'][:] = 2.2
        with self.assertRaises(StopProbe):
            approach.support_goal(extrinsic(mount()), f, [0, -.2, 2.3], np.zeros(2), max_forward_m=1.2)

    def test_review_bound_to_exact_rgbd_candidate_and_frozen_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); (root/'description-review').mkdir()
            f = dict(rgb=np.zeros((80, 100, 3), np.uint8))
            (root/'input.npz').write_bytes(b'fixture'); (root/'mount.json').write_text('{}')
            (root/'result.json').write_text(json.dumps(dict(target='plant', objects=[
                dict(box=[10, 10, 30, 30], optical_median_xyz_m=[0., 0., 2.])])) )
            images = evidence_images(f['rgb'], [10, 10, 30, 30])
            for i, im in enumerate(images): Image.fromarray(im).save(root/f'evidence-0-{i}.png')
            review = dict(decision='confirmed', target='plant', answer=dict(quality='adequate'),
                image_sha256s=[approach.evidence(root/f'evidence-0-{i}.png')['sha256'] for i in range(2)])
            (root/'description-review/result.json').write_text(json.dumps(review))
            with patch.object(approach, 'recorded_frame', return_value=f):
                approach.prepare_plan(root, root/'mount.json', root/'plan.json')
                self.assertEqual(approach.load_plan(root/'plan.json')['max_forward_m'], 1.)
                approach.prepare_plan(root, root/'mount.json', root/'extended.json', max_forward_m=1.2)
                self.assertEqual(approach.load_plan(root/'extended.json')['max_forward_m'], 1.2)
                extended = json.loads((root/'extended.json').read_text()); extended['max_forward_m'] = 1.3
                (root/'extended.json').write_text(json.dumps(extended))
                with self.assertRaises(ValueError): approach.load_plan(root/'extended.json')
                f['rgb'][10, 10] = 255
                with self.assertRaisesRegex(ValueError, 'image differs'): approach.load_plan(root/'plan.json')
                (root/'mount.json').write_text('{"changed":true}')
                with self.assertRaisesRegex(ValueError, 'Frozen'): approach.load_plan(root/'plan.json')

    def test_owned_worker_records_and_closes_camera_without_serial_dependency(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); calibration = root/'mount.json'
            calibration.write_text(json.dumps(dict(parent_frame='base_link', child_frame='camera_color_optical_frame',
                translation_m=[-.15, 0., .76], quaternion_xyzw=[-.5, .5, -.5, .5],
                diagnostic_only=True, source='synthetic fixture')))
            sensors = RgbdSensors(root, calibration, seconds=6)
            camera = SimpleNamespace(exited=False)
            camera.poll = lambda: 0 if camera.exited else None
            camera.send_signal = lambda sig: setattr(camera, 'exited', True)
            camera.wait = lambda **kw: 0
            rng = np.random.default_rng(11)
            rgb = rng.integers(0, 256, (240, 320, 3), dtype=np.uint8)
            index = 0
            def fetch(*args, **kwargs):
                nonlocal index
                index += 1; raw = io.BytesIO(); now = time.time()-.005
                yy = np.indices((240, 320))[0]
                depth = np.where(yy > 160, .76*250/np.maximum(1, yy-120), 2.).astype(np.float32)
                np.savez(raw, schema_version=2, clock_domain='global_time', session_id='fixture',
                    rgb=rgb, depth=depth, intrinsic=[250.,0,160,0,250.,120,0,0,1],
                    distortion=np.zeros(5), rgb_stamp=now, depth_stamp=now, frame_number=index)
                raw.seek(0); return raw
            with (patch('real_world_test_example.rgbd_sensors.subprocess.Popen', return_value=camera) as start,
                  patch('real_world_test_example.rgbd_sensors.socket.socket'),
                  patch('real_world_test_example.rgbd_sensors.urlopen', side_effect=fetch)):
                try:
                    sensors.start(); sensors.started -= 2.5
                    deadline = time.monotonic()+3
                    while len(sensors.history) < 4 and not sensors.error and time.monotonic() < deadline:
                        time.sleep(.05)
                    self.assertIsNone(sensors.error)
                    self.assertGreaterEqual(len(sensors.history), 4)
                    self.assertEqual(sensors.pose()['source'], 'rgbd')
                    published = sensors.pose()
                    self.assertGreaterEqual(published['publication_age_s'], 0.)
                    self.assertAlmostEqual(published['publish_monotonic_s']-published['exposure_monotonic_s'],
                        published['publication_age_s'])
                finally: result = sensors.close()
            self.assertEqual(start.call_count, 1)
            self.assertIn('real_world_test_example.rgbd_viewer', start.call_args.args[0])
            self.assertTrue(result['camera_closed'] and result['worker_closed'])
            self.assertGreater(result['publication_age_p95_s'], 0.)
            self.assertFalse(result['uses_lidar'])
            self.assertEqual(json.loads((root/'environment-pose.json').read_text())['state'], 'stopped')

    def test_target_alignment_keeps_can_queue_drained_and_never_sends_motion(self):
        calls = []
        hardware = SimpleNamespace(receive=lambda dt: (calls.append(time.monotonic()), time.sleep(dt)),
            feedback=SimpleNamespace(check=lambda *a, **kw: None))
        sensors = SimpleNamespace(snapshot=lambda: ({}, {}), pose=lambda: pose(now=time.monotonic()))
        def slow(*args): time.sleep(.16); return 'aligned'
        with patch.object(approach, 'anchor', side_effect=slow):
            self.assertEqual(approach.align_while_stationary({}, sensors, hardware, threading.Event(), None), 'aligned')
        self.assertGreaterEqual(len(calls), 5)
        self.assertLess(max(np.diff(calls)), .1)

    def test_observed_floor_corrects_vertical_bias_but_retains_low_obstacle(self):
        rng = np.random.default_rng(71)
        xy = rng.uniform([.7, -.6], [1.5, .6], (3000, 2))
        floor = np.c_[xy, -.045+.01*xy[:, 0]+rng.normal(0, .001, len(xy))]
        obstacle = np.c_[rng.uniform([.8, -.1], [1., .1], (400, 2)), np.full(400, .035)]
        normal, offset, audit = observed_ground(np.r_[floor, obstacle])
        self.assertLess(np.median(abs(floor@normal+offset)), .002)
        self.assertGreater(np.min(obstacle@normal+offset), .06)
        self.assertLess(audit['median_residual_m'], .002)
        scene = RgbdFloor(initial_front=.6, initial_sides=.4)
        points = np.r_[floor, obstacle]; points[:, 2] = points@normal+offset
        scene.update_depth(points, 100.)
        self.assertTrue(scene.cells(obstacle[:, :2]) & scene.obstacles)

    def test_floor_fit_rejects_table_wall_sparse_and_narrow_strip(self):
        rng = np.random.default_rng(72)
        xy = rng.uniform([-1, -1], [1, 1], (3000, 2))
        for cloud in (np.c_[xy, np.full(3000, .7)], np.c_[xy[:, 0], np.zeros(3000), xy[:, 1]],
                      np.c_[xy[:, 0], xy[:, 1]*.01, np.zeros(3000)], np.zeros((50, 3))):
            with self.assertRaises(StopProbe): observed_ground(cloud)


if __name__ == '__main__': unittest.main()
