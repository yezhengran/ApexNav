"""Actual C driver + pipe + worker + tracking, using PTY only (no CAN/camera)."""
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from real_world_test_example import probe_sensors as sensors
from tests.integration import test_urg_capture as driver_test


def room_ranges():
    ranges = []
    for index in range(682):
        angle = (-340+index)*2*math.pi/1024
        c, s = math.cos(angle), math.sin(angle)
        candidates = [(2.5 if c > 0 else -1.)/c] if abs(c) > 1e-8 else []
        if abs(s) > 1e-8: candidates.append((1.8 if s > 0 else -1.5)/s)
        ranges.append(round(min(candidates)*1000))
    return ranges


class TestProbeSensorPipeline(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        driver_test.TestUrgCapture.setUpClass()

    @classmethod
    def tearDownClass(cls):
        driver_test.TestUrgCapture.tearDownClass()

    def run_pipeline(self, ranges, *, revolution=False, scan_profile='full'):
        emulator = driver_test.Emulator(ranges_mm=ranges, interval_s=.1)
        binary = driver_test.TestUrgCapture.binary
        binary.with_suffix('.json').write_text(json.dumps(dict(
            source_sha256=hashlib.sha256(sensors.URG_SOURCE.read_bytes()).hexdigest(),
            binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest())))
        try:
            with (tempfile.TemporaryDirectory() as directory,
                  patch.object(sensors, 'URG_BINARY', binary),
                  patch.object(sensors, 'URG_REVOLUTION_BINARY', binary),
                  patch.object(sensors, 'URG_SHA256', hashlib.sha256(binary.read_bytes()).hexdigest()),
                  patch.dict(os.environ, {'URG_TEST_DEVICE': emulator.path})):
                session = sensors.ProbeSensors(Path(directory), resolve_small_cycles=True,
                                                allow_resolution_fallback=True,
                                                revolution=revolution, close_revolution=False,
                                                max_keyframe_scans=10 if revolution else 0, scan_profile=scan_profile)
                try:
                    session.start_laser()
                finally:
                    result = session.close()
                self.assertFalse(session.laser_worker.is_alive())
                self.assertEqual(session.laser.returncode, 0)
                self.assertTrue(result['laser_summary']['sensor_idle'])
                self.assertTrue(result['resolve_small_cycles'])
                self.assertTrue(result['allow_resolution_fallback'])
                command=b'MD0044072501000' if revolution else b'MD0044072501050'
                self.assertEqual(emulator.commands.count(command), 1)
                self.assertIsNone(emulator.error)
                if scan_profile == 'front150':
                    packet=json.loads((Path(directory)/'laser-scan.json').read_text())
                    self.assertTrue((Path(directory)/'laser-scan.json').is_symlink())
                    self.assertEqual(packet,json.loads((Path(directory)/'environment-pose.json').read_text()))
                    self.assertEqual(packet['scan']['index'],packet['history'][-1]['sequence'])
                    self.assertEqual(packet['scan_profile'],'front150')
                    self.assertEqual(packet['pose']['source'],'lidar')
                    self.assertEqual(packet['pose']['coordinate_frame'],'world')
                return result, session.poses
        finally:
            emulator.close()

    def test_finite_live_pipeline_tracks_room_and_verifies_shutdown(self):
        result, poses = self.run_pipeline(room_ranges())
        self.assertEqual(result['errors'], [], result)
        self.assertEqual(len(poses), 50)
        self.assertLess(max(p['receipt_to_result_seconds'] for p in poses), .20)
        self.assertLess(max(math.hypot(*p['xy_m']) for p in poses), 1e-6)
        # Camera was deliberately not launched; whole-session success is false.
        self.assertFalse(result['completed'])

    def test_unobservable_scene_drains_same_capture_without_restoring_pose(self):
        result, poses = self.run_pipeline([1000]*682)
        self.assertTrue(any('Degenerate' in error for error in result['errors']))
        self.assertEqual(len(poses), 1)
        self.assertFalse(result['completed'])

    def test_front150_finite_driver_and_base_pose_without_camera(self):
        result, poses = self.run_pipeline(room_ranges(), scan_profile='front150')
        self.assertEqual(result['errors'], [], result)
        self.assertEqual(len(poses), 50)
        self.assertTrue(all(p['scan_profile']=='front150' for p in poses))
        self.assertLess(max(p['receipt_to_result_seconds'] for p in poses), .20)

    def test_default_revolution_build_tracks_all_600_scans_and_stops(self):
        result, poses = self.run_pipeline(room_ranges(), revolution=True)
        self.assertEqual(result['errors'], [], result)
        self.assertEqual(len(poses), 600)
        self.assertEqual(result['laser_summary']['scans'], 600)
        self.assertEqual(result['max_keyframe_scans'], 10)
        self.assertEqual(poses[-1]['keyframe_index'], 590)
        self.assertLess(max(p['receipt_to_result_seconds'] for p in poses), .20)


if __name__ == '__main__': unittest.main()
