"""Comfort versus hard envelope, using the actual installed side extents."""
import threading
import unittest
from unittest.mock import patch
from real_world_test_example.action_execution import LaserPlane, CollisionBlocked, StopProbe
from real_world_test_example.action_sensors import ActionSensors


class ContinuousClearanceTests(unittest.TestCase):
    def fixture(self):
        sensors=object.__new__(ActionSensors)
        sensors.selection_hold=False
        sensors.lock=threading.Lock();sensors.error=None
        sensors.collision_source='lidar-plane';sensors.scan_profile='front150'
        sensors.continuous_padding=.04
        sensors.scene=LaserPlane(padding=.08,left_extent=.435,right_extent=.365)
        sensors.scene.scan_stamp=100.
        sensors.scene.free={(x,y) for x in range(-30,31) for y in range(-30,31)}
        return sensors,dict(xy_m=[0.,0.],yaw_rad=0.)

    def test_selection_wait_forces_zero_even_on_an_open_path(self):
        s,p=self.fixture()
        with patch('real_world_test_example.action_sensors.time.time',return_value=100.1):
            self.assertEqual(s.checked_continuous_command(p,(20,0)),(20,0))
            s.selection_hold=True
            self.assertEqual(s.checked_continuous_command(p,(20,0)),(0,0))
            s.selection_hold=False
            self.assertEqual(s.checked_continuous_command(dict(p,selection_hold=True),(0,50)),(0,0))

    def test_comfort_band_slows_but_does_not_erase_obstacle(self):
        s,p=self.fixture();s.scene.obstacles={(0,10)}
        with patch('real_world_test_example.action_sensors.time.time',return_value=100.1):
            self.assertEqual(s.checked_continuous_command(p,(20,0)),(15,0))
        self.assertEqual(s.scene.obstacles,{(0,10)})
        self.assertEqual(s.scene.padding,.08)

    def test_actual_body_and_mounting_margin_still_block_motion(self):
        for cell in ((0,8),(0,9),(4,0)):
            s,p=self.fixture();s.scene.obstacles={cell}
            with self.subTest(cell=cell),patch('real_world_test_example.action_sensors.time.time',return_value=100.1):
                with self.assertRaises(CollisionBlocked):s.checked_continuous_command(p,(20,0))

    def test_unknown_and_stale_are_not_free_space(self):
        s,p=self.fixture();s.scene.free=set()
        with patch('real_world_test_example.action_sensors.time.time',return_value=100.1):
            with self.assertRaises(CollisionBlocked):s.checked_continuous_command(p,(20,0))
        with patch('real_world_test_example.action_sensors.time.time',return_value=100.3):
            with self.assertRaises(StopProbe) as got:s.checked_continuous_command(p,(20,0))
            self.assertNotIsInstance(got.exception,CollisionBlocked)

    def test_two_cm_margin_only_releases_extra_band_at_reduced_speed(self):
        s,p=self.fixture();p['xy_m'][1]=.03;s.scene.obstacles={(0,10)}
        with patch('real_world_test_example.action_sensors.time.time',return_value=100.1):
            with self.assertRaises(CollisionBlocked):s.checked_continuous_command(p,(30,0))
            s.continuous_padding=.02
            self.assertEqual(s.checked_continuous_command(p,(30,0)),(15,0))
            self.assertEqual(s.scene.obstacles,{(0,10)})
            for cell in ((0,9),(0,8),(4,0)):
                s.scene.obstacles={cell}
                with self.subTest(cell=cell),self.assertRaises(CollisionBlocked):
                    s.checked_continuous_command(p,(30,0))
            s.scene.obstacles=set();s.scene.free=set()
            with self.assertRaises(CollisionBlocked):s.checked_continuous_command(p,(30,0))
