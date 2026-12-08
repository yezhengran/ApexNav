"""Explicit planar lidar collision mode; synthetic scans, no devices."""
import math
import unittest
import numpy as np

from real_world_test_example.action_execution import LaserPlane, StopProbe


class LaserPlaneTests(unittest.TestCase):
    def setUp(self):
        self.angles = (np.arange(682)-340)*2*math.pi/1024
        self.ranges = np.full(682, 2.)
        self.valid = np.ones(682, bool)
        self.mount = dict(translation_m=[.15,0,.25],yaw_rad=0.)
        self.pose = dict(xy_m=[0.,0.],yaw_rad=0.,drive_axle_offset_m=[.13,0.])

    def scan(self, scene, stamp=100.):
        scene.update_scan(self.ranges,self.angles,self.valid,self.mount,self.pose,stamp)

    def test_free_laser_plane_operates_without_rgbd(self):
        scene=LaserPlane(initial_clearance=.4)
        self.scan(scene)
        self.assertIsNone(scene.frame_stamp)
        self.assertEqual(scene.check(self.pose,(30,0),100.1)['obstacle_cells'],0)
        with self.assertRaisesRegex(StopProbe,'stale'):scene.check(self.pose,(30,0),100.26)

    def test_actual_near_obstacle_overrides_operator_clearance(self):
        scene=LaserPlane(initial_clearance=.4)
        self.ranges[340]=.1
        self.scan(scene)
        with self.assertRaisesRegex(StopProbe,'Obstacle'):scene.check(self.pose,(30,0),100.)

    def test_invalid_and_occluded_forward_rays_do_not_clear_unknown(self):
        scene=LaserPlane(initial_clearance=.1)
        self.ranges[abs(self.angles)<.6]=0.
        self.valid[(self.angles>=.6)&(self.angles<.8)]=False
        self.scan(scene)
        self.assertNotIn((20,0),scene.free)
        moved=dict(self.pose,xy_m=[.8,0.])
        with self.assertRaises(StopProbe):scene.check(moved,(30,0),100.)

    def test_scan_loss_regression_and_unbounded_start_claim_rejected(self):
        for margin in (-.1,.401,float('nan')):
            with self.assertRaises(ValueError):LaserPlane(initial_clearance=margin)
        scene=LaserPlane();self.scan(scene)
        with self.assertRaises(ValueError):self.scan(scene)
        self.valid[:]=False
        with self.assertRaisesRegex(StopProbe,'Insufficient'):self.scan(LaserPlane())

    def test_retained_obstacle_not_erased_by_later_far_return(self):
        scene=LaserPlane(initial_clearance=.4)
        self.ranges[340]=.1;self.scan(scene)
        self.ranges[340]=2.;self.scan(scene,100.1)
        with self.assertRaisesRegex(StopProbe,'Obstacle'):scene.check(self.pose,(30,0),100.1)


if __name__=='__main__':unittest.main()
