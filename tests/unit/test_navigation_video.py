"""Verify synchronization and map axes without ROS, hardware, or fonts."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

from real_world_test_example.offline import navigation_video as video


class NavigationVideoTests(unittest.TestCase):
    def test_fav_title_keeps_target_and_round(self):
        replay = video.Replay.__new__(video.Replay)
        replay.root = Path('plant-run-016')
        with patch.object(video, 'label') as label:
            replay.background('盆栽')
        headings = [call.args[2] for call in label.call_args_list]
        self.assertEqual(headings[0], 'FAV')
        self.assertIn('盆栽', headings[1])
        self.assertIn('第 016 轮', headings)

    def test_never_display_a_future_map_or_pose(self):
        rows = [dict(stamp_ns=1), dict(stamp_ns=5)]
        stream = video.Stream(rows)
        self.assertIsNone(stream.at(0))
        self.assertIs(stream.at(4), rows[0])
        self.assertIs(stream.at(5), rows[1])
        with self.assertRaises(ValueError):
            video.Stream(reversed(rows))

    def test_plan_revision_between_control_samples_and_recovery(self):
        ctrl = dict(stamp_ns=100, route_id=8, command_mm_mrad_s=[30,0])
        plan = dict(stamp_ns=200, mode=1, id=9)
        self.assertTrue(video.active_route(plan,ctrl,200))
        self.assertFalse(video.active_route(plan,ctrl,199))
        self.assertFalse(video.active_route(dict(plan, id=7),ctrl,201))
        self.assertFalse(video.active_route(plan,ctrl,301_000_000))
        for mode in (0,2,3):
            self.assertFalse(video.active_route(dict(plan, mode=mode),ctrl,210))
        for reason in ('visual_recovery','blocked','waiting_for_fresh_pose','settling_hold'):
            paused = dict(ctrl, **{reason:True})
            self.assertFalse(video.active_route(plan, paused, 210))
        self.assertIn('恢复', video.status(dict(ctrl, visual_recovery=True),plan,210))

    def test_occupancy_aligned_to_world_and_session(self):
        grid = dict(grid=np.array([[0,-1],[100,0]],np.int8), origin_xy_m=[-1.,-1.],
                    resolution_m=1., frame_id='world', stamp_ns=700, map_load_time_ns=10)
        view = video.MapView(grid, [[0.,0.]])
        image = view.raster(grid,700)
        for xy, value in [((-.5,-.5),video.FREE), ((.5,-.5),video.UNKNOWN),
                          ((-.5,.5),video.OCCUPIED), ((.5,.5),video.FREE)]:
            self.assertEqual(image.getpixel(view.pixel(xy)),value)
        for update in [dict(map_load_time_ns=11),dict(stamp_ns=701),dict(frame_id='other'),
                       dict(grid=np.zeros((3,3))),dict(origin_xy_m=[1.,1.])]:
            with self.assertRaises(ValueError):
                view.raster({**grid,**update},700)

    def test_gap_and_invalid_depth_are_not_obstacles(self):
        data = dict(rgb=np.zeros((4,6,3),np.uint8),depth=np.zeros((4,6),np.float32))
        data['depth'][0,0] = np.nan
        _, depth = video.camera(data)
        self.assertIsNone(depth.getbbox())
        self.assertEqual(video.clock(59.98),'01:00.0')

    def test_refuse_to_clobber_prior_video(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'navigation.mp4'
            path.write_bytes(b'original')
            with self.assertRaises(FileExistsError):
                video.export(path.parent,path,'ffmpeg')
            self.assertEqual(path.read_bytes(), b'original')
