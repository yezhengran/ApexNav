import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np
from PIL import Image

from real_world_test_example.recording_export import frame_index, timeline
from real_world_test_example.map_archive import MapArchive, grid_from_message


def message():
    return NS(header=NS(frame_id='world',stamp=NS(sec=123,nanosec=456)),
        info=NS(width=3,height=2,resolution=.05,map_load_time=NS(sec=120,nanosec=0),
            origin=NS(position=NS(x=-1.,y=-2.,z=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.))),
        data=[-1,0,100,100,-1,0])


class MapRecordingTests(unittest.TestCase):
    def test_round_trip_orientation_origin_and_interrupted_prefix(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'map'; recorder=MapArchive(path)
            recorder.add_grid('occupancy',message())
            recorder.add_grid('occupancy',message())
            report=recorder.close('cancelled')
            self.assertFalse(report['completed']);self.assertEqual(report['snapshots'],1)
            with np.load(path/'occupancy.npz',allow_pickle=False) as f:
                np.testing.assert_array_equal(f['grid'],[[-1,0,100],[100,-1,0]])
                np.testing.assert_allclose(f['origin_xy_m'],[-1,-2])
                self.assertAlmostEqual(float(f['resolution_m']),.05)
                self.assertEqual(int(f['stamp_ns']),123000000456)
            np.testing.assert_array_equal(np.array(Image.open(path/'occupancy.pgm')),
                [[0,205,254],[205,254,0]])
            text=(path/'occupancy.yaml').read_text()
            self.assertIn('image: occupancy.pgm',text)
            self.assertIn('origin: [-1, -2, 0.0]',text)
            self.assertTrue((path/'snapshots/occupancy-123000000456.npz').exists())

    def test_refuse_overwrite(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(FileExistsError): MapArchive(Path(tmp))

    def test_invalid_map_not_silently_changed(self):
        for edit in (lambda m:setattr(m,'data',[0]),lambda m:setattr(m,'data',[0]*5+[.1]),
                     lambda m:setattr(m.info.origin.orientation,'z',.1),
                     lambda m:setattr(m.info,'resolution',float('nan'))):
            m=message();edit(m)
            with self.assertRaises(ValueError):grid_from_message(m)

    def test_mixed_coordinate_frames_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder=MapArchive(Path(tmp)/'maps');recorder.add_grid('occupancy',message())
            m=message();m.header.frame_id='other';m.header.stamp.sec+=1
            with self.assertRaises(ValueError):recorder.add_grid('occupancy',m)
            recorder.close()

    def test_no_map_is_not_success(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertFalse(MapArchive(Path(tmp)/'empty').close()['completed'])

    def test_mapper_restart_rejected_in_same_world_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder=MapArchive(Path(tmp)/'maps');recorder.add_grid('occupancy',message())
            m=message();m.info.map_load_time.sec+=1;m.header.stamp.sec+=1
            with self.assertRaisesRegex(ValueError,'restarted'):recorder.add_grid('occupancy',m)
            recorder.close()


class VideoRecordingTests(unittest.TestCase):
    def test_realtime_timeline_gap_visible(self):
        t,i=timeline([100.,100.2,101.6])
        self.assertAlmostEqual(t[-1],1.6)
        self.assertEqual(i[-1],2)
        self.assertEqual(i[5],-1)  # Never hide a long capture gap by holding a frame.

    def test_bad_time_rejected(self):
        for stamps in ([],[1,1],[2,1],[1,float('nan')],[1,2000]):
            with self.assertRaises(ValueError):timeline(stamps)

    def fixture(self,path,stamp=100.,session='session'):
        np.savez(path,rgb=np.zeros((4,6,3),np.uint8),depth=np.ones((4,6),np.float32),
            intrinsic=np.eye(3),rgb_stamp=stamp,depth_stamp=stamp-.01,
            session_id=session,frame_number=int(stamp*10))

    def test_original_raw_depth_and_hash_preserved(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'frames').mkdir();self.fixture(root/'frames/0000.npz')
            rows,shape,session=frame_index(root)
            self.assertEqual(shape,(4,6,3));self.assertEqual(session,'session')
            self.assertEqual(len(rows[0]['sha256']),64)
            with np.load(root/rows[0]['file']) as f: self.assertEqual(float(f['depth'][0,0]),1.)

    def test_mixed_camera_sessions_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);(root/'frames').mkdir();self.fixture(root/'frames/0000.npz')
            self.fixture(root/'frames/0001.npz',100.2,'different')
            with self.assertRaises(ValueError):frame_index(root)


if __name__=='__main__':unittest.main()
