"""Camera-free checks of preview freshness, snapshot pairing and local access."""
import io
import json
import threading
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import numpy as np
from PIL import Image
from http.server import ThreadingHTTPServer
from real_world_test_example.rgbd_viewer import Frames, handler


class TestRgbdViewer(unittest.TestCase):
    def setUp(self):
        self.frames = Frames()
        rgb = np.full((480, 640, 3), 73, dtype=np.uint8)
        encoded = io.BytesIO()
        Image.fromarray(rgb).save(encoded, format='JPEG')
        self.frames.latest = dict(rgb=rgb, depth=np.full((480, 640), 1.25, np.float32),
            stamp=time.monotonic(), wall_stamp=1234.5, frame_number=17,
            rgb_stamp=1234.45, depth_stamp=1234.47, clock_domain='global_time',
            intrinsic=[600., 0., 320., 0., 600., 240., 0., 0., 1.], distortion=[0.]*5,
            jpeg=encoded.getvalue(), fps=10., valid_fraction=1.)
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), None)
        self.port = self.server.server_address[1]
        self.server.RequestHandlerClass = handler(self.frames, 'test-token', self.port,
                                                   '<img src=x onerror=alert(1)>')
        self.worker = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.worker.start()
        self.addCleanup(self.close)

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.worker.join(timeout=2)

    def get(self, path, **kwargs):
        with urlopen(Request(f'http://127.0.0.1:{self.port}{path}', **kwargs), timeout=2) as reply:
            return reply.read()

    def rejected(self, code, path, **kwargs):
        with self.assertRaises(HTTPError) as context:
            self.get(path, **kwargs)
        self.assertEqual(context.exception.code, code)
        context.exception.close()

    def test_next_snapshot_waits_for_new_pair_and_preserves_timestamps(self):
        original = self.frames.latest
        next_pair = dict(original, frame_number=20, rgb_stamp=1234.55, depth_stamp=1234.57)
        timer = threading.Timer(.03, self.frames.publish, args=(next_pair,))
        timer.start()
        try:
            raw = self.get('/snapshot.npz', headers={'X-After-Frame':'17'})
        finally:
            timer.join()
        with np.load(io.BytesIO(raw)) as saved:
            self.assertEqual(int(saved['frame_number']),20)
            self.assertEqual(float(saved['depth_stamp']),1234.57)
        # No new pair: the caller can identify the repeat and discard it.
        with np.load(io.BytesIO(self.get('/snapshot.npz', headers={'X-After-Frame':'20'}))) as stale:
            self.assertEqual(int(stale['frame_number']),20)
            self.assertEqual(float(stale['rgb_stamp']),1234.55)

    def test_preview_is_rendered_only_on_demand(self):
        self.frames.latest.pop('jpeg')
        with patch('real_world_test_example.rgbd_viewer.depth_colors', side_effect=AssertionError):
            self.get('/snapshot.npz')
        with Image.open(io.BytesIO(self.get('/frame.jpg'))) as frame:
            self.assertEqual(frame.size, (1280,480))

    def test_snapshot_preserves_paired_arrays_and_metadata(self):
        with np.load(io.BytesIO(self.get('/snapshot.npz')), allow_pickle=False) as saved:
            np.testing.assert_array_equal(saved['rgb'], self.frames.latest['rgb'])
            np.testing.assert_array_equal(saved['depth'], self.frames.latest['depth'])
            self.assertEqual(int(saved['frame_number']), 17)
            self.assertEqual(float(saved['stamp']), 1234.5)
            self.assertEqual(int(saved['schema_version']), 2)
            self.assertEqual(str(saved['session_id']), self.frames.session_id)
            self.assertEqual(str(saved['clock_domain']), 'global_time')
            self.assertEqual(float(saved['rgb_stamp']), 1234.45)
            self.assertEqual(float(saved['depth_stamp']), 1234.47)
        status = json.loads(self.get('/status?x=0&y=479'))
        self.assertEqual(status['depth_m'], 1.25)
        self.assertLess(status['frame_age_s'], 1.)

    def test_stale_frame_is_not_delivered_as_live_image_or_snapshot(self):
        self.frames.latest['stamp'] = time.monotonic()-2
        for path in ('/frame.jpg', '/snapshot.npz'):
            self.rejected(503, path)
        self.assertGreater(json.loads(self.get('/status'))['frame_age_s'], 1.)

    def test_capture_error_blocks_even_recent_frames(self):
        self.frames.error = 'Disconnected'
        self.rejected(503, '/frame.jpg')
        self.rejected(503, '/snapshot.npz')
        self.assertEqual(json.loads(self.get('/status'))['error'], 'Disconnected')

    def test_invalid_host_pixels_and_stop_token_are_rejected(self):
        self.rejected(403, '/snapshot.npz', headers={'Host': 'other.example'})
        for query in ('x=-1', 'y=480', 'x=NaN'):
            self.rejected(400, '/status?'+query)
        self.rejected(403, '/stop', method='POST')
        self.assertFalse(self.frames.stop.is_set())
        self.get('/stop', method='POST', headers={'X-Preview-Token': 'test-token'})
        # The handler sets the event just after writing the HTTP response.
        self.assertTrue(self.frames.stop.wait(.5))

    def test_target_label_is_escaped(self):
        page = self.get('/').decode()
        self.assertIn('&lt;img src=x onerror=alert(1)&gt;', page)
        self.assertNotIn('<img src=x onerror=alert(1)>', page)

    def test_missing_camera_driver_reports_error(self):
        with patch.dict('sys.modules', {'pyrealsense2': None}):
            self.frames.capture()
        self.assertIn('ModuleNotFoundError', self.frames.error)


if __name__ == '__main__':
    unittest.main()
