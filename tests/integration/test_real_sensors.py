"""Real sensor transport/fault tests with synthetic HTTP/CAN; no hardware/models."""
import io
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from std_msgs.msg import Empty, String
from rclpy.qos import qos_profile_sensor_data

ROOT = Path(__file__).resolve().parents[2]
CHILD = r'''
import sys, time
from real_world_test_example import environment_pose, sensor_node
delayed_visual = '--dynamic-depth' in sys.argv[5:]
class Receiver:
    def __init__(self, path):
        self.source='rgbd' if sys.argv[4]=='rgbd' else 'lidar'
        self.status=dict(session_id='first',localization_mode='rgbd_direct') if self.source=='rgbd' else {}
    def start(self):
        self.origin=time.time()
        if sys.argv[4]=='startup': raise RuntimeError('synthetic unavailable interface')
    def close(self): pass
    def camera_at(self, stamp):
        return [.05*(stamp-self.origin)-.15, .012, .78], [-.5,.5,-.5,.5]
    def sample(self, stamp=None):
        if delayed_visual:
            latest = time.time()-.18
            if '--visual-recovery' in sys.argv[5:]:
                elapsed = time.time()-self.origin
                self.status.update(source='rgbd', scan_profile='front150',
                                   adaptive_visual=True, visual_recovery=True)
                if 1.2 < elapsed < 1.5:
                    latest = time.time()-.45
                elif 1.5 <= elapsed < 1.9:
                    from real_world_test_example.action_execution import PoseTimingError
                    raise PoseTimingError(self.status, .65, .5)
            self.status['exposure_wall_s'] = latest
            self.history = [dict(exposure_wall_s=latest-.8), self.status]
            if stamp is not None and not latest-.8 <= stamp <= latest:
                raise LookupError('synthetic visual pose not ready')
            if stamp is None: stamp = latest
        if sys.argv[4].startswith('camera-only-laser'):
            elapsed=time.time()-self.origin
            if 1.2<elapsed<1.65 or (sys.argv[4]=='camera-only-laser-expired' and elapsed>1.2):
                from real_world_test_example.action_execution import PoseTimingError
                raise PoseTimingError(dict(source='lidar',scan_profile='front150',registration_profile='front150_navigation'),
                    .3+(elapsed-1.2 if sys.argv[4].endswith('expired') else 0.),.2)
        if sys.argv[4]=='can' and time.time()-self.origin>2:
            raise RuntimeError('synthetic CAN feedback lost')
        if sys.argv[4] in ('phase', 'phase-stall') and stamp is not None:
            # Every newly fetched exposure is ahead of the environmental
            # history. It becomes bracketed only when retained for a later
            # timer tick. A stale stream must still fail, not wait forever.
            if sys.argv[4]=='phase-stall' and time.time()-self.origin>2:
                raise LookupError('synthetic environmental history stalled')
            if stamp > time.time()-.12:
                raise LookupError('synthetic exposure ahead of laser history')
        stamp=time.time()-.005 if stamp is None else stamp
        return stamp, .05*(stamp-self.origin), 0., 0., .05, 0.
environment_pose.EnvironmentReceiver=Receiver
raise SystemExit(sensor_node.main(['--run','--calibration',sys.argv[1],
    '--environment-pose','synthetic-pose.json',
    '--allow-diagnostic-calibration','--camera-url',sys.argv[2],
    '--output',sys.argv[3],'--seconds','4']+(['--camera-only'] if sys.argv[4].startswith('camera-only') else [])
    +(['--publish-map-depth'] if sys.argv[4]=='camera-only-map' else [])
    +(['--direct-visual'] if sys.argv[4]=='rgbd' else []) + sys.argv[5:]))
'''


class TestRealSensors(unittest.TestCase):
    def check_stream(self, fault, *options):
        observed, stops = {'rgb': [], 'depth': [], 'map': [], 'pose': [], 'odom': []}, []
        statuses = []
        state = dict(count=0, started=None)
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args): pass
            def do_GET(self):
                if state['started'] is None: state['started']=time.monotonic()
                state['count'] += 1
                now = time.time()
                elapsed=time.monotonic()-state['started']
                gap = (fault=='camera-only-gap' and 1.2 < elapsed < 2.0) or (fault=='camera-only-expired' and elapsed > 1.2)
                exposure = now-1. if gap else now
                session = 'changed' if fault=='session' and time.monotonic()-state['started']>1.5 else 'first'
                depth = np.ones((24, 32), np.float32)
                depth[:3] = 0
                payload = io.BytesIO()
                np.savez(payload, schema_version=2, clock_domain='global_time', session_id=session,
                    rgb=np.zeros((24, 32, 3), np.uint8), depth=depth,
                    intrinsic=[20., 0., 16., 0., 20., 12., 0., 0., 1.], distortion=[0.]*5,
                    rgb_stamp=exposure-.06, depth_stamp=exposure-.04, frame_number=state['count'])
                self.send_response(200); self.end_headers(); self.wfile.write(payload.getvalue())
        server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        worker = threading.Thread(target=server.serve_forever, daemon=True); worker.start()
        self.addCleanup(server.server_close); self.addCleanup(server.shutdown)
        with tempfile.TemporaryDirectory(prefix='apexnav-sensors-') as tmp:
            root = Path(tmp)
            mount = root/'mount.json'
            mount.write_text(json.dumps(dict(parent_frame='base_link', child_frame='camera_color_optical_frame',
                translation_m=[-.15, 0., .76], quaternion_xyzw=[-.5, .5, -.5, .5],
                diagnostic_only=True, source='synthetic integration fixture')))
            with (root/'child.log').open('w+') as log:
                rclpy.init()
                node = rclpy.create_node('test_receive_only_sensors')
                for name, typ, topic in [
                    ('rgb', Image, '/camera/camera/color/image_raw'),
                    ('depth', Image, '/camera/camera/aligned_depth_to_color/image_raw'),
                    ('map', Image, '/real_world/normalized_depth'),
                    ('pose', Odometry, '/real_world/sensor_pose'),
                    ('odom', Odometry, '/localization/odom')]:
                    node.create_subscription(typ, topic, observed[name].append, qos_profile_sensor_data)
                node.create_subscription(Empty, '/traj_server/stop', stops.append, 10)
                node.create_subscription(String, '/real_world/localization_status',
                    lambda msg: statuses.append(json.loads(msg.data)), 10)
                child = subprocess.Popen([sys.executable, '-c', CHILD, str(mount),
                    f'http://127.0.0.1:{server.server_port}/snapshot.npz', str(root/'run'), fault, *options],
                    cwd=ROOT, stdout=log, stderr=subprocess.STDOUT)
                motion_topics = set()
                try:
                    deadline = time.monotonic()+12
                    while child.poll() is None and time.monotonic()<deadline:
                        rclpy.spin_once(node, timeout_sec=.02)
                        for topic, types in node.get_topic_names_and_types():
                            if any('Twist' in typ or 'PolynomialTrajectory' in typ for typ in types):
                                if node.count_publishers(topic): motion_topics.add(topic)
                    self.assertIsNotNone(child.poll(), 'Sensor process did not exit within its bound')
                    drain = time.monotonic()+.2
                    while time.monotonic()<drain: rclpy.spin_once(node, timeout_sec=.02)
                    summary = json.loads((root/'run/summary.json').read_text())
                    log.seek(0); detail = log.read()[-4000:]
                    self.assertEqual(child.returncode, 0 if fault in ('none', 'phase', 'rgbd','camera-only','camera-only-gap','camera-only-laser','camera-only-map') else 1, detail)
                    self.assertFalse(summary['starts_motion'])
                    self.assertFalse(motion_topics)
                    if fault=='startup':
                        self.assertIn('synthetic unavailable interface', summary['error'])
                        self.assertEqual(summary['frames'], 0)
                        return
                    self.assertGreater(summary['frames'], 5, detail)
                    self.assertTrue(stops, detail)
                    if fault.startswith('camera-only'):
                        if fault=='camera-only-expired':
                            self.assertIn('RGB-D timing rejected',summary['error'])
                        elif fault=='camera-only-laser-expired':self.assertIn('expired',summary['error'])
                        else:
                            self.assertIsNone(summary['error'])
                        if fault in ('camera-only-gap','camera-only-expired'):
                            gaps=json.loads((root/'run/camera-gaps.json').read_text())
                            self.assertTrue(gaps)
                            self.assertGreater(gaps[0]['rgb_age_s'],.5)
                        if fault in ('camera-only-gap','camera-only-laser'):
                            records=json.loads((root/'run/frames.json').read_text())
                            self.assertGreater(records[-1]['stamp']-records[0]['stamp'],3.)
                            self.assertLess(max(r['camera_age_s'] for r in records),.5)
                        self.assertGreater(len(observed['rgb']),3);self.assertGreater(len(observed['depth']),3)
                        self.assertFalse(statuses)
                        self.assertFalse(observed['odom'])
                        self.assertEqual(summary['odometry_samples'],0)
                        if fault!='camera-only-map':
                            for name in ('map','pose'):self.assertFalse(observed[name],name)
                            return
                    if fault in ('none', 'phase', 'rgbd', 'camera-only-map'): self.assertIsNone(summary['error'])
                    elif fault=='session': self.assertIn('Camera session changed', summary['error'])
                    elif fault=='phase-stall':
                        self.assertIn('expired while waiting for pose', summary['error'])
                    else: self.assertIn('synthetic CAN feedback lost', summary['error'])
                    def ns(msg): return msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
                    messages = {k: {ns(m): m for m in v} for k, v in observed.items()}
                    common = messages['depth'].keys() & messages['map'].keys() & messages['pose'].keys()
                    self.assertGreater(len(common), 3, detail)
                    stamp = max(common)
                    depth_msg, mapped, pose = (messages[k][stamp] for k in ('depth', 'map', 'pose'))
                    self.assertEqual((depth_msg.encoding, mapped.encoding), ('32FC1', '16UC1'))
                    data = np.frombuffer(mapped.data, '<u2').reshape(24, 32)
                    self.assertTrue((data[:3]==0).all())
                    self.assertTrue((data[3:]==round(65535/4.99)).all())
                    self.assertEqual(pose.header.frame_id, 'world')
                    self.assertEqual(pose.child_frame_id, 'camera_color_optical_frame')
                    planar='--planar-depth' in options
                    self.assertEqual(summary['planar_depth'],planar)
                    self.assertAlmostEqual(pose.pose.pose.position.z, .78 if fault=='rgbd' and not planar else .76)
                    if fault=='rgbd':
                        self.assertAlmostEqual(pose.pose.pose.position.y, 0. if planar else .012)
                        tracked = [s for s in statuses if s['state']=='tracking']
                        self.assertTrue(tracked)
                        self.assertTrue(all(s['source']=='rgbd' and s['time_is_synchronized'] for s in tracked))
                    self.assertTrue(all(min(abs(t-r) for r in messages['rgb'])>10_000_000
                                        for t in common))  # Depth keeps its own acquisition timestamp.
                    records = json.loads((root/'run/frames.json').read_text())
                    if '--dynamic-depth' in options:
                        if '--visual-recovery' in options:
                            self.assertEqual(summary['rgbd_interval_ms'], 200)
                            self.assertEqual(summary['odometry_holds'], 1)
                            self.assertLess(summary['max_odom_age_s'], .4)
                            self.assertTrue(10 <= len(records) <= 20, len(records))
                            self.assertGreater(records[-1]['stamp']-records[0]['stamp'], 3.)
                        else:
                            self.assertGreater(len(records), 24)  # serial waiting yields ~13 in 4 s
                        self.assertTrue(all(a['frame_number']<b['frame_number'] for a,b in zip(records,records[1:])))
                        self.assertTrue(all(.18 <= r['camera_age_s'] <= .5 for r in records))
                    self.assertTrue(all(abs((r['depth_base_xy_yaw'][0]-r['base_xy_yaw'][0])-.001)<1e-6
                                        for r in records))
                finally:
                    if child.poll() is None: child.terminate()
                    try: child.wait(timeout=5)
                    except subprocess.TimeoutExpired: child.kill(); child.wait()
                    node.destroy_node(); rclpy.shutdown()

    def test_stream_uses_depth_pose_at_depth_time_without_motion(self): self.check_stream('none')
    def test_camera_restart_stops_stream_and_emits_stop(self): self.check_stream('session')
    def test_can_loss_stops_stream_and_emits_stop(self): self.check_stream('can')
    def test_startup_failure_is_recorded_without_fake_frames(self): self.check_stream('startup')
    def test_exposure_ahead_of_laser_waits_without_replacing_pending_frame(self): self.check_stream('phase')
    def test_pending_frame_expiry_stops_stream(self): self.check_stream('phase-stall')
    def test_rgbd_source_and_observed_camera_pose_reach_ros(self): self.check_stream('rgbd')
    def test_delayed_visual_poses_keep_the_map_streaming(self): self.check_stream('rgbd','--dynamic-depth')
    def test_flat_room_projection_uses_the_fixed_mount(self):
        self.check_stream('rgbd','--dynamic-depth','--planar-depth')
    def test_sampled_map_and_pose_resume_after_expiry(self):
        self.check_stream('rgbd','--dynamic-depth','--visual-recovery','--rgbd-interval-ms','200')
    def test_camera_only_transient_stale_pair_is_dropped_then_resumes(self): self.check_stream('camera-only-gap')
    def test_camera_only_persistent_gap_still_stops(self): self.check_stream('camera-only-expired')
    def test_camera_only_has_no_occupancy_odometry_or_localization_publisher(self): self.check_stream('camera-only')
    def test_camera_map_publishes_depth_and_pose_but_no_odometry(self): self.check_stream('camera-only-map')
    def test_camera_only_laser_delay_skips_old_projection_then_resumes(self):self.check_stream('camera-only-laser')
    def test_camera_only_laser_loss_still_stops(self):self.check_stream('camera-only-laser-expired')


if __name__=='__main__': unittest.main()
