"""Exercise the real trajectory server with synthetic odometry; no CAN driver."""
from contextlib import contextmanager
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest

import rclpy
from rclpy.duration import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Empty, Float32
from trajectory_manager.msg import PolyTraj

ROOT = Path(__file__).resolve().parents[2]


class TestPhysicalTrajectoryStop(unittest.TestCase):
    @contextmanager
    def server(self, physical=True, init=False):
        with tempfile.TemporaryDirectory(prefix='apexnav-traj-stop-') as tmp:
            with (Path(tmp)/'server.log').open('w+') as log:
                command = ['ros2', 'run', 'trajectory_manager', 'traj_server', '--ros-args',
                    '--params-file', str(ROOT/'src/planner/trajectory_manager/config/control_param.yaml'),
                    '-p', f'physical_mode:={str(physical).lower()}', '-p', f'need_init:={str(init).lower()}',
                    '-p', 'max_correction_vel:=0.03', '-p', 'max_correction_omega:=0.1',
                    '-p', 'odom_timeout_s:=0.15', '-p', 'rotation_timeout_s:=1.5',
                    '-r', 'odometry:=/test/stop/odom', '-r', 'cmd_vel:=/test/stop/velocity',
                    '-r', 'trajectory:=/test/stop/trajectory']
                child = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                rclpy.init(); node = rclpy.create_node('test_physical_stop')
                self.node, self.child, self.commands, self.log = node, child, [], log
                self.odom_pub = node.create_publisher(Odometry, '/test/stop/odom', 10)
                self.angle_pub = node.create_publisher(Float32, '/traj_server/target_angle', 10)
                self.stop_pub = node.create_publisher(Empty, '/traj_server/stop', 10)
                self.traj_pub = node.create_publisher(PolyTraj, '/test/stop/trajectory', 10)
                node.create_subscription(Twist, '/test/stop/velocity',
                    lambda msg: self.commands.append((time.monotonic(), msg.linear.x, msg.angular.z)), 10)
                try:
                    if not physical or not init:
                        deadline = time.monotonic()+8
                        while not self.odom_pub.get_subscription_count() and time.monotonic()<deadline:
                            if child.poll() is not None:
                                log.seek(0); self.fail(log.read()[-4000:])
                            rclpy.spin_once(node, timeout_sec=.03)
                        self.assertTrue(self.odom_pub.get_subscription_count())
                    yield
                finally:
                    node.destroy_node(); rclpy.shutdown()
                    if child.poll() is None: os_signal(child.pid, signal.SIGINT)
                    try: child.wait(timeout=8)
                    except subprocess.TimeoutExpired: os_signal(child.pid, signal.SIGKILL); child.wait()

    def pump(self, duration, odom=True, stale=False):
        deadline = time.monotonic()+duration
        next_odom = 0.
        while time.monotonic()<deadline:
            self.assertIsNone(self.child.poll(), 'trajectory server unexpectedly exited')
            if odom and time.monotonic()>=next_odom:
                next_odom = time.monotonic()+.02
                msg = Odometry()
                msg.header.frame_id, msg.child_frame_id = 'world', 'base_link'
                msg.header.stamp = (self.node.get_clock().now()-Duration(seconds=1 if stale else .005)).to_msg()
                msg.pose.pose.orientation.w = 1.
                self.odom_pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=.02)

    def start_rotation(self):
        self.pump(.3)
        self.angle_pub.publish(Float32(data=.5))
        self.pump(.3)
        self.log.flush(); self.log.seek(0)
        self.assertTrue(any(abs(w)>.01 for _, v, w in self.commands), self.log.read()[-4000:])
        self.assertTrue(all(abs(w)<=.100001 and abs(v)<=.030001 for _, v, w in self.commands))

    def assert_stays_stopped(self, since):
        recent = [(v,w) for t,v,w in self.commands if t>since+.1]
        self.assertTrue(recent, 'No stop output observed')
        self.assertTrue(all(v==0 and w==0 for v,w in recent), recent)

    def test_stop_before_any_trajectory_is_valid_and_latches(self):
        with self.server():
            self.stop_pub.publish(Empty()); self.pump(.2)
            now = time.monotonic(); self.angle_pub.publish(Float32(data=.5)); self.pump(.4)
            self.assert_stays_stopped(now)

    def test_stop_cancels_rotation_and_rejects_delayed_new_command(self):
        with self.server():
            self.start_rotation()
            self.stop_pub.publish(Empty()); self.pump(.2)
            now = time.monotonic(); self.angle_pub.publish(Float32(data=.7)); self.pump(.4)
            self.assert_stays_stopped(now)

    def test_odom_loss_latches_even_after_feedback_returns(self):
        with self.server():
            self.start_rotation(); self.pump(.4, odom=False)
            now = time.monotonic(); self.pump(.2)
            self.angle_pub.publish(Float32(data=.6)); self.pump(.3)
            self.assert_stays_stopped(now)

    def test_repeated_old_odometry_cannot_keep_rotation_alive(self):
        with self.server():
            self.start_rotation(); now=time.monotonic(); self.pump(.4, stale=True)
            self.assert_stays_stopped(now)

    def test_nonfinite_rotation_and_malformed_trajectory_stop(self):
        for kind in ('angle', 'trajectory'):
            with self.subTest(kind=kind), self.server():
                self.start_rotation(); now=time.monotonic()
                if kind=='angle': self.angle_pub.publish(Float32(data=float('nan')))
                else:
                    self.traj_pub.publish(PolyTraj(order=7, duration=[1.], coef_x=[0.]*8,
                        coef_y=[0.], coef_z=[0.]*8))
                self.pump(.4); self.assert_stays_stopped(now)

    def test_physical_mode_rejects_automatic_initial_rotation(self):
        with self.server(init=True):
            self.child.wait(timeout=8)
            self.assertNotEqual(self.child.returncode, 0)
            self.assertFalse(self.commands)

    def test_stop_cancels_legacy_initial_rotation_timer(self):
        with self.server(physical=False, init=True):
            self.pump(.5)
            self.assertTrue(any(abs(w)>.01 for _,v,w in self.commands))
            self.stop_pub.publish(Empty()); self.pump(.25)
            before = len(self.commands); self.pump(.4)
            self.assertTrue(all(v==0 and w==0 for _,v,w in self.commands[before:]))

    def test_rotation_duration_is_bounded(self):
        with self.server():
            self.start_rotation(); self.pump(1.6)
            now=time.monotonic(); self.pump(.3)
            self.assert_stays_stopped(now)

    def test_trajectory_mpc_output_is_bounded_and_stop_cancels_it(self):
        with self.server():
            self.pump(.3)
            trajectory = PolyTraj(order=7, traj_id=1, duration=[3.],
                start_time=self.node.get_clock().now().to_msg(),
                coef_x=[0., 0., 0., 0., 0., 0., .03, .05],
                coef_y=[0.]*8, coef_z=[0.]*8)
            self.traj_pub.publish(trajectory); self.pump(.7)
            self.assertTrue(any(v>0 for _,v,w in self.commands))
            self.assertTrue(all(0<=v<=.030001 and abs(w)<=.100001 for _,v,w in self.commands))
            now=time.monotonic(); self.stop_pub.publish(Empty()); self.pump(.4)
            self.assert_stays_stopped(now)


def os_signal(pid, sig):
    import os
    os.killpg(pid, sig)


if __name__=='__main__': unittest.main()
