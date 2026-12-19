"""Synthetic kinematics, route liveness and delayed inference; no devices."""
import math
import struct
import threading
import time
import unittest

from real_world_test_example.continuous_control import Follower, InferenceSlot, lookahead
from real_world_test_example.continuous_executor import SettlingHold, post_stop_sample, quiet_interval
from real_world_test_example.action_executor_node import Feedback
from real_world_test_example.action_execution import StopProbe, CollisionBlocked
from tests.unit.test_environment_pose import pose


def route(mode=1, identifier=1):
    return dict(token=42, id=identifier, mode=mode, frame='world', stamp_ns=0,
                points=[(0., 0.), (2., 0.)], heading=0., rotation=2*math.pi)


class SettlingTests(unittest.TestCase):
    def setUp(self):
        self.guard = SettlingHold()
        self.can = Feedback()
        self.can.motion_profile = 'navigation'

    def sample(self, now, angular=0):
        self.can.update(0x211, struct.pack('>BBHHBB', 0, 1, 250, 0, 0, 0), now)
        self.can.update(0x311, bytes(8), now)
        self.can.update(0x221, struct.pack('>hhhh', 0, angular, 0, 0), now)
        self.can.check(now, commanded=True)
        return dict(pose(), source='rgbd', session_id='camera', exposure_monotonic_s=now-.1)

    def test_zero_only_until_both_clocks_confirm_after_last_motion(self):
        g, can = self.guard, self.can
        p = self.sample(10.48, -35)
        self.assertFalse(g.required(10.48, 10., can, p))
        p = self.sample(10.51, 35)
        self.assertTrue(g.required(10.51, 10., can, p))
        self.assertFalse(g.confirmed(can, p, 10.51))
        # Even an isolated nonzero packet drained before a zero resets the window.
        self.sample(11.04, -35)
        p = self.sample(11.05)
        self.assertTrue(g.required(11.05, 10., can, p))
        self.assertFalse(g.confirmed(can, p, 11.05))
        p = self.sample(11.56)
        self.assertFalse(g.confirmed(can, p, 11.56))  # camera still behind
        p = self.sample(11.67)
        self.assertTrue(g.confirmed(can, p, 11.67))
        self.assertFalse(g.required(11.68, 10., can, p))
        self.assertEqual(g.count, 1)

    def test_repeated_motion_cannot_extend_deadline_or_hide_faults(self):
        for now in (10.5, 11., 12.49):
            p = self.sample(now, 35)
            self.assertTrue(self.guard.required(now, 10., self.can, p))
            self.assertFalse(self.guard.confirmed(self.can, p, now))
        with self.assertRaisesRegex(StopProbe, 'did not settle'):
            self.guard.required(12.5, 10., self.can, p)
        with self.assertRaisesRegex(StopProbe, 'Unhealthy'):
            self.sample(12.51, 250)

    def test_pose_motion_and_missing_feedback_fail_closed(self):
        p = self.sample(10.5, 35)
        self.assertTrue(self.guard.required(10.5, 10., self.can, p))
        with self.assertRaisesRegex(StopProbe, 'Environmental motion'):
            self.guard.required(10.6, 10., self.can, dict(p, yaw_rad=.03))
        p = self.sample(11.2)
        with self.assertRaisesRegex(StopProbe, 'stale'):
            self.guard.confirmed(self.can, p, 11.6)

    def test_pause_014_ignores_pre_zero_and_late_exposures(self):
        g, can = self.guard, self.can
        for t, exposure, angle in ((.51, -.213, 64.35), (.52, -.013, 65.70),
                                   (.841, .387, 66.03), (.911, .687, 66.06)):
            p = dict(self.sample(10+t, 35), exposure_monotonic_s=10+exposure,
                     yaw_rad=math.radians(angle))
            self.assertTrue(g.required(10+t, 10., can, p))
            self.assertFalse(g.confirmed(can, p, 10+t))
            if t < .911:
                self.assertIsNone(g.anchor)
        self.assertEqual(g.anchor, p)
        self.sample(11.197, -35)
        for t, ready in ((11.78, False), (11.89, True)):
            current = dict(self.sample(t), yaw_rad=p['yaw_rad'])
            self.assertTrue(g.required(t, 10., can, current))
            self.assertEqual(g.confirmed(can, current, t), ready)

    def test_no_anchor_during_backlog_does_not_extend_hold(self):
        g, can = self.guard, self.can
        for t in (10.5, 11., 12.49):
            p = self.sample(t, 35 if t == 10.5 else 0)
            self.assertTrue(g.required(t, 10., can, p, waiting=True))
            self.assertIsNone(g.anchor)
            self.assertFalse(g.confirmed(can, p, t))
        with self.assertRaisesRegex(StopProbe, 'did not settle'):
            g.required(12.5, 10., can, self.sample(12.5))

    def test_late_anchor_needs_its_own_quiet_window_and_detects_motion(self):
        g, can = self.guard, self.can
        p = self.sample(10.5, 35)
        self.assertTrue(g.required(10.5, 10., can, p, waiting=True))
        p = self.sample(11.2)
        self.assertTrue(g.required(11.2, 10., can, p))
        self.assertFalse(g.confirmed(can, p, 11.2))
        self.assertFalse(quiet_interval(can, p, self.sample(11.55), 10.))
        with self.assertRaisesRegex(StopProbe, 'Environmental motion'):
            g.required(11.6, 10., can, dict(self.sample(11.6), xy_m=[.021, 0.]))

    def test_pause_requires_valid_exposure_after_tx(self):
        p = self.sample(10.1)
        self.assertFalse(post_stop_sample(p, 10.01, 10.1))
        self.assertFalse(post_stop_sample(dict(p, selection_hold=True), 9.9, 10.1))
        self.assertFalse(post_stop_sample(p, 9.9, 10.41))
        self.assertTrue(post_stop_sample(p, 9.9, 10.1))
        for t in (float('nan'), float('inf'), 10.2):
            with self.assertRaises(StopProbe):
                post_stop_sample(dict(p, exposure_monotonic_s=t), 9.9, 10.1)


class ContinuousControlTests(unittest.TestCase):
    def test_longer_lookahead_on_straight_paths_only(self):
        straight = [(0.,0.),(.25,0.),(1.,0.)]
        self.assertEqual(lookahead(straight,(0.,0.),extend=True),(.5,0.))
        for points,xy in [(straight,(.53,0.)), (straight,(0.,.08)),
                          ([(0,0),(.25,0),(.25,.8)],(0.,0.)),
                          ([(0,0),(.12,.08),(.25,0),(1.,0.)],(0.,0.))]:
            self.assertEqual(lookahead(points,xy,extend=True),lookahead(points,xy))
        with self.assertRaises(StopProbe): lookahead(straight,(0.,.26),extend=True)

    def test_measured_route_limits_lookahead_and_tracks_precise_final_segment(self):
        for length,follow in [(1.,.40),(.06,.06),(.02,.02)]:
            p=pose()
            f=Follower(42,p,100.,smooth_tracking=True)
            ns=100020000000
            r=dict(route(),points=[(0.,0.),(length,0.)],reason='measured_approach',stamp_ns=ns)
            p.update(sequence=2,receive_monotonic_s=100.02)
            cmd=f.command(r,p,100.02,ns,ns)
            self.assertAlmostEqual(f.tracking_point[0],follow)
            self.assertEqual(f.reached,length<.03)
            self.assertEqual(cmd[0]>0,length>=.03)

    def test_measured_route_slows_forward_motion_into_turns(self):
        def forward(angle):
            p=pose()
            f=Follower(42,p,100.,smooth_tracking=True)
            r=dict(route(),points=[(0.,0.),(1.,math.tan(angle))],reason='measured_approach')
            for i in range(1,46):
                now=100.+.02*i
                ns=int(now*1e9)
                r['stamp_ns']=ns
                p.update(sequence=i+1,receive_monotonic_s=now)
                cmd=f.command(r,p,now,ns,ns)
                f.accept_command(cmd,now)
            return cmd[0]
        self.assertEqual(forward(.31),0)
        self.assertTrue(0<forward(.21)<forward(.09)<=30)

    def test_smooth_path_limits_small_corrections_without_changing_pivots_or_hold(self):
        def step(smooth,mode,angle):
            p = pose()
            f = Follower(42,p,100.,smooth_tracking=smooth)
            r = route(mode)
            r.update(points=[(0.,0.),(1.,math.tan(angle))],heading=angle)
            for i in range(1,26):
                now = 100.+.02*i
                ns = int(now*1e9)
                p.update(sequence=i+1,receive_monotonic_s=now)
                r['stamp_ns'] = ns
                cmd = f.command(r,p,now,ns,ns)
                f.accept_command(cmd,now)
            h = dict(route(0,2), stamp_ns=ns)
            self.assertEqual(f.command(h,p,now,ns,ns),(0,0))
            self.assertIsNone(f.tracking_point)
            return cmd
        for sign in (-1,1):
            self.assertEqual(step(True,1,sign*.02)[1],0)
            self.assertLess(abs(step(True,1,sign*.10)[1]),abs(step(False,1,sign*.10)[1]))
            for mode in (1,2,3):
                self.assertEqual(step(True,mode,sign*.8),step(False,mode,sign*.8))

    def test_oscillating_route_and_right_angle_corner(self):
        def drive(smooth, corner):
            p = pose()
            f = Follower(42,p,100.,smooth_tracking=smooth)
            total = worst = 0.
            for i in range(1,3501):
                now = 100.+.02*i
                ns = int(now*1e9)
                p.update(sequence=i+1,receive_monotonic_s=now)
                r = route(identifier=1+i//25)
                y = .018*(-1)**r['id']
                r['points'] = ([(0.,0.),(.75,0.),(.75,.75)] if corner else
                               [(0.,0.),(.25,y),(.50,-y),(.75,y),(1.,0.)])
                r['stamp_ns'] = ns
                v,w = f.command(r,p,now,ns,ns)
                f.accept_command((v,w),now)
                self.assertLessEqual(v,30)
                self.assertLessEqual(abs(w),60 if v else 100)
                p['xy_m'][0] += v*.00002*math.cos(p['yaw_rad'])
                p['xy_m'][1] += v*.00002*math.sin(p['yaw_rad'])
                p['yaw_rad'] += w*.00002
                total += abs(w)*.00002
                x,lat = p['xy_m']
                worst = max(worst,min(abs(lat),abs(.75-x)) if corner else abs(lat))
                if f.reached: break
            self.assertTrue(f.reached)
            self.assertLess(math.dist(p['xy_m'],r['points'][-1]),.08)
            return total, worst
        normal, smooth = drive(False,False), drive(True,False)
        self.assertLess(smooth[0],normal[0]*.5)
        self.assertLess(smooth[1],.01)
        self.assertLessEqual(drive(True,True)[1],drive(False,True)[1]+.005)

    def alternative_fixture(self, mode=1, enabled=True):
        p=pose();f=Follower(42,p,100.,alternative_turns=enabled)
        r=route(mode);r.update(heading=-.6,points=[(0.,0.),(2*math.cos(-.6),2*math.sin(-.6))])
        p.update(sequence=2,receive_monotonic_s=100.02);r['stamp_ns']=100_020_000_000
        cmd=f.command(r,p,100.02,r['stamp_ns'],r['stamp_ns'])
        return f,p,r,cmd

    def test_blocked_short_turn_takes_other_arc_across_replans_then_advances(self):
        for mode in (1,3):
            f,p,r,cmd=self.alternative_fixture(mode)
            self.assertLess(cmd[1],0)
            probes=[]
            self.assertTrue(f.try_alternative_turn(p,cmd,lambda p,c:probes.append(c)))
            self.assertEqual(probes,[(0,50)])
            f.accept_command((0,0),100.02)
            commands=[]
            for i in range(2,3501):
                now=100+i*.02;ns=int(now*1e9)
                p.update(sequence=i+1,receive_monotonic_s=now);r['stamp_ns']=ns
                if i%25==0:r['id']+=1
                c=f.command(r,p,now,ns,ns);f.accept_command(c,now);commands.append(c)
                p['xy_m'][0]+=c[0]/1000*.02*math.cos(p['yaw_rad'])
                p['xy_m'][1]+=c[0]/1000*.02*math.sin(p['yaw_rad'])
                p['yaw_rad']+=c[1]/1000*.02
            self.assertLessEqual(commands[0][1],4)  # From zero, no abrupt reversal.
            self.assertGreater(p['yaw_rad'],5.5)
            self.assertEqual(f.alternative_turn_count,1)
            self.assertLess(f.command_turn,2*math.pi)
            if mode==1:self.assertGreater(math.hypot(*p['xy_m']),.1)
            else:
                self.assertTrue(f.reached)
                self.assertEqual(commands[-1],(0,0))

    def test_reverse_probe_preserves_blockages_and_faults(self):
        for error in (CollisionBlocked('both sides blocked'),StopProbe('stale scan')):
            f,p,r,cmd=self.alternative_fixture()
            def check(p,c):raise error
            if isinstance(error,CollisionBlocked):
                self.assertFalse(f.try_alternative_turn(p,cmd,check))
                self.assertFalse(f.try_alternative_turn(p,cmd,lambda *a:None))
            else:
                with self.assertRaises(StopProbe):f.try_alternative_turn(p,cmd,check)
            self.assertIsNone(f.alternative_target)

    def test_scan_default_profile_and_moving_arc_do_not_select_alternate(self):
        for mode,enabled in ((2,True),(1,False)):
            f,p,r,cmd=self.alternative_fixture(mode,enabled)
            self.assertFalse(f.try_alternative_turn(p,cmd,lambda *a:self.fail('unexpected probe')))
        f,p,r,cmd=self.alternative_fixture()
        self.assertFalse(f.try_alternative_turn(p,(1,-4),lambda *a:self.fail('moving probe')))

    def test_hold_or_new_destination_releases_latched_turn(self):
        for hold in (True,False):
            f,p,r,cmd=self.alternative_fixture()
            f.try_alternative_turn(p,cmd,lambda *a:None);f.accept_command((0,0),100.02)
            p['receive_monotonic_s']=100.04;r['stamp_ns']=100_040_000_000;r['id']+=1
            if hold:r['mode']=0
            else:r['points']=[(0.,0.),(0.,2.)]
            f.command(r,p,100.04,r['stamp_ns'],r['stamp_ns'])
            self.assertIsNone(f.alternative_target)
            self.assertFalse(f.turn_attempted)

    def test_stale_pose_still_accounts_for_preceding_sent_command(self):
        from real_world_test_example.action_execution import PoseTimingError
        p=dict(pose(),scan_profile='front150',registration_profile='front150_navigation')
        f=Follower(42,p,100.);f.accept_command((30,0),100.)
        f.previous_tick=100.2
        with self.assertRaises(PoseTimingError):f.command(None,p,100.22,0,0)
        self.assertAlmostEqual(f.command_distance,.03*.02)
        f.accept_command((0,0),100.22)
        with self.assertRaises(PoseTimingError):f.command(None,p,100.24,0,0)
        self.assertAlmostEqual(f.command_distance,.03*.02)

    def run_motion(self, mode, steps, replan=False, rotation=2*math.pi):
        p=pose(); f=Follower(42,p,100.); r=route(mode); r['rotation']=rotation; commands=[]
        for i in range(1, steps+1):
            now=100+i*.02; ns=int(now*1e9)
            p.update(sequence=i+1,receive_monotonic_s=now)
            if replan and i%25==0:r['id']+=1
            r['stamp_ns']=ns
            v,w=f.command(r,p,now,ns,ns);f.accept_command((v,w),now);commands.append((v,w))
            p['xy_m'][0]+=v/1000*.02*math.cos(p['yaw_rad'])
            p['xy_m'][1]+=v/1000*.02*math.sin(p['yaw_rad'])
            p['yaw_rad']+=w/1000*.02
        return f,p,commands

    def test_replans_do_not_insert_stops_or_25cm_barriers(self):
        f,p,commands=self.run_motion(1,2000,True)
        self.assertGreater(p['xy_m'][0],1.)
        self.assertTrue(all(v>0 for v,w in commands[2:]))
        self.assertLessEqual(max(v for v,w in commands),30)
        self.assertGreater(f.distance,1.)

    def test_complete_panorama_without_18degree_stops(self):
        f,p,commands=self.run_motion(2,3600)
        self.assertTrue(f.reached)
        self.assertAlmostEqual(p['yaw_rad'],2*math.pi,delta=.025)
        moving=[i for i,c in enumerate(commands) if c!=(0,0)]
        self.assertTrue(all(commands[i]!=(0,0) for i in range(moving[0],moving[-1])))
        self.assertEqual(commands[-1],(0,0))

    def test_reverse_panorama_uses_measured_negative_rotation(self):
        f,p,commands=self.run_motion(2,3600,rotation=-2*math.pi)
        self.assertTrue(f.reached)
        self.assertAlmostEqual(p['yaw_rad'],-2*math.pi,delta=.025)
        self.assertTrue(all(w<=0 for v,w in commands))

    def test_stationary_jitter_is_retained_raw_but_not_charged_as_motion(self):
        f=Follower(42,pose(),100);r=route(0)
        for i in range(1,101):
            now=100+.02*i;ns=int(now*1e9);r['stamp_ns']=ns
            p=pose(x=.004*(-1)**i,sequence=i+1,mono=now)
            cmd=f.command(r,p,now,ns,ns);f.accept_command(cmd,now)
        self.assertEqual(f.distance,0.)
        self.assertGreater(f.raw_distance,.5)

    def test_hold_is_immediate_and_new_route_resumes_with_ramp(self):
        f,p,_=self.run_motion(1,30)
        r=route(0,2);r['stamp_ns']=101_000_000_000
        p['receive_monotonic_s']=100.62
        self.assertEqual(f.command(r,p,100.62,r['stamp_ns'],r['stamp_ns']),(0,0))
        r=route(1,3);r['stamp_ns']=101_020_000_000;p['receive_monotonic_s']=100.64
        self.assertLessEqual(f.command(r,p,100.64,r['stamp_ns'],r['stamp_ns'])[0],1)

    def test_stale_route_and_semantic_heartbeat_stop(self):
        for stale in ('route','heartbeat'):
            f=Follower(42,pose(),100);r=route();r['stamp_ns']=100_020_000_000
            with self.subTest(stale=stale), self.assertRaises(StopProbe):
                f.command(r,pose(mono=100.02),100.02,
                    r['stamp_ns']+(800_000_000 if stale=='route' else 0),r['stamp_ns']-800_000_000)

    def test_wrong_task_nonfinite_replayed_and_mutated_routes_fail(self):
        for key,value in [('token',4),('heading',float('nan')),('frame','odom'),('mode',4)]:
            f=Follower(42,pose(),100);r=route();r['stamp_ns']=100_020_000_000;r[key]=value
            with self.subTest(key=key), self.assertRaises(StopProbe):
                f.command(r,pose(mono=100.02),100.02,r['stamp_ns'],r['stamp_ns'])
        for revision in (0,1):
            f=Follower(42,pose(),100);r=route();r['stamp_ns']=100_020_000_000
            f.command(r,pose(mono=100.02),100.02,r['stamp_ns'],r['stamp_ns'])
            r['id']=revision;r['heading']=.1
            with self.assertRaises(StopProbe): f.command(r,pose(mono=100.04),100.04,r['stamp_ns'],r['stamp_ns'])

    def test_pose_source_change_and_latency_rejected(self):
        for change in ({'source':'rgbd'},{'session_id':'other'},{'receive_monotonic_s':99.},
                       {'matched':False},{'sequence':0}):
            p=pose();f=Follower(42,p,100);p.update(change);r=route();r['stamp_ns']=100_020_000_000
            with self.subTest(change=change),self.assertRaises(StopProbe):
                f.command(r,p,100.02,r['stamp_ns'],r['stamp_ns'])

    def test_time_and_distance_budgets_are_measured_independently_of_replans(self):
        unlimited=Follower(42,pose(),100,distance_limit=None)
        unlimited.distance=6.01
        unlimited.command_distance=6.5
        unlimited.last_command_time=100.
        r=route();r['stamp_ns']=100_020_000_000
        unlimited.command(r,pose(x=.01,sequence=2,mono=100.02),100.02,r['stamp_ns'],r['stamp_ns'])
        self.assertGreater(unlimited.distance,6.01)
        with self.assertRaises(StopProbe):
            unlimited.command(r,pose(mono=100.25),100.25,r['stamp_ns'],r['stamp_ns'])
        f=Follower(42,pose(),100,distance_limit=.05)
        f.last_command_time=100.
        r=route();r['stamp_ns']=100_020_000_000
        with self.assertRaises(StopProbe):
            f.command(r,pose(x=.06,sequence=2,mono=100.02),100.02,r['stamp_ns'],r['stamp_ns'])
        f=Follower(42,pose(),100)
        with self.assertRaises(StopProbe):f.command(r,pose(mono=100.11),100.11,r['stamp_ns'],r['stamp_ns'])

    def test_projection_follows_corner_instead_of_cutting_full_route(self):
        self.assertEqual(lookahead([(0,0),(1,0),(1,1)],(.9,0),.3),(1.,.2))
        with self.assertRaises(StopProbe):lookahead([(0,0),(1,0)],(0,1))

    def test_inference_is_single_flight_and_never_blocks_owner(self):
        slot=InferenceSlot(); release=threading.Event()
        slot.start(lambda:(release.wait(1),42)[1])
        self.assertFalse(slot.ready())
        with self.assertRaises(RuntimeError):slot.start(lambda:0)
        release.set()
        until=time.monotonic()+1
        while not slot.ready() and time.monotonic()<until:time.sleep(.001)
        self.assertEqual(slot.take(),42)
        slot.start(lambda:1/0)
        while not slot.ready():time.sleep(.001)
        with self.assertRaises(ZeroDivisionError):slot.take()
