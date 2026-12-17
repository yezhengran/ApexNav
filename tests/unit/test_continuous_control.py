"""Synthetic kinematics, route liveness and delayed inference; no devices."""
import math
import threading
import time
import unittest

from real_world_test_example.continuous_control import Follower, InferenceSlot, lookahead
from real_world_test_example.action_execution import StopProbe, CollisionBlocked
from tests.unit.test_environment_pose import pose


def route(mode=1, identifier=1):
    return dict(token=42, id=identifier, mode=mode, frame='world', stamp_ns=0,
                points=[(0., 0.), (2., 0.)], heading=0., rotation=2*math.pi)


class ContinuousControlTests(unittest.TestCase):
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
