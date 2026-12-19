"""No devices. Verify the camera-only path separately from laser profiles."""
import contextlib
import io
import math
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example import navigation_session as session
from real_world_test_example.action_execution import (
    CollisionBlocked, MeasuredBlock, StopProbe, PoseTimingError, GridTimingError, validate_grid_time)
from real_world_test_example.action_executor_node import arguments, check_starting_footprint, Feedback
from real_world_test_example.tracer_move_10cm import QueuedCanFrame
from real_world_test_example.continuous_control import Follower
from real_world_test_example.continuous_executor import CanFeedbackReader, VisualRecovery, blocked_reason
from real_world_test_example.environment_pose import EnvironmentReceiver
from real_world_test_example.probe_sensors import ProbeSensors
from real_world_test_example.rgbd_grid_navigation import GridSensors, INFLATION
from real_world_test_example.sensor_geometry import CameraMount


def visual(now,wall):
    return dict(source='rgbd',scan_profile='rgbd_grid',matched=True,session_id='camera',
        coordinate_frame='world',state='tracking',localization_mode='rgbd_direct',adaptive_visual=True,
        sequence=2,xy_m=[0.,0.],yaw_rad=0.,exposure_monotonic_s=now,exposure_wall_s=wall,
        collision_stamp_s=wall,drive_axle_offset_m=[.13,0.])


class FeedbackReaderTests(unittest.TestCase):
    def setUp(self):
        self.io=Mock(feedback=Feedback())
        self.watchdog=Mock()
        self.reader=CanFeedbackReader(self.io,self.watchdog)
        self.addCleanup(self.reader.close)

    def update(self,wait):
        self.assertEqual(wait,0)
        now=time.monotonic()
        self.io.feedback.update(0x211,bytes.fromhex('0001010c00000000'),now)
        self.io.feedback.update(0x221,bytes(8),now)
        self.io.feedback.update(0x311,bytes(8),now)

    def test_independent_receiver_keeps_a_consistent_snapshot_and_joins(self):
        polled=threading.Event()
        def receive(wait):
            self.update(wait)
            if self.reader.polls>=3: polled.set()
        self.io.receive.side_effect=receive
        self.reader.start()
        before=self.reader.sample()
        old=before.latest[0x221]
        self.assertTrue(polled.wait(1.))
        self.assertGreater(self.reader.sample().latest[0x221][1],old[1])
        self.assertEqual(before.latest[0x221],old)
        self.reader.close()
        self.assertFalse(self.reader.worker.is_alive())
        self.watchdog.trip.assert_not_called()
        with self.assertRaisesRegex(StopProbe,'stopped'): self.reader.sample()

    def test_queued_frame_and_missing_feedback_both_latch_stop(self):
        for queued in (True,False):
            with self.subTest(queued=queued):
                reader=CanFeedbackReader(self.io,self.watchdog)
                def receive(wait):
                    self.update(wait)
                    if not reader.polls: return
                    if queued: raise QueuedCanFrame('queued')
                    self.io.feedback.latest.pop(0x221)
                self.io.receive.side_effect=receive
                reader.start()
                reader.worker.join(1.)
                reader.close()
                self.watchdog.trip.assert_called_once()
                self.watchdog.reset_mock()
                with self.assertRaisesRegex(QueuedCanFrame if queued else StopProbe,
                                            'queued' if queued else 'Missing/stale'):
                    reader.sample()

    def test_stalled_receiver_cannot_supply_motion(self):
        self.update(0)
        self.reader._record()
        now=self.reader.current[0]
        with patch.object(self.reader.worker,'is_alive',return_value=True), \
                patch('time.monotonic',return_value=now+.101):
            with self.assertRaisesRegex(StopProbe,'not keeping up'):self.reader.sample()


class GridMode(unittest.TestCase):
    def test_level_floor_uses_mount_and_extends_only_the_current_near_field(self):
        from real_world_test_example import sensor_node
        profile=['--rgbd-only','--flat-room','--compact-body','--strict-inflation']
        args=session.arguments(profile)
        self.assertEqual((args.visited_radius_m,args.near_free_m),(.30,.30))
        self.assertTrue(args.planar_depth and args.unknown_pivot)
        self.assertTrue(args.planar_odometry and args.frontier_approach)
        args.output=Path('/tmp/preview')
        args.calibration=Path('/tmp/mount.json')
        self.assertIn('--planar-odometry',session.acquisition_command(args))
        old=session.arguments(profile+['--no-planar-odometry','--no-frontier-approach'])
        self.assertFalse(old.planar_odometry or old.frontier_approach)
        self.assertTrue(old.planar_depth and old.candidate_frontiers)
        prev=session.arguments(profile+['--visited-radius-m','.25','--no-unknown-pivot','--no-planar-depth'])
        self.assertFalse(prev.near_free_m or prev.planar_depth or prev.unknown_pivot)
        for flags in (['--planar-depth'],['--planar-odometry'],['--frontier-approach'],
                      ['--unknown-pivot'],profile+['--no-blind-zone-free','--unknown-pivot'],
                      profile+['--visited-radius-m','0.301'],profile+['--visited-radius-m','nan']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(flags)
        mount=CameraMount(np.array([-.15,0.,.76]),np.array([-.5,.5,-.5,.5]),False)
        receiver=Mock(source='rgbd')
        receiver.camera_at.return_value='raw'
        base=(2.,3.,math.pi/2)
        pos,quat=sensor_node.mapping_pose(mount,receiver,11.,base,True)
        np.testing.assert_allclose(pos,[2.,2.85,.76])
        np.testing.assert_allclose(quat,mount.world_pose(*base)[1])
        receiver.camera_at.assert_not_called()
        self.assertEqual(sensor_node.mapping_pose(mount,receiver,11.,base,False),'raw')
        receiver.camera_at.assert_called_once_with(11.)

    def test_round_033_unknown_at_right_front_and_measured_veto(self):
        old=GridSensors('/tmp',measured_unknown=True,body_planning=True,blind_zone_free=True,compact_body=True)
        new=GridSensors('/tmp',measured_unknown=True,body_planning=True,blind_zone_free=True,compact_body=True,
                        near_free_m=.30,unknown_pivot=True)
        grid=np.zeros((400,400),np.int8)
        for g in (old,new):
            g.node=Mock()
            g.node.count_publishers.return_value=1
            g.current=dict(grid=grid,stamp_ns=time.time_ns())
        p=dict(visual(time.monotonic(),time.time()),xy_m=[2.6045702085569453,-.9055455196546939],
               yaw_rad=5.8259671456283)
        grid[177,255]=-1
        with self.assertRaises(CollisionBlocked):old.check(p,(7,28))
        for cmd in [(7,28),(0,100),(0,-100),(30,0),(-10,0)]:
            new.check(p,cmd)
            self.assertEqual(new.last_clearance['unsupported'],0)
            for risk in (50,100):
                grid[177,255]=risk
                with self.assertRaises(MeasuredBlock):new.check(p,cmd)
            grid[177,255]=-1
        self.assertEqual(grid[177,255],-1)
        new.current['stamp_ns']-=1_000_000_000
        with self.assertRaises(StopProbe):new.check(p,(0,100))

    def test_unknown_turn_exception_never_extends_a_moving_arc_or_reverse(self):
        g=GridSensors('/tmp',measured_unknown=True,body_planning=True,blind_zone_free=True,
                      near_free_m=.30,unknown_pivot=True)
        p=dict(visual(time.monotonic(),time.time()),xy_m=[2.025,.025])
        # Isolate the radial predicate from the chassis dimensions.
        cells={(46,0),(47,0),(60,0),(61,0)}
        with patch.object(g,'swept_cells',return_value=cells),patch.object(g,'_footprints',return_value=set()):
            self.assertEqual(g._unsupported(p,(0,-100),.6,cells,False),{(61,0)})
            for cmd,reverse in [((1,100),False),((30,0),False),((-10,0),True)]:
                self.assertEqual(g._unsupported(p,cmd,.6,cells,reverse),cells-{(46,0)})

    def test_frontier_progress_preserves_legacy_and_immediate_safety_updates(self):
        args=session.arguments(['--rgbd-only'])
        self.assertEqual((args.frontier_progress_s,args.map_interval_ms,args.odom_max_age_ms),(5.,100,400))
        self.assertEqual(session.arguments(['--frontier-progress-s','0']).frontier_progress_s,0.)
        self.assertEqual(session.arguments(['--height-policy','observed20']).frontier_progress_s,0.)
        self.assertEqual(session.arguments(['--no-rgbd-only']).frontier_progress_s,0.)
        for options in (['--height-policy','legacy','--frontier-progress-s','5'],
                        *(['--frontier-progress-s',s] for s in ('nan','-2','inf','.1'))):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(options)

    def test_isolated_residuals_only_default_in_binary20(self):
        self.assertTrue(session.arguments(['--rgbd-only']).isolated_residuals)
        self.assertFalse(session.arguments(['--no-isolated-residuals']).isolated_residuals)
        for policy in ('legacy','observed20','floor20'):
            self.assertFalse(session.arguments(['--height-policy',policy]).isolated_residuals)
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(['--height-policy',policy,'--isolated-residuals'])

    def test_visited_radius_is_bounded_and_reversible(self):
        self.assertEqual(session.arguments(['--rgbd-only']).visited_radius_m,.25)
        self.assertEqual(session.arguments(['--visited-radius-m','0']).visited_radius_m,0.)
        self.assertEqual(session.visited_map_args(0.,None),[])
        for policy in ('legacy','observed20','floor20'):
            self.assertEqual(session.arguments(['--height-policy',policy]).visited_radius_m,0.)
        for opts in (['--height-policy','observed20','--visited-radius-m','.25'],
                     ['--no-rgbd-only','--visited-radius-m','.25'],
                     *(['--visited-radius-m',x] for x in ('nan','-1','.251','inf'))):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(opts)

    def test_visited_center_uses_rigid_mount_at_exposure(self):
        from real_world_test_example.target_perception import quaternion_matrix
        data=dict(parent_frame='base_link',child_frame='camera_color_optical_frame',
                  diagnostic_only=True,source='synthetic',translation_m=[-.15,.03,.76],
                  quaternion_xyzw=[-.5,.5,-.5,.5])
        mount=CameraMount.from_dict(data,True)
        with patch.object(session,'read_json',return_value=data):
            opts=dict(arg.split(':=') for arg in session.visited_map_args(.25,None))
        self.assertEqual(float(opts['visited_radius_m']),.25)
        offset=np.array([float(opts['base_in_optical_'+axis]) for axis in 'xyz'])
        for yaw in (0.,math.pi/2,3.8):
            pos,q=mount.world_pose(1.,-2.,yaw)
            np.testing.assert_allclose(pos+quaternion_matrix(q)@offset,[1.,-2.,0.],atol=1e-10)

    def test_height_policy_is_camera_only_and_preserves_legacy(self):
        self.assertEqual(session.arguments(['--rgbd-only']).height_policy,'binary20')
        for name in ('binary20','observed20'):
            flags=['--height-policy',name,'--directional-replan']
            args=session.arguments(['--rgbd-only',*flags])
            self.assertEqual(args.height_policy,name)
            self.assertTrue(args.async_mapping and args.soft_inflation)
            self.assertEqual(args.horizontal_range_m,3.)
            self.assertIsNone(args.limits['max_turn_deg'])
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(['--no-rgbd-only','--height-policy',name])
        self.assertEqual(session.arguments(['--rgbd-only','--height-policy','floor20']).height_policy,'floor20')
        with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
            session.arguments(['--no-rgbd-only','--height-policy','observed20'])
        self.assertEqual(session.arguments(['--rgbd-only','--height-policy','legacy']).height_policy,'legacy')
        self.assertEqual(session.arguments(['--no-rgbd-only']).height_policy,'legacy')
        with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
            session.arguments(['--no-rgbd-only','--height-policy','floor20'])

    def test_pivot_direction_only_for_pure_turns_in_camera_profiles(self):
        error=CollisionBlocked('occupied')
        self.assertEqual(blocked_reason(error,(0,4),True),'pivot_left_blocked occupied')
        self.assertEqual(blocked_reason(error,(0,-4),True),'pivot_right_blocked occupied')
        self.assertEqual(blocked_reason(error,(1,-4),True),'occupied')
        self.assertEqual(blocked_reason(error,(0,-4),False),'occupied')
        self.assertFalse(session.arguments(['--rgbd-only']).directional_replan)
        self.assertTrue(session.arguments(['--rgbd-only','--directional-replan']).directional_replan)
        with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
            session.arguments(['--no-rgbd-only','--directional-replan'])

    def test_flat_room_and_target_range_are_independent(self):
        args=session.arguments(['--rgbd-only','--flat-room'])
        self.assertTrue(args.flat_room and args.independent_target_range)
        self.assertEqual(args.horizontal_range_m,3.)
        self.assertFalse(session.arguments(['--rgbd-only']).flat_room)
        self.assertFalse(session.arguments(['--no-independent-target-range']).independent_target_range)
        self.assertFalse(session.arguments(['--horizontal-range-m','0']).independent_target_range)
        for flags in (['--no-rgbd-only','--flat-room'],['--height-policy','observed20','--flat-room'],
                      ['--independent-target-range','--horizontal-range-m','0']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(flags)

    def test_async_camera_defaults_and_legacy_replay(self):
        new=session.arguments(['--rgbd-only'])
        self.assertEqual((new.async_mapping,new.horizontal_range_m,new.recovery_seconds),(True,3.,12))
        self.assertTrue(new.async_can_receive)
        old=session.arguments(['--rgbd-only','--no-async-can-receive','--recovery-seconds','6'])
        self.assertEqual((old.async_can_receive,old.recovery_seconds),(False,6))
        for flags in (['--rgbd-only','--height-policy','floor20'],
                      ['--rgbd-only','--no-async-mapping','--horizontal-range-m','0'],
                      ['--no-rgbd-only']):
            prev=session.arguments(flags)
            self.assertEqual((prev.async_mapping,prev.horizontal_range_m,prev.recovery_seconds),(False,0.,3))
            self.assertFalse(prev.async_can_receive)
        for flags in (['--no-rgbd-only','--async-can-receive'],['--no-visual-recovery','--recovery-seconds','12'],
                      ['--no-rgbd-only','--async-mapping'],['--height-policy','legacy','--horizontal-range-m','2'],
                      ['--horizontal-range-m','nan'],['--horizontal-range-m','-1'],['--horizontal-range-m','5']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(flags)

    def test_inflation_preference_only_for_height_filtered_camera_sessions(self):
        self.assertTrue(session.arguments(['--rgbd-only']).soft_inflation)
        for flags in (['--rgbd-only','--no-soft-inflation'],['--rgbd-only','--height-policy','legacy'],
                      ['--no-rgbd-only']):
            self.assertFalse(session.arguments(flags).soft_inflation)
        for flags in (['--no-rgbd-only'],['--rgbd-only','--height-policy','legacy']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments([*flags,'--soft-inflation'])

    def test_raw_clearance_in_band_still_rejects_real_contact(self):
        guard=GridSensors('/tmp',measured_unknown=True)
        guard.node=Mock()
        guard.node.count_publishers.return_value=1
        data=np.zeros((400,400),dtype=np.int8)
        guard.current=dict(grid=data,stamp_ns=time.time_ns())
        p=visual(time.monotonic(),time.time())
        # Rear obstacle is six cells from the base cell, outside the
        # padded back edge. Forward motion moves away from the obstacle.
        p['xy_m']=[.049,0.]
        data[200,194]=100
        self.assertLess(6*.05,INFLATION)
        guard.check(p,(30,0))
        guard.node.count_publishers.assert_called_with('/grid_map/rgbd_clearance')
        for state in (50,100):
            data[200,207]=state  # 30.1 cm ahead, intersects the projected front.
            with self.assertRaises(CollisionBlocked):guard.check(p,(30,0))

    def test_observed_low_object_cannot_use_blind_area_exception(self):
        guard=GridSensors('/tmp',measured_unknown=True)
        guard.node=Mock()
        guard.node.count_publishers.return_value=1
        data=np.full((400,400),-1,dtype=np.int8)
        guard.current=dict(grid=data,stamp_ns=time.time_ns())
        pose=visual(time.monotonic(),time.time())
        guard.check(pose,(0,0))
        guard.node.count_publishers.assert_called_with('/grid_map/rgbd_clearance')
        data[200,202]=50
        with self.assertRaises(CollisionBlocked):guard.check(pose,(0,0))

    def test_camera_only_pipeline_and_legacy_switch(self):
        a=session.arguments(['--rgbd-only','--calibration','mount.json','--output','test'])
        self.assertTrue(a.ground_free and a.measured_approach)
        self.assertEqual((a.rgbd_interval_ms,a.map_interval_ms),(200,100))
        self.assertEqual(session.arguments(['--no-visual-recovery']).map_interval_ms,200)
        cmd=session.acquisition_command(a)
        self.assertIn('real_world_test_example.rgbd_grid_navigation',cmd)
        self.assertFalse(any('laser' in s or 'lidar' in s for s in cmd))
        self.assertAlmostEqual(INFLATION,9*.05)
        for flags in (['--no-soft-inflation'],['--height-policy','legacy'],['--no-rgbd-only']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments([*flags,'--soft-radius-m','0.45'])
        for flags,expected in [([], .45),(['--height-policy','floor20'], .45),
                               (['--compact-body','--soft-radius-m','0.45'], .45),
                               (['--soft-radius-m','0.30'], .30),
                               (['--no-soft-inflation'], .515),
                               (['--height-policy','legacy'], .515)]:
            profile=session.arguments(['--rgbd-only',*flags])
            config=session.tolerance_config(profile.tolerance_profile,True,profile.soft_inflation,
                                            profile.soft_radius_m)
            self.assertAlmostEqual(config['grid_inflation_m'],expected)
            self.assertAlmostEqual(config['body_clearance_m'],.08)
        old=session.arguments(['--no-rgbd-only','--output','test'])
        self.assertIn('real_world_test_example.lidar_navigation',session.acquisition_command(old))
        for flags in (['--laser-self-mask','old'],['--localization-source','lidar'],['--rgbd-assist']):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                session.arguments(['--rgbd-only',*flags])
        flags=['--collision-source','rgbd-grid','--scan-profile','rgbd_grid','--continuous',
               '--navigation-session','--smooth-tracking','--motion-profile','navigation',
               '--localization-source','rgbd','--initial-clearance-m','.4','--padding','.08',
               '--defer-can-until-hold','--dynamic-obstacles']
        self.assertEqual(arguments(flags).continuous_padding,.08)
        self.assertIsNone(arguments(flags+['--no-turn-limit']).max_turn_deg)
        for extra in (['--max-turn-deg','nan'],['--max-turn-deg','inf'],
                      ['--max-turn-deg','0','--no-turn-limit']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                arguments(flags+extra)
        for extra in (['--laser-self-mask','old'],['--padding','.02'],['--scan-profile','front150']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                arguments(flags+extra)

    def test_probe_never_starts_or_requires_laser(self):
        with tempfile.TemporaryDirectory() as tmp,patch('subprocess.Popen') as launch:
            mount=CameraMount(np.array([-.15,0,.76]),np.array([0.,0.,0.,1.]),True)
            probe=ProbeSensors(Path(tmp),scan_profile='rgbd_grid',navigation=True,select_frames=True,
                               visual_mount=mount)
            self.assertIsNone(probe.laser_mount)
            with self.assertRaises(RuntimeError):probe.start_laser()
            p=visual(time.monotonic(),time.time())
            probe.visual.update=Mock(return_value=p)
            probe._record_visual_pose({'frame_number':1})
            self.assertEqual(probe.base_poses[0]['scan_profile'],'rgbd_grid')
            self.assertFalse((Path(tmp)/'laser-mount.json').exists())
            launch.assert_not_called()

    def test_turn_totals_keep_accumulating_across_three_scans(self):
        p=visual(100.,200.)
        f=Follower(42,p,100.,grid_only=True,turn_limit=None)
        yaw=0.
        tick=0
        for revision in range(3):
            route=dict(token=42,id=revision+1,frame='world',mode=2,points=[],
                       heading=0.,rotation=2*math.pi)
            for _ in range(1400):
                tick+=1
                now=100.+tick*.05
                stamp=200_000_000_000+tick*50_000_000
                # Pivot about the drive axle, with the same 13 cm offset as the real mount.
                p.update(sequence=tick+2,exposure_monotonic_s=now,collision_stamp_s=stamp/1e9,
                         yaw_rad=yaw,xy_m=[.13*(1-math.cos(yaw)),-.13*math.sin(yaw)])
                route['stamp_ns']=stamp
                v,w=f.command(route,p,now,stamp,stamp)
                self.assertEqual(v,0)
                self.assertLessEqual(abs(w),100)
                f.accept_command((v,w),now)
                yaw+=w*.05/1000
                if f.reached:break
            self.assertTrue(f.reached)
        self.assertGreater(math.degrees(min(f.turn,f.command_turn)),1070.)
        self.assertLess(f.distance,.001)
        route.update(mode=1,id=4,points=[p['xy_m'],[1.,0.]],rotation=0.)
        self.assertGreater(f.command(route,p,now+.02,stamp,stamp)[0],0)

    def test_run025_crossing_only_stops_in_legacy_mode_and_distance_still_stops(self):
        p=visual(100.,200.)
        route=dict(token=42,id=1,frame='world',mode=3,points=[],
                   heading=1.,rotation=0.,stamp_ns=200020000000)
        for measured,integrated in ((689.022,720.016),(721.,700.)):
            for limit in (None,4*math.pi):
                f=Follower(42,p,100.,grid_only=True,turn_limit=limit)
                f.turn=math.radians(measured)
                f.command_turn=math.radians(integrated)
                if limit is not None:
                    with self.assertRaisesRegex(StopProbe,'turn'):
                        f.command(route,p,100.02,200020000000,200020000000)
                    continue
                self.assertGreater(f.command(route,p,100.02,200020000000,200020000000)[1],0)
                for key in ('distance','command_distance'):
                    setattr(f,key,6.001)
                    with self.assertRaisesRegex(StopProbe,'distance'):
                        f.command(route,p,100.04,200040000000,200040000000)
                    setattr(f,key,0.)

    def test_fresh_grid_gates_commands_even_when_pose_is_fresh(self):
        p=visual(100.,200.)
        follower=Follower(42,p,100.,grid_only=True)
        route=dict(token=42,id=1,frame='world',mode=1,points=[(0.,0.),(1.,0.)],
                   heading=0.,rotation=0.,stamp_ns=200020000000)
        self.assertGreater(follower.command(route,p,100.02,route['stamp_ns'],route['stamp_ns'])[0],0)
        p['collision_stamp_s']=199.6
        with self.assertRaises(GridTimingError):follower.command(route,p,100.04,200040000000,200040000000)
        with self.assertRaises(StopProbe):Follower(42,p,100.)
        with self.assertRaises(StopProbe):Follower(42,dict(p,scan_profile='front150'),100.,grid_only=True)

    def test_rematch_splits_only_published_history_and_requires_two_measured_poses(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            probe=ProbeSensors(root,scan_profile='rgbd_grid',navigation=True,select_frames=True,
                visual_mount=CameraMount(np.zeros(3),np.array([0.,0.,0.,1.]),True),
                robust_visual=True,visual_recovery=True)
            self.assertTrue(probe.visual.recover_gaps)
            now,wall=time.monotonic(),time.time()
            poses=[dict(visual(now-age,wall-age),sequence=i,matched=i>1,
                        quality=dict(gap_s=.68) if i==3 else None)
                   for i,age in enumerate([.9,.8,.12,.02],1)]
            probe.visual.update=Mock(side_effect=poses)
            path=root/'environment-pose.json'
            receiver=EnvironmentReceiver(path)
            for _ in range(2):probe._record_visual_pose({})
            old=path.read_bytes()
            probe._record_visual_pose({})
            self.assertEqual(old,path.read_bytes())
            with self.assertRaises(PoseTimingError):receiver.sample()
            probe._record_visual_pose({})
            receiver.sample()
            self.assertEqual([p['sequence'] for p in receiver.history],[3,4])
            self.assertEqual(receiver.status['rematch_stamp_s'],wall-.12)
            self.assertEqual(len(probe.base_poses),4)
            with self.assertRaises(LookupError):receiver.sample(wall-.3)

    def test_rematch_requires_post_gap_grid_quiet_samples_and_new_motion_plan(self):
        rec=VisualRecovery()
        hold=dict(id=6,mode=0,reason='visual_recovery')
        feedback=Mock(last_motion_stamp=None,latest={0x221:(None,11.)})
        p=dict(visual(10.,100.),rematch_stamp_s=99.95,collision_stamp_s=99.9)
        for i in range(7):
            p.update(sequence=i+10,exposure_monotonic_s=10.+.1*i,exposure_wall_s=100.+.1*i)
            self.assertTrue(rec.hold(10.+.1*i,p,hold,False))
            self.assertEqual(rec.status(hold,True,feedback,p),'visual_timeout')
        self.assertEqual(rec.poses,0)
        for i in range(7,10):
            p.update(sequence=i+10,exposure_monotonic_s=10.+.1*i,exposure_wall_s=100.+.1*i,
                     collision_stamp_s=100.+.1*i)
            self.assertTrue(rec.hold(10.+.1*i,p,hold,False))
        self.assertEqual(rec.status(hold,True,feedback,p),'visual_ready')
        interim=dict(id=7,mode=0,reason='visual_replan')
        self.assertTrue(rec.hold(10.91,p,interim,False))
        self.assertEqual(rec.status(interim,True,feedback,p),'')
        path=dict(id=8,mode=1,reason='navigation')
        self.assertTrue(rec.hold(10.93,p,path,False))
        self.assertFalse(rec.hold(10.95,p,path,False))
        self.assertEqual(rec.rematch_events[0]['new_route'],8)
        self.assertEqual((rec.count,rec.completed),(1,1))

    def test_second_gap_does_not_extend_first_recovery(self):
        rec=VisualRecovery()
        for i in range(3):
            p=dict(visual(10.+i,100.+i),rematch_stamp_s=99.95+i)
            self.assertTrue(rec.hold(10.+i,p,None,False))
        with self.assertRaisesRegex(StopProbe,'timed out'):
            rec.hold(13.,p,None,False)

    def test_strict_inflation_profile_keeps_old_radii_separate(self):
        flags=['--rgbd-only','--compact-body','--strict-inflation']
        a=session.arguments(flags)
        self.assertFalse(a.soft_inflation)
        self.assertTrue(a.candidate_frontiers)
        self.assertTrue(session.body_config(a)['candidate_frontiers'])
        self.assertFalse(session.arguments(flags+['--no-candidate-frontiers']).candidate_frontiers)
        with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
            session.arguments(['--rgbd-only','--candidate-frontiers'])
        cfg=session.tolerance_config(a.tolerance_profile,True,a.soft_inflation,a.soft_radius_m,a.strict_inflation)
        self.assertTrue(cfg['strict_inflation'])
        self.assertEqual((cfg['grid_inflation_m'],cfg['body_clearance_m']),(.45,.08))
        for extra in (['--soft-inflation'],['--soft-radius-m','.30'],['--frontier-progress-s','0'],
                      ['--no-body-planning'],['--no-rgbd-only']):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                session.arguments(flags+extra)
        with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
            session.arguments(['--rgbd-only','--strict-inflation'])

    def test_compact_profile_reserves_nominal_margins_and_covers_stock_body(self):
        args=session.arguments(['--rgbd-only','--compact-body'])
        cfg=session.body_config(args)
        self.assertEqual(cfg['nominal_sides_m'],[.20,.20])
        self.assertEqual(cfg['plan_sides_m'],[.32,.32])
        self.assertEqual(cfg['executor_sides_m'],[.28,.28])
        self.assertFalse(session.arguments(['--rgbd-only']).compact_body)
        with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
            session.arguments(['--compact-body','--no-body-planning'])
        g=GridSensors('/tmp',measured_unknown=True,body_planning=True,blind_zone_free=True,compact_body=True)
        self.assertAlmostEqual(cfg['plan_clearance_m']+g.padding,.20)
        self.assertEqual(g._lateral_extents(True),(.208,.208))
        self.assertEqual(g._lateral_extents(False),(.28,.28))
        self.assertEqual(g.seed,{(x,y) for x in range(-12,16) for y in range(-12,12)})
        g.node=Mock()
        g.node.count_publishers.return_value=1
        data=np.zeros((400,400),np.int8)
        g.current=dict(grid=data,stamp_ns=time.time_ns())
        p=visual(time.monotonic(),time.time())
        for y in (5,-6):
            data[200+y,200]=100
            with self.assertRaises(MeasuredBlock):g.check(p,(30,0))
            with self.assertRaises(MeasuredBlock):g.check_retreat(p)
            data[200+y,200]=0
        for y in (6,-7):data[200+y,200]=100
        g.check(p,(30,0))

    def test_blind_zone_profile_is_physical_and_reversible(self):
        self.assertTrue(session.arguments(['--rgbd-only']).blind_zone_free)
        for flags in (['--no-body-planning'],['--no-rgbd-only'],['--visited-radius-m','0'],
                      ['--height-policy','observed20']):
            self.assertFalse(session.arguments(flags).blind_zone_free)
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                session.arguments([*flags,'--blind-zone-free'])
        self.assertFalse(session.arguments(['--no-blind-zone-free']).blind_zone_free)

    @staticmethod
    def blind_grid(enabled=True):
        g=GridSensors('/tmp',measured_unknown=True,body_planning=True,blind_zone_free=enabled)
        g.node=Mock()
        g.node.count_publishers.return_value=1
        g.current=dict(grid=np.zeros((400,400),np.int8),stamp_ns=time.time_ns())
        return g

    def test_round_028_front_blind_cells_do_not_veto_retreat(self):
        # Recreate the 27 unknowns at the last recorded pose. No live I/O.
        old=self.blind_grid(False)
        g=self.blind_grid()
        pose=dict(visual(time.monotonic(),time.time()),xy_m=[.269185,-.024807],yaw_rad=5.600448)
        data=g.current['grid']
        for x,lo,hi in [(9,2,2),(10,-3,3),(11,-3,3),(12,-2,4),(13,-1,3)]:
            data[lo+200:hi+201,x+200]=-1
        old.current=g.current
        with self.assertRaises(CollisionBlocked): old.check_retreat(pose)
        g.check_retreat(pose)
        self.assertEqual(g.last_clearance['unknown'],27)
        self.assertEqual(g.last_clearance['unsupported'],0)
        for cmd in [(0,0),(0,100),(0,-100),(30,0),(-10,0)]:
            g.check(pose,cmd)
        self.assertEqual(np.count_nonzero(data==-1),27)
        for risk in (50,100):
            data[200,210]=risk
            with self.assertRaises(MeasuredBlock):g.check_retreat(pose)
            with self.assertRaises(MeasuredBlock):g.check(pose,(0,-100))
            self.assertEqual(g.last_clearance['measured_hit'],(10,0,risk))

    def test_shadow_and_padding_outside_seed_never_hide_measured_hits(self):
        g=self.blind_grid()
        p=dict(visual(time.monotonic(),time.time()),xy_m=[1.533,0.])
        data=g.current['grid']
        for cmd in [(0,0),(30,0),(0,100),(0,-100)]:
            padded=g.swept_cells(p,cmd,.6)
            body=g.swept_cells(p,cmd,.6,body_only=True)
            self.assertFalse(padded & g.seed)
            for x,y in [next(iter(padded-body)),(30,0)]:
                data[y+200,x+200]=-1
                g.check(p,cmd)
                for risk in (50,100):
                    data[y+200,x+200]=risk
                    with self.assertRaises(MeasuredBlock):g.check(p,cmd)
                data[y+200,x+200]=0
            if cmd!=(0,0):
                x,y=next(iter(body-g._footprints([(1.533,0.,0.)],body_only=True)))
                data[y+200,x+200]=-1
                with self.assertRaises(CollisionBlocked) as err:g.check(p,cmd)
                self.assertNotIsInstance(err.exception,MeasuredBlock)
                data[y+200,x+200]=0

    def test_new_rear_strip_unknown_is_not_retreat_evidence(self):
        g=self.blind_grid()
        pose=visual(time.monotonic(),time.time())
        strip=g.swept_cells(pose,(-10,0),7.)-g.footprint(0.,0.,0.)
        x,y=next(iter(strip))
        g.current['grid'][y+200,x+200]=-1
        with self.assertRaises(CollisionBlocked) as err:g.check_retreat(pose)
        self.assertNotIsInstance(err.exception,MeasuredBlock)
        self.assertEqual(g.last_clearance['first_unsupported'],(x,y))
        g.current['stamp_ns']-=500000000
        with self.assertRaises(StopProbe) as err:g.check_retreat(pose)
        self.assertNotIsInstance(err.exception,CollisionBlocked)

    def test_footprint_unknown_seed_and_rotation(self):
        sensors=GridSensors('/tmp')
        sensors.node=Mock()
        sensors.node.count_publishers.return_value=1
        data=np.full((400,400),-1,dtype=np.int8)
        sensors.current=dict(grid=data,stamp_ns=time.time_ns())
        p=visual(time.monotonic(),time.time())
        sensors.check(p,(0,0))
        self.assertTrue(sensors.checked_continuous_command(p,(30,0)))
        with self.assertRaises(CollisionBlocked): sensors.check(dict(p,xy_m=[1.,0.]),(30,0))
        data[200,205]=100
        with self.assertRaises(CollisionBlocked): sensors.check(p,(30,0))
        data[:]=0
        a=sensors.swept_cells(p,(0,100),.6)-sensors.footprint(0.,0.,0.)
        self.assertTrue(a)
        x,y=next(iter(a))
        data[y+200,x+200]=100
        sensors.check(p,(0,0))
        with self.assertRaises(CollisionBlocked): sensors.check(p,(0,100))
        sensors.current['stamp_ns']-=500000000
        with self.assertRaises(StopProbe):sensors.check(p,(0,0))
        sensors.node.count_publishers.return_value=2
        with self.assertRaises(StopProbe):sensors.grid()

    def test_grid_age_crossing_during_clearance_check(self):
        p=dict(visual(time.monotonic(),100.),visual_recovery=True)
        sensors=GridSensors('/tmp')
        sensors.node=Mock()
        sensors.node.count_publishers.return_value=1
        sensors.current=dict(grid=np.zeros((400,400),np.int8),stamp_ns=100000000000)
        with patch('real_world_test_example.rgbd_grid_navigation.time.time',side_effect=[100.399,100.401]):
            with self.assertRaises(GridTimingError) as err:
                sensors.checked_continuous_command(p,(0,100))
        self.assertTrue(err.exception.transient)
        for bad in (-1.,0.,100.5,float('inf'),float('nan')):
            with self.assertRaises(StopProbe) as fault:validate_grid_time(p,bad,100.4)
            self.assertNotIsInstance(fault.exception,PoseTimingError)

    def test_extended_recovery_waits_for_new_plan_and_bounds_repeated_delay(self):
        r=VisualRecovery(6)
        p=dict(visual(10.,100.),visual_recovery=True)
        r.grid_timeout(10.,p,GridTimingError(p,99.,100.),'follower')
        hold=dict(mode=0,reason='visual_recovery',id=12)
        feedback=Mock(last_motion_stamp=None,latest={0x221:(None,14.)})
        for i in range(3):
            t=14.+i*.1
            p.update(sequence=5+i,exposure_monotonic_s=t,collision_stamp_s=t+90.)
            self.assertTrue(r.hold(t,p,hold,False))
        self.assertEqual(r.status(hold,True,feedback,p),'visual_ready')
        path=dict(mode=1,reason='navigation',id=13)
        self.assertTrue(r.hold(14.22,p,path,False))
        self.assertFalse(r.hold(14.24,p,path,False))
        self.assertEqual(r.grid_completed,1)
        r.grid_timeout(15.,p,GridTimingError(p,104.,105.),'follower')
        r.grid_timeout(20.,p,GridTimingError(p,109.,110.),'follower')
        with self.assertRaisesRegex(StopProbe,'timed out'):r.hold(21.,p,hold,True)

    def test_brake_waits_for_new_grid_and_route_beyond_six_seconds(self):
        r=VisualRecovery(12)
        p=dict(visual(10.,100.),visual_recovery=True)
        r.after_brake(10.,p,100.)
        hold=dict(mode=0,reason='visual_recovery',id=12)
        feedback=Mock(last_motion_stamp=None,latest={0x221:(None,19.)})
        for i in range(8):
            t=18.+i*.1
            p.update(sequence=5+i,exposure_monotonic_s=t)
            if i>=5:p['collision_stamp_s']=t+90.
            self.assertTrue(r.hold(t,p,hold,False))
            if i<7:self.assertEqual(r.status(hold,True,feedback,p),'visual_timeout')
        self.assertEqual(r.status(hold,True,feedback,p),'visual_ready')
        interim=dict(mode=0,reason='visual_replan',id=13)
        self.assertTrue(r.hold(18.75,p,interim,False))
        self.assertIsNotNone(r.brake_after)
        path=dict(mode=1,reason='navigation',id=14)
        self.assertTrue(r.hold(18.8,p,path,False))
        self.assertIsNone(r.brake_after)
        self.assertFalse(r.hold(18.85,p,path,False))
        r.after_brake(19.,p,109.)
        r.after_brake(30.,p,120.)
        with self.assertRaisesRegex(StopProbe,'timed out'):r.hold(31.,p,hold,True)

    def test_recovery_deadline_not_extended_by_repeated_expiry(self):
        r=VisualRecovery()
        p=dict(visual(10.,100.),visual_recovery=True)
        for i in range(4):
            p.update(sequence=i+1,exposure_monotonic_s=10.+i)
            r.grid_timeout(10.+i,p,GridTimingError(p,99.,100.+i),'follower')
            if i<3:
                self.assertTrue(r.hold(10.+i,p,None,True))
        with self.assertRaisesRegex(StopProbe,'timed out'):r.hold(13.,p,None,True)
        self.assertEqual((r.grid_count,r.grid_completed),(1,0))
        disabled=dict(p,visual_recovery=False)
        with self.assertRaises(GridTimingError):
            VisualRecovery().grid_timeout(13.,disabled,GridTimingError(disabled,99.,103.),'footprint')

    def test_new_pose_alone_or_intermediate_hold_cannot_release_grid_stop(self):
        recovery=VisualRecovery()
        p=dict(visual(10.,100.),visual_recovery=True)
        recovery.grid_timeout(10.,p,GridTimingError(p,99.599,100.),'footprint')
        hold=dict(mode=0,reason='visual_recovery',id=5)
        feedback=Mock(last_motion_stamp=None,latest={0x221:(None,11.)})
        for i in range(3,10):
            p.update(sequence=i,exposure_monotonic_s=10.+i*.1,collision_stamp_s=99.99)
            self.assertTrue(recovery.hold(10.+i*.1,p,hold,False))
            self.assertEqual(recovery.status(hold,True,feedback,p),'visual_timeout')
        for i in range(10,13):
            p.update(sequence=i,exposure_monotonic_s=10.+i*.1,collision_stamp_s=100.+i*.1)
            self.assertTrue(recovery.hold(10.+i*.1,p,hold,False))
        self.assertEqual(recovery.status(hold,True,feedback,p),'visual_ready')
        interim=dict(mode=0,reason='visual_replan',id=6)
        self.assertTrue(recovery.hold(11.21,p,interim,False))
        self.assertEqual(recovery.status(interim,True,feedback,p),'')
        self.assertEqual(recovery.grid_completed,0)
        path=dict(mode=2,reason='initial_panorama',id=7)
        self.assertTrue(recovery.hold(11.22,p,path,False))
        self.assertFalse(recovery.hold(11.24,p,path,False))
        self.assertEqual((recovery.grid_count,recovery.grid_completed),(1,1))

    def test_initial_grid_wait_is_passive_and_cannot_hide_obstacles(self):
        p=dict(visual(time.monotonic(),time.time()),visual_recovery=True)
        sensors=Mock()
        sensors.pose.return_value=p
        io=Mock()
        sensors.check.side_effect=[GridTimingError(p,99.5,100.),None]
        check_starting_footprint(io,sensors,lambda:False,True)
        io.receive.assert_called_once()
        io.send.assert_not_called()
        sensors.check.side_effect=CollisionBlocked('occupied')
        with self.assertRaises(CollisionBlocked):
            check_starting_footprint(io,sensors,lambda:False,True)
        io.send.assert_not_called()

    def test_passive_grid_wait_handles_late_pose_but_rejects_bad_time(self):
        p=dict(visual(time.monotonic(),time.time()),visual_recovery=True)
        io,sensors=Mock(),Mock()
        sensors.pose.side_effect=[p,PoseTimingError(p,.516,.5),p]
        sensors.check.side_effect=[GridTimingError(p,99.5,100.),None]
        check_starting_footprint(io,sensors,lambda:False,True)
        self.assertEqual(io.receive.call_count,2)
        self.assertEqual(sensors.check.call_count,2)
        for enabled,age in ((False,.516),(True,-.1),(True,float('nan')),(True,2.1)):
            sensors.pose.side_effect=PoseTimingError(p,age,.5)
            with self.assertRaises(PoseTimingError):
                check_starting_footprint(io,sensors,lambda:False,enabled)
        self.assertEqual(io.receive.call_count,2)
        io.send.assert_not_called()
