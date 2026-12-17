"""Front-only tracking/mapping invariants with synthetic ranges; no hardware."""
import contextlib
import copy
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example import lidar_mapping_node, lidar_navigation, sensor_node
from real_world_test_example.action_executor_node import arguments
from real_world_test_example.action_sensors import ActionSensors
from real_world_test_example.laser_sector import beam_mask, mapping_ranges
from real_world_test_example.laser_tracking import LaserTracker, LiveLaserStream
from real_world_test_example.laser_registration import scan_cloud, LocalizationRejected, Cloud, register_pair, transform
from tests.unit.test_record_static_sensors import fixture
from tests.unit.test_environment_pose import pose


MOUNT = dict(parent_frame='base_link',translation_m=[.15875,.035,.25],yaw_rad=-.02373647782712288)


def room_scan(meta, x=0., y=0., yaw=0.):
    a=meta['angle_min_rad']+np.arange(682)*meta['angle_increment_rad']+yaw
    c,s=np.cos(a),np.sin(a)
    with np.errstate(divide='ignore'):
        dx=np.where(np.abs(c)<1e-8,np.inf,np.where(c>0,2.5-x,-1.-x)/c)
        dy=np.where(np.abs(s)<1e-8,np.inf,np.where(s>0,1.8-y,-1.5-y)/s)
        d=np.minimum(dx,dy)
    return np.rint(d*1000).astype(int).tolist()


class FrontSectorTests(unittest.TestCase):
    def test_sparse_front_view_recovers_motion_without_reusing_beams(self):
        rows=fixture();meta=rows[0];mask=beam_mask(meta,MOUNT)
        # Several short returns on three different room walls. Each has
        # five-beam centers, but not enough centers alone to register.
        keep=np.zeros(682,bool)
        for i in (158,192,232,285,355,409,485,525):keep[i:i+6]=True
        scans=[]
        for raw in (room_scan(meta),room_scan(meta,.01,-.004,.006)):
            raw=np.asarray(raw);raw[~keep]=0;raw[~mask]=1800
            scans.append(raw.tolist())
        options=dict(beam_mask=mask,min_samples=24)
        args=(scans[0],meta['angle_min_rad'],meta['angle_increment_rad'])
        with self.assertRaises(LocalizationRejected):scan_cloud(*args,**options)
        cloud=scan_cloud(*args,**options,sparse_surface_support=True)
        indices=np.rint((np.arctan2(cloud.points[:,1],cloud.points[:,0])-args[1])/args[2]).astype(int)
        self.assertEqual(len(indices),len(set(indices)))
        self.assertTrue(np.all(keep[indices-1]&keep[indices]&keep[indices+1]))
        tracker=LaserTracker(meta,scan_profile='front150',laser_mount=MOUNT,
            registration_profile='front150_navigation',keyframes=True)
        for row,raw in zip(rows[1:3],scans):
            result=tracker.update(dict(row,ranges_mm=raw),row['receive_monotonic_s'])
        self.assertGreater(result['surface_samples']['three_beam'],0)
        np.testing.assert_allclose(result['xy_m'],[.01,-.004],atol=.003)
        self.assertAlmostEqual(result['yaw_rad'],.006,delta=.002)

    def test_sparse_support_still_requires_structure_and_observable_motion(self):
        rows=fixture();meta=rows[0];a=meta['angle_min_rad']+np.arange(682)*meta['angle_increment_rad']
        for n in (3,6):
            raw=np.zeros(682,int)
            for i in range(240,450,12):raw[i:i+n]=np.rint(1600/np.cos(a[i:i+n]))
            tracker=LaserTracker(meta,scan_profile='front150',laser_mount=MOUNT,
                registration_profile='front150_navigation')
            with self.subTest(width=n),self.assertRaisesRegex(LocalizationRejected,
                    'surface samples' if n==3 else 'Degenerate'):
                for row in rows[1:3]:tracker.update(dict(row,ranges_mm=raw.tolist()),row['receive_monotonic_s'])
            with self.assertRaises(LocalizationRejected):tracker.sample(100.12)

    def test_navigation_registration_accepts_lower_overlap_without_dead_reckoning(self):
        from tests.unit.test_laser_registration import room
        previous=room(); points=previous.points.copy()
        keep=np.r_[np.arange(28),np.arange(100,128),np.arange(200,228)]
        other=np.ones(300,bool); other[keep]=False; points[other]+=[5,5]
        current=Cloud(points,previous.normals)
        with self.assertRaisesRegex(LocalizationRejected,'overlap'):
            register_pair(current,previous,quality_profile='front150_relaxed')
        result,q=register_pair(current,previous,quality_profile='front150_navigation')
        np.testing.assert_allclose(result,np.eye(3),atol=1e-8)
        self.assertAlmostEqual(q['overlap'],.28)
        wall=Cloud(previous.points[:100],previous.normals[:100])
        for source,target in [(wall,wall),(Cloud(previous.points+[4,4],previous.normals),previous)]:
            with self.assertRaises(LocalizationRejected):
                register_pair(source,target,quality_profile='front150_navigation')
        with self.assertRaises(LocalizationRejected):
            register_pair(previous,previous,initial=transform(.13),quality_profile='front150_navigation')
        with patch('real_world_test_example.laser_registration._fit',side_effect=[(transform(.03),{}),(transform(.03),{})]):
            with self.assertRaisesRegex(LocalizationRejected,'Bidirectional'):
                register_pair(previous,previous,quality_profile='front150_navigation')

    def test_navigation_profile_reaches_live_tracker_and_keeps_expiry(self):
        rows=fixture(); clock=[100.01]
        stream=LiveLaserStream(clock=lambda:clock[0],scan_profile='front150',laser_mount=MOUNT,
                               registration_profile='front150_navigation')
        stream.feed((json.dumps(rows[0])+'\n').encode())
        for row in rows[1:3]:
            row['ranges_mm']=room_scan(rows[0]); clock[0]=row['receive_monotonic_s']+.01
            stream.feed((json.dumps(row)+'\n').encode())
        self.assertEqual(stream.records[-1]['registration_profile'],'front150_navigation')
        clock[0]+=.21
        with self.assertRaises(LocalizationRejected):stream.check_fresh()
        with self.assertRaises(ValueError):LaserTracker(rows[0],registration_profile='front150_navigation')

    def test_saved_replay_is_bounded_and_keeps_quality_provenance(self):
        from real_world_test_example.replay_front150 import replay
        from tests.unit.test_record_static_sensors import encode
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'scan.jsonl';rows=fixture()
            for row in rows[1:-1]:row['ranges_mm']=room_scan(rows[0])
            path.write_bytes(encode(rows));result=replay(path)
            self.assertTrue(result['completed']);self.assertEqual(result['accepted_scans'],50)
            self.assertFalse(result['opens_device']);self.assertFalse(result['live_freshness_verified'])
            self.assertEqual(result['poses'][-1]['registration_profile'],'front150_relaxed')
            self.assertIn('laser_registration.py',result['source_sha256'])
            path.write_bytes(encode(rows[:-2]))
            with self.assertRaises(ValueError):replay(path)

    def test_relaxed_profile_accepts_sparse_observable_geometry_but_bounds_jumps(self):
        from tests.unit.test_laser_registration import room,observe
        all_points=room();indices=np.r_[np.arange(0,100,10),np.arange(100,200,10),np.arange(200,300,10)]
        previous=Cloud(all_points.points[indices],all_points.normals[indices])
        current=observe(previous,transform(.015,-.01,.01))
        with self.assertRaises(LocalizationRejected):register_pair(current,previous)
        result,quality=register_pair(current,previous,quality_profile='front150_relaxed')
        np.testing.assert_allclose(result,transform(.015,-.01,.01),atol=1e-5)
        self.assertEqual(quality['quality_profile'],'front150_relaxed')
        with self.assertRaises(LocalizationRejected):
            register_pair(current,previous,initial=transform(.13),quality_profile='front150_relaxed')
        with patch('real_world_test_example.laser_registration._fit',side_effect=[(transform(.02),{}),(transform(.02),{})]):
            with self.assertRaisesRegex(LocalizationRejected,'Bidirectional'):
                register_pair(current,previous,quality_profile='front150_relaxed')
        meta=fixture()[0]
        self.assertEqual(LaserTracker(meta).registration_profile,'strict')
        self.assertEqual(LaserTracker(meta,scan_profile='front150',laser_mount=MOUNT).registration_profile,'front150_relaxed')
        self.assertEqual(LaserTracker(meta,scan_profile='front150',laser_mount=MOUNT,registration_profile='strict').registration_profile,'strict')

    def test_robot_heading_mount_and_exact_boundaries(self):
        meta=fixture()[0]; mask=beam_mask(meta,MOUNT)
        angles=meta['angle_min_rad']+np.arange(682)*meta['angle_increment_rad']+MOUNT['yaw_rad']
        np.testing.assert_array_equal(mask,np.abs(angles)<=math.radians(75))
        self.assertIn(mask.sum(),(426,427))
        self.assertFalse(mask[0]);self.assertFalse(mask[-1]);self.assertTrue(mask[340])
        mount=dict(MOUNT,yaw_rad=math.radians(75)-meta['angle_min_rad']-500*meta['angle_increment_rad'])
        edge=beam_mask(meta,mount);self.assertTrue(edge[500]);self.assertFalse(edge[501])
        for bad in (dict(MOUNT,yaw_rad=math.pi/2),dict(MOUNT,parent_frame='camera'),None):
            with self.assertRaises(ValueError):beam_mask(meta,bad)
        self.assertTrue(beam_mask(meta,None,'full').all())

    def test_invalid_returns_and_excluded_beams_do_not_become_free(self):
        meta=fixture()[0];raw=[2000]*682
        raw[340:345]=[0,6,19,5601,20]
        ranges,valid=mapping_ranges(raw,meta,MOUNT)
        self.assertFalse(valid[340:344].any());self.assertTrue(valid[344])
        self.assertEqual(ranges[0],2.);self.assertFalse(valid[0])
        for bad in ([True]*682,[1.5]*682,[-1]*682,[262144]*682,[1]*681):
            with self.assertRaises(ValueError):mapping_ranges(bad,meta,MOUNT)

    def test_tracking_known_motion_and_ignores_changed_side_returns(self):
        rows=fixture();meta=rows[0];mask=beam_mask(meta,MOUNT)
        raw=room_scan(meta)
        other=np.asarray(raw);other[~mask]=40
        a=scan_cloud(raw,meta['angle_min_rad'],meta['angle_increment_rad'],beam_mask=mask)
        b=scan_cloud(other,meta['angle_min_rad'],meta['angle_increment_rad'],beam_mask=mask)
        np.testing.assert_array_equal(a.points,b.points);np.testing.assert_array_equal(a.normals,b.normals)
        # Raycast two actual views rather than transform an already sampled cloud.
        tracker=LaserTracker(meta,scan_profile='front150',laser_mount=MOUNT,
            resolve_small_cycles=True,allow_resolution_fallback=True)
        rows[1]['ranges_mm']=raw;rows[2]['ranges_mm']=room_scan(meta,.015,-.007,.012)
        tracker.update(rows[1],100.01);out=tracker.update(rows[2],100.11)
        np.testing.assert_allclose(out['xy_m'],[.015,-.007],atol=.002)
        self.assertAlmostEqual(out['yaw_rad'],.012,delta=.002)
        self.assertEqual(out['scan_profile'],'front150')

    def test_single_wall_still_rejected_not_silently_dead_reckoned(self):
        rows=fixture();meta=rows[0]
        a=meta['angle_min_rad']+np.arange(682)*meta['angle_increment_rad']
        raw=np.zeros(682,int);valid=np.abs(a)<math.radians(60)
        raw[valid]=np.rint(1500/np.cos(a[valid])).astype(int)
        tracker=LaserTracker(meta,scan_profile='front150',laser_mount=MOUNT)
        for r in rows[1:3]:r['ranges_mm']=raw.tolist()
        tracker.update(rows[1],100.01)
        with self.assertRaises(LocalizationRejected):tracker.update(rows[2],100.11)
        with self.assertRaises(LocalizationRejected):tracker.sample(100.11)

    def packet(self):
        rows=fixture();s=rows[2];s['ranges_mm']=room_scan(rows[0])
        p=dict(pose(90,x=1.,y=2.,sequence=1,mono=100.1,wall=1000.1),scan_profile='front150')
        return dict(metadata=rows[0],scan=s,pose=p,scan_profile='front150',session_id='laser')

    def test_ros_scan_preserves_origin_rotates_bearing_once_and_marks_unknown(self):
        data=self.packet();g=lidar_mapping_node.scan_geometry(data,MOUNT,100.12,1000.12)
        np.testing.assert_allclose(g['origin'],[1-.035,2+.15875])
        self.assertAlmostEqual(g['angle_min'],data['metadata']['angle_min_rad']+MOUNT['yaw_rad'])
        valid=beam_mask(data['metadata'],MOUNT)
        self.assertTrue(np.isnan(g['ranges'][~valid]).all())
        self.assertTrue(np.isfinite(g['ranges'][valid]).all())
        self.assertEqual(data['scan']['ranges_mm'][0],room_scan(data['metadata'])[0])

    def test_stale_mismatched_or_wrong_pose_source_cannot_publish(self):
        for mutate in (lambda d:d.update(scan_profile='full'),lambda d:d['pose'].update(source='rgbd'),
                       lambda d:d['pose'].update(sequence=2),lambda d:d['scan'].update(receive_wall_s=999.),
                       lambda d:d['pose'].update(receive_monotonic_s=99.)):
            data=self.packet();mutate(data)
            with self.assertRaises((ValueError,RuntimeError)):lidar_mapping_node.scan_geometry(data,MOUNT,100.12,1000.12)

    def test_map_reloads_aged_snapshot_without_publishing_it(self):
        old=self.packet(); fresh=copy.deepcopy(old)
        fresh['scan'].update(index=2,receive_wall_s=1000.3,receive_monotonic_s=100.3)
        fresh['pose'].update(sequence=2,receive_wall_s=1000.3,receive_monotonic_s=100.3)
        receiver=Mock(session='laser',source='lidar',status=fresh['pose']);refreshes=[]
        with patch.object(Path,'read_text',side_effect=[json.dumps(old),json.dumps(fresh)]) as read, \
             patch('time.monotonic',return_value=100.31),patch('time.time',return_value=1000.31):
            g=lidar_mapping_node.latest_geometry(Path('/unused'),MOUNT,receiver,refreshes)
        self.assertEqual(g['pose']['sequence'],2);self.assertEqual(read.call_count,2)
        self.assertEqual(receiver.sample.call_count,2)
        self.assertEqual(refreshes[0]['sequence'],1)
        self.assertGreater(refreshes[0]['age_s'],.2)

    def test_map_uses_single_atomic_generation_instead_of_second_file(self):
        data=self.packet()
        receiver=Mock(session='laser',source='lidar',status=data['pose'],snapshot=data)
        with patch.object(Path,'read_text',side_effect=AssertionError('second generation read')), \
             patch('time.monotonic',return_value=100.12),patch('time.time',return_value=1000.12):
            result=lidar_mapping_node.latest_geometry(Path('/unused'),MOUNT,receiver,[])
        self.assertEqual(result['pose']['sequence'],data['scan']['index'])

    def test_map_refresh_is_bounded_and_never_retries_identity_or_future_errors(self):
        old=self.packet();receiver=Mock(session='laser',source='lidar',status=old['pose'])
        cases=[(old,100.31,2)]
        wrong=copy.deepcopy(old);wrong['pose']['sequence']=7;cases.append((wrong,100.31,1))
        wrong=copy.deepcopy(old);wrong['session_id']='other';cases.append((wrong,100.31,1))
        cases.append((old,100.,1))
        for data,now,calls in cases:
            with self.subTest(now=now,calls=calls),patch.object(Path,'read_text',return_value=json.dumps(data)) as read, \
                 patch('time.monotonic',return_value=now),patch('time.time',return_value=1000.31):
                with self.assertRaises((ValueError,RuntimeError)):
                    lidar_mapping_node.latest_geometry(Path('/unused'),MOUNT,receiver,[])
                self.assertEqual(read.call_count,calls)

    def test_collision_worker_only_front_returns_and_no_camera_dependency(self):
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp);data=self.packet()
            data['pose'].update(xy_m=[0.,0.],yaw_rad=0.)
            (path/'laser-mount.json').write_text(json.dumps(MOUNT))
            (path/'laser-scan.json').write_text(json.dumps(data))
            receiver=Mock(session='laser',status=data['pose'])
            with patch('real_world_test_example.action_sensors.EnvironmentReceiver',return_value=receiver):
                sensors=ActionSensors(path,None,collision_source='lidar-plane',scan_profile='front150',padding=.08)
            sensors.quit=Mock();sensors.quit.is_set.side_effect=[False,True]
            with patch('time.time',return_value=1000.12),patch('time.monotonic',return_value=100.12),patch(
                    'real_world_test_example.action_sensors.urlopen',side_effect=AssertionError('camera used')):
                sensors._run()
            self.assertIsNone(sensors.error)
            self.assertFalse(sensors.scene.cells(np.array([[-.8,0.],[0.,1.]])) & sensors.scene.free)
            # Missing or full-scan pose cannot be mixed into this profile.
            data['pose']['scan_profile']='full';(path/'laser-scan.json').write_text(json.dumps(data))
            sensors.quit.is_set.side_effect=[False,True];sensors._run()
            self.assertIn('profile',sensors.error)

    def test_collision_worker_keeps_old_timestamp_during_backlog_then_installs_fresh_scan(self):
        from real_world_test_example.action_execution import PoseTimingError
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp);(path/'laser-mount.json').write_text(json.dumps(MOUNT))
            first=self.packet();first['pose'].update(registration_profile='front150_navigation')
            second=copy.deepcopy(first)
            second['pose'].update(sequence=2,receive_monotonic_s=100.5,receive_wall_s=1000.5)
            second['scan'].update(index=2,receive_monotonic_s=100.5,receive_wall_s=1000.5)
            receiver=Mock(session='laser',source='lidar',snapshot=first,status=first['pose'])
            with patch('real_world_test_example.action_sensors.EnvironmentReceiver',return_value=receiver):
                sensors=ActionSensors(path,None,collision_source='lidar-plane',scan_profile='front150',padding=.08)
            clock=[100.12];calls=[0]
            def sample():
                calls[0]+=1
                if calls[0]==2:
                    clock[0]=100.4
                    raise PoseTimingError(first['pose'],.3,.2)
                if calls[0]==3:
                    self.assertEqual(sensors.latest['sequence'],1)
                    clock[0]=100.52;receiver.snapshot=second;receiver.status=second['pose']
            receiver.sample.side_effect=sample
            sensors.quit=Mock();sensors.quit.is_set.side_effect=[False,False,False,True]
            with patch('time.monotonic',side_effect=lambda:clock[0]),patch('time.time',side_effect=lambda:clock[0]+900):
                sensors._run()
            self.assertIsNone(sensors.error)
            self.assertEqual(sensors.pose()['sequence'],2)
            self.assertEqual(sensors.scene.scan_stamp,1000.5)
            sensors.quit.wait.assert_called_once_with(.01)

    def test_new_defaults_are_offline_and_laser_only(self):
        for module in (lidar_navigation,lidar_mapping_node):
            with contextlib.redirect_stdout(io.StringIO()) as out:
                self.assertEqual(module.main([]),0)
            self.assertFalse(json.loads(out.getvalue())['opens_device'])
        a=arguments([]);self.assertEqual(a.scan_profile,'front150');self.assertEqual(a.collision_source,'lidar-plane')
        self.assertTrue(sensor_node.arguments(['--camera-only']).camera_only)
        with contextlib.redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            sensor_node.arguments(['--camera-only','--odometry-source','can-diagnostic'])


if __name__=='__main__':unittest.main()
