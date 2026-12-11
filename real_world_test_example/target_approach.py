"""Finite approach to an already verified target, with lidar-only control.

This is the direct approach experiment, not a replacement for shared ObjectNav
exploration/review. No device access unless --execute; no new model/cloud calls.
"""
import argparse
import fcntl
import hashlib
import json
import math
from pathlib import Path
import signal
import tempfile
import threading
import time

import numpy as np

from .action_execution import StopProbe, motion_payload, validate_pose
from .action_executor_node import ActionCanIO, CommandWatchdog
from .action_sensors import ActionSensors
from .environment_pose import relative_motion
from .laser_registration import register_pair, scan_cloud, transform, POLICIES
from .laser_sector import beam_mask
from .probe_sensors import ProbeSensors
from . import tracer_move_10cm as can


class ApproachGuard:
    def __init__(self, goal, pose, wheels, now, *, max_distance=1.):
        validate_pose(pose,now)
        if not math.isfinite(max_distance) or not 1. <= max_distance <= 1.2:
            raise StopProbe('Approach distance ceiling must be 1..1.2 m')
        self.max_distance=max_distance
        self.goal=np.asarray(goal,float)
        if self.goal.shape!=(2,) or not np.isfinite(self.goal).all():raise StopProbe('Invalid approach goal')
        self.origin=dict(pose)
        path=self.goal-np.asarray(pose['xy_m'])
        self.length=float(np.linalg.norm(path))
        if not .03<=self.length<=self.max_distance:
            raise StopProbe(f'Goal must be 3 cm to {self.max_distance:g} m from the observed start')
        self.direction=path/self.length
        heading=math.atan2(path[1],path[0])-pose['yaw_rad']
        if abs(math.atan2(math.sin(heading),math.cos(heading)))>math.radians(12):
            raise StopProbe('Direct approach requires goal within 12 degrees ahead')
        self.started=self.tick=self.progress_time=now
        self.previous=(0,0);self.integral=np.zeros(2)
        self.previous_wheels=wheels;self.wheel_travel=np.zeros(2)
        self.best=0.;self.sequence=pose['sequence']

    def measure(self,pose,now):
        validate_pose(pose,now)
        relative_motion(self.origin,pose)  # Reject source/session changes.
        if pose['sequence']<self.sequence:raise StopProbe('Pose sequence regressed')
        self.sequence=pose['sequence']
        delta=np.asarray(pose['xy_m'])-self.origin['xy_m']
        progress=float(delta@self.direction)
        lateral=float(np.cross(self.direction,delta))
        remaining=float(np.linalg.norm(self.goal-np.asarray(pose['xy_m'])))
        yaw=pose['yaw_rad']-self.origin['yaw_rad']
        if not -.02<=progress<=min(self.max_distance+.02,self.length+.03) or abs(lateral)>.10 or abs(yaw)>math.radians(18):
            raise StopProbe('Approach left bounded forward corridor')
        return dict(source=pose['source'],progress_m=progress,lateral_m=lateral,remaining_m=remaining,
                    yaw_change_deg=math.degrees(yaw),xy_m=list(pose['xy_m']))

    def command(self,pose,wheels,now):
        dt=now-self.tick
        if not 0<=dt<=.10 or now-self.started>=45:raise StopProbe('Approach control delay or 45-second deadline')
        self.tick=now;self.integral+=np.abs(self.previous)*dt/1000
        self.wheel_travel+=np.abs([can.delta32(v,old) for v,old in zip(wheels,self.previous_wheels)])
        self.previous_wheels=wheels
        if (self.integral[0]>self.max_distance+.10 or self.integral[1]>math.radians(35)
                or max(self.wheel_travel)>(self.max_distance+.40)*1000):
            raise StopProbe('Independent approach command/wheel budget exceeded')
        result=self.measure(pose,now)
        if self.length-result['progress_m']<=.012 and abs(result['lateral_m'])<=.03:
            self.previous=(0,0);return self.previous,result
        if result['progress_m']>=self.best+.002:
            self.best=result['progress_m'];self.progress_time=now
        if now-self.progress_time>2.:raise StopProbe('No environmental progress; no retry')
        # Track the approach line, not the bearing to an almost coincident point:
        # chasing that bearing would demand a sharp turn in the last centimetres.
        error=math.atan2(self.direction[1],self.direction[0])-pose['yaw_rad']
        error=math.atan2(math.sin(error),math.cos(error))
        if abs(error)>math.radians(25):raise StopProbe('Goal heading diverged')
        desired=(10 if self.length-result['progress_m']<.04 else 30,
                 int(round(np.clip(.8*error-1.5*result['lateral_m'],-.06,.06)*1000)))
        self.previous=tuple(int(np.clip(want,old-step,old+step)) for want,old,step in zip(desired,self.previous,(5,20)))
        return self.previous,result


def load_plan(path):
    plan=json.loads(Path(path).read_text())
    if (plan.get('schema')!=1 or plan.get('target_semantically_confirmed') is not True
            or plan.get('stand_off_m')!=.5 or plan.get('initial_clearance_m')!=.4):
        raise ValueError('Expected scoped verified-target, 50 cm stop and 40 cm starting-clearance plan')
    for key in ('reference_scan','semantic_review'):
        item=plan[key];raw=Path(item['path']).read_bytes()
        if hashlib.sha256(raw).hexdigest()!=item['sha256']:raise ValueError('Frozen evidence changed: '+key)
        plan[key+'_data']=json.loads(raw)
    if plan['semantic_review_data'].get('decision')!='confirmed':raise ValueError('Target was not confirmed')
    for name in ('goal_reference_xy_m','plane_normal_reference_xy','plane_point_reference_xy_m'):
        if np.asarray(plan[name]).shape!=(2,) or not np.isfinite(plan[name]).all():raise ValueError('Invalid goal geometry')
    normal=np.asarray(plan['plane_normal_reference_xy'])
    if abs(np.linalg.norm(normal)-1)>1e-6:raise ValueError('Invalid support-plane normal')
    clearance=float((np.asarray(plan['plane_point_reference_xy_m'])-plan['goal_reference_xy_m'])@normal)-.21375
    if abs(clearance-.5)>.001:raise ValueError('Goal does not preserve requested support distance')
    return plan


def anchor_goal(plan,live,scan_profile='full'):
    """Relocalize the frozen RGB-D target using a fresh, independent laser fit."""
    reference=plan['reference_scan_data'];meta=reference['metadata']
    for key in ('angle_min_rad','angle_increment_rad','count','model'):
        if live['metadata'][key]!=meta[key]:raise StopProbe('Reference scanner geometry changed')
    if live.get('scan_profile','full') != scan_profile:
        raise StopProbe('Anchor and live scan profiles differ')
    beams=beam_mask(meta,plan['laser_mount'],scan_profile)
    quality_profile='front150_relaxed' if scan_profile=='front150' else 'strict'
    cloud=lambda row:scan_cloud(row['ranges_mm'],meta['angle_min_rad'],meta['angle_increment_rad'],
        beam_mask=beams,min_samples=POLICIES[quality_profile].min_samples)
    alignment,quality=register_pair(cloud(live['scan']),cloud(reference['scan']),
        resolve_small_cycles=True,allow_resolution_fallback=True,quality_profile=quality_profile)
    mount=plan['laser_mount'];ex=transform(*mount['translation_m'][:2],mount['yaw_rad'])
    pose=live['pose']
    reference_from_origin=ex@alignment@np.linalg.inv(ex)@np.linalg.inv(transform(*pose['xy_m'],pose['yaw_rad']))
    origin_from_reference=np.linalg.inv(reference_from_origin)
    goal=(origin_from_reference@[*plan['goal_reference_xy_m'],1.])[:2]
    point=(origin_from_reference@[*plan['plane_point_reference_xy_m'],1.])[:2]
    normal=origin_from_reference[:2,:2]@plan['plane_normal_reference_xy']
    return goal,point,normal,dict(quality=quality,reference_from_origin=reference_from_origin.tolist())


def execute_guard(io,collision,guard,*,cancelled=lambda:False):
    watchdog=CommandWatchdog(io);watchdog.start()
    result=dict(reached=False,nonzero_command_sent=False)
    try:
        while True:
            tick=time.monotonic()
            if cancelled() or io.cancelled:raise StopProbe('Approach cancelled')
            io.receive(0);io.feedback.check(time.monotonic(),commanded=True)
            pose=collision.pose();command,measured=guard.command(pose,io.feedback.wheels(),time.monotonic())
            result['measurement']=measured
            if command==(0,0):break
            collision.check(pose,command)
            if cancelled():raise StopProbe('Cancelled before command')
            watchdog.send(*command);result['nonzero_command_sent']=True
            time.sleep(max(0.,.02-(time.monotonic()-tick)))
        result['reached']=True
    except Exception as exc:
        result['error']=type(exc).__name__+': '+str(exc)
        watchdog.trip(result['error'])
    finally:
        watchdog.close();result['stop']=can.stop_and_check(io)
        if not result['stop']['stationary_feedback_verified']:result['reached']=False
    if result['reached']:
        try:
            first=collision.pose();result['measurement']=guard.measure(first,time.monotonic())
            if result['measurement']['remaining_m']>.035:raise StopProbe('Final goal distance exceeded')
            started=time.monotonic()
            while time.monotonic()-started<.5:
                if cancelled():raise StopProbe('Cancelled during stop check')
                io.receive(.02);io.feedback.check(time.monotonic(),stationary=True)
                current=collision.pose();validate_pose(current,time.monotonic())
                delta=relative_motion(first,current)
                if delta['displacement_m']>.02 or abs(delta['angle_deg'])>1.:
                    raise StopProbe('Environmental stop not verified')
            result['environmental_stop_verified']=True
        except Exception as exc:
            result['reached']=False;result['error']=str(exc)
    return result


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute',action='store_true');parser.add_argument('--plan',type=Path,required=True)
    parser.add_argument('--output',type=Path);parser.add_argument('--laser-self-mask',type=Path)
    parser.add_argument('--scan-profile',choices=('front150','full'),default='front150')
    args=parser.parse_args(argv);plan=load_plan(args.plan)
    if not args.execute:
        print(json.dumps(dict(mode='offline-plan',target=plan['target'],starts_motion=False,
            max_forward_m=1.,max_linear_m_s=.03,max_angular_rad_s=.06,motion_timeout_s=45,
            stand_off_m=.5,collision_source='lidar-plane',scan_profile=args.scan_profile,initial_clearance_m=.4,
            goal_reference_xy_m=plan['goal_reference_xy_m']),ensure_ascii=False));return 0
    if args.output is None or args.laser_self_mask is None:parser.error('--execute needs new output and confirmed support mask')
    from .can_odometry import interface_info
    from .tracer_turn_10deg import require_idle_commands
    args.output.mkdir(parents=True,exist_ok=False)
    report=dict(reached=False,nonzero_command_sent=False,controller='cached-target-direct-approach',target=plan['target'],
        localization_source='lidar',collision_source='lidar-plane',scan_profile=args.scan_profile,rgbd_role='cached verified target and support geometry; recording only',
        cloud_calls=0,shared_objectnav_fsm=False,plan_sha256=hashlib.sha256(args.plan.read_bytes()).hexdigest(),
        source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in Path(__file__).parent.glob('*.py')})
    io=owned=collision=lock=None;handlers={};cancel=threading.Event()
    try:
        owned=ProbeSensors(args.output,resolve_small_cycles=True,allow_resolution_fallback=True,
            revolution=True,close_revolution=False,target=plan['target'],max_keyframe_scans=10,scan_profile=args.scan_profile)
        binary,digest=owned.validate_laser_binary()
        report['laser_executable']=dict(path=str(binary),sha256=digest)
        if json.loads((args.output/'laser-mount.json').read_text())!=plan['laser_mount']:
            raise StopProbe('Frozen laser mounting differs from current mounting')
        report['laser_self_mask_sha256']=hashlib.sha256(args.laser_self_mask.read_bytes()).hexdigest()
        lock=(Path(tempfile.gettempdir())/'apexnav-tracer-can0.lock').open('a')
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        can.validate_interface(interface_info());require_idle_commands()
        io=ActionCanIO()
        for sig in (signal.SIGINT,signal.SIGTERM):handlers[sig]=signal.signal(sig,lambda *_:cancel.set())
        owned.start_camera();owned.start_laser()
        started=time.monotonic()
        while True:
            if cancel.is_set() or time.monotonic()-started>4:raise StopProbe('Cancelled or sensor startup expired')
            io.receive(.02)
            try:pose=owned.laser_pose()
            except LookupError:continue
            if pose['sequence']>=5 and time.monotonic()-started>=2:break
        io.feedback.check(time.monotonic(),stationary=True)
        live=json.loads((args.output/'laser-scan.json').read_text())
        goal,plane,normal,alignment=anchor_goal(plan,live,args.scan_profile)
        report.update(goal_world_xy_m=goal.tolist(),anchor=alignment)
        collision=ActionSensors(args.output,None,collision_source='lidar-plane',padding=.08,
            initial_clearance=.4,self_mask=args.laser_self_mask,scan_profile=args.scan_profile)
        collision.start();started=time.monotonic()
        while collision.scene.scan_stamp is None:
            if cancel.is_set() or time.monotonic()-started>2:raise StopProbe('Collision startup expired')
            if collision.error:raise StopProbe(collision.error)
            io.receive(.02)
        pose=collision.pose();collision.check(pose,(0,0))
        guard=ApproachGuard(goal,pose,io.feedback.wheels(),time.monotonic())
        # Complete all read-only geometry checks before enabling CAN control.
        if cancel.is_set():raise StopProbe('Cancelled before CAN enable')
        io.send(0x111,motion_payload(0,0))
        if io.feedback.latest[0x211][0][1]==0:
            io.send(0x421,bytes([1])+bytes(7));started=time.monotonic()
            while io.feedback.latest[0x211][0][1]!=1:
                if cancel.is_set() or time.monotonic()-started>.8:raise StopProbe('Control acknowledgement missing')
                io.send(0x111,motion_payload(0,0));io.receive(.02)
                io.feedback.check(time.monotonic(),stationary=True)
        # The first controller tick starts after the bounded mode transition.
        guard=ApproachGuard(goal,collision.pose(),io.feedback.wheels(),time.monotonic())
        report.update(execute_guard(io,collision,guard,cancelled=cancel.is_set))
        if report['reached']:
            pose=collision.pose()
            report['estimated_support_clearance_m']=float((plane-np.asarray(pose['xy_m']))@normal)-.21375
            if not .45<=report['estimated_support_clearance_m']<=.56:
                raise StopProbe('Final support clearance outside 45..56 cm')
    except Exception as exc:
        report['reached']=False;report['error']=type(exc).__name__+': '+str(exc)
    finally:
        if io is not None:
            report['final_stop']=can.stop_and_check(io)
            if not report['final_stop']['stationary_feedback_verified']:report['reached']=False
            io.sock.close();(args.output/'can-events.json').write_text(json.dumps(io.events)+'\n')
        if collision is not None:collision.close()
        if owned is not None:
            report['sensors']=owned.close()
            summary=report['sensors'].get('laser_summary') or {}
            if not summary.get('sensor_idle') or not summary.get('stop_acknowledged'):report['reached']=False
        if lock is not None:lock.close()
        for sig,handler in handlers.items():signal.signal(sig,handler)
        (args.output/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(report,ensure_ascii=False));return 0 if report['reached'] else 1


if __name__=='__main__':raise SystemExit(main())
