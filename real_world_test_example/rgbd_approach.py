"""Finite approach to a verified target using RGB-D only, with no laser startup.

Preparing/checking a plan is offline. --execute requires a fresh supervised
experiment confirmation; it is never implied by an earlier finished run.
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

import cv2
import numpy as np
from PIL import Image

from .action_execution import StopProbe, motion_payload
from .action_executor_node import ActionCanIO
from .rgbd_odometry import Features, recorded_frame, register_features
from .rgbd_sensors import RgbdSensors
from .target_approach import ApproachGuard, execute_guard
from .target_perception import evidence_images
from . import tracer_move_10cm as can


def evidence(path):
    path = Path(path).resolve()
    return dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def distance_ceiling(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not 1. <= value <= 1.2:
        raise ValueError('RGB-D forward ceiling must be explicitly bounded to 1..1.2 m')
    return float(value)


def prepare_plan(directory, calibration, output, *, max_forward_m=1.):
    directory = Path(directory)
    perception = json.loads((directory/'result.json').read_text())
    if len(perception['objects']) != 1:
        raise ValueError('Direct approach requires one explicitly verified object')
    plan = dict(schema='rgbd-approach-v1', target=perception['target'], object_index=0,
        stand_off_m=.5, initial_front_m=.6, initial_sides_m=.4,
        max_forward_m=distance_ceiling(max_forward_m),
        reference_rgbd=evidence(directory/'input.npz'), perception=evidence(directory/'result.json'),
        semantic_review=evidence(directory/'description-review/result.json'), calibration=evidence(calibration),
        images=[evidence(directory/f'evidence-0-{i}.png') for i in range(2)])
    with Path(output).open('x') as stream:
        stream.write(json.dumps(plan, ensure_ascii=False, indent=2)+'\n')
    load_plan(output)


def load_plan(path):
    plan = json.loads(Path(path).read_text())
    if (plan.get('schema') != 'rgbd-approach-v1' or plan.get('stand_off_m') != .5
            or plan.get('initial_front_m') != .6 or plan.get('initial_sides_m') != .4):
        raise ValueError('Expected RGB-D-only plan with scoped 50 cm stand-off and 60/40 cm initial clearance')
    plan['max_forward_m'] = distance_ceiling(plan.get('max_forward_m', 1.))
    for key in ('reference_rgbd', 'perception', 'semantic_review', 'calibration'):
        item = plan[key]
        if evidence(item['path'])['sha256'] != item['sha256']:
            raise ValueError('Frozen RGB-D evidence changed: '+key)
    review = json.loads(Path(plan['semantic_review']['path']).read_text())
    perception = json.loads(Path(plan['perception']['path']).read_text())
    if (review.get('decision') != 'confirmed' or review.get('answer', {}).get('quality') != 'adequate'
            or perception.get('target') != plan['target'] or review.get('target') != plan['target']):
        raise ValueError('Target semantic evidence is not confirmed or mismatched')
    point = perception['objects'][plan['object_index']]['optical_median_xyz_m']
    if np.asarray(point).shape != (3,) or not np.isfinite(point).all() or not .2 < point[2] < 4.8:
        raise ValueError('Invalid metric RGB-D target point')
    plan['target_optical_m'] = point
    plan['reference_frame'] = recorded_frame(plan['reference_rgbd']['path'])
    # Bind the confirmed images to this exact RGB-D frame/object, not merely a
    # nearby file carrying a confirmed flag from another candidate.
    expected = evidence_images(plan['reference_frame']['rgb'], perception['objects'][plan['object_index']]['box'])
    if len(plan['images']) != 2 or review.get('image_sha256s') != [i['sha256'] for i in plan['images']]:
        raise ValueError('Semantic review does not refer to the frozen RGB-D candidate')
    for item, pixels in zip(plan['images'], expected):
        if (evidence(item['path'])['sha256'] != item['sha256']
                or not np.array_equal(np.asarray(Image.open(item['path'])), pixels)):
            raise ValueError('Reviewed image differs from the RGB-D candidate')
    return plan


def support_goal(world_from_reference, frame, target_optical, origin_xy, *, max_forward_m=1.):
    """Use measured support points near the semantic object, not old laser XY."""
    ceiling = distance_ceiling(max_forward_m)
    target = (world_from_reference@[*target_optical, 1.])[:3]
    path = target[:2]-origin_xy
    distance = np.linalg.norm(path)
    if not .8 < distance < 3.:
        raise StopProbe('Verified target outside bounded RGB-D approach range')
    direction = path/distance
    depth = frame['depth']
    yy, xx = np.nonzero(np.isfinite(depth) & (depth > .2) & (depth < 4.8))
    if len(xx) < 300:
        raise StopProbe('Insufficient RGB-D furniture support points')
    rays = cv2.undistortPoints(np.column_stack((xx, yy)).astype(float)[:, None],
                              frame['intrinsic'], frame['distortion']).reshape(-1, 2)
    optical = np.column_stack((rays*depth[yy, xx, None], depth[yy, xx]))
    points = optical@world_from_reference[:3, :3].T+world_from_reference[:3, 3]
    delta = points[:, :2]-target[:2]
    near = ((points[:, 2] >= .45) & (points[:, 2] <= 1.0)
            & (np.abs(delta@[-direction[1], direction[0]]) < .35)
            & (delta@direction > -.6) & (delta@direction < .1))
    if np.count_nonzero(near) < 300:
        raise StopProbe('Insufficient RGB-D furniture support points')
    support_distance = float(np.quantile((points[near, :2]-origin_xy)@direction, .01))
    plane = origin_xy+direction*support_distance
    travel = support_distance-.5-.21375
    # A marginally farther live alignment may stop up to 5 cm early, while
    # preserving the explicitly scoped experiment ceiling and ~50 cm stand-off.
    if travel > ceiling+.049:
        raise StopProbe(f'RGB-D goal requires more than the {ceiling:g} m bounded approach')
    goal = origin_xy+direction*min(travel, ceiling-.001)
    return goal, plane, direction, dict(target_world_m=target.tolist(),
        support_point_count=int(np.count_nonzero(near)), support_distance_m=support_distance)


def anchor(plan, frame, pose, reference_features=None):
    reference = reference_features or Features(plan['reference_frame'])
    relative, quality = register_features(reference, Features(frame))
    world_from_reference = np.asarray(pose['camera_world'])@np.linalg.inv(relative)
    goal, plane, normal, geometry = support_goal(world_from_reference, plan['reference_frame'],
        plan['target_optical_m'], np.asarray(pose['xy_m']), max_forward_m=plan.get('max_forward_m', 1.))
    return goal, plane, normal, dict(quality=quality, **geometry,
        world_from_reference=world_from_reference.tolist())


def align_while_stationary(plan, sensors, io, cancel, reference):
    """Keep draining timestamped CAN while CPU-only anchoring runs separately."""
    frame, pose = sensors.snapshot()
    done = threading.Event(); outcome = {}
    def compute():
        try:
            outcome['value'] = anchor(plan, frame, pose, reference)
        except Exception as exc:
            outcome['error'] = exc
        finally:
            done.set()
    threading.Thread(target=compute, daemon=True).start()
    started = time.monotonic()
    while not done.is_set():
        if cancel.is_set() or time.monotonic()-started > 3.:
            raise StopProbe('RGB-D target alignment cancelled or timed out')
        io.receive(.02); io.feedback.check(time.monotonic(), stationary=True)
        sensors.pose()
    if 'error' in outcome:
        raise outcome['error']
    return outcome['value']


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--plan', type=Path, required=True)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--prepare-from', type=Path)
    parser.add_argument('--calibration', type=Path)
    parser.add_argument('--max-forward-m', type=float, default=1.,
        help='Offline plan distance ceiling, 1..1.2 m; execution uses the frozen plan')
    args = parser.parse_args(argv)
    if args.max_forward_m != 1. and not args.prepare_from:
        parser.error('--max-forward-m is only valid with --prepare-from')
    if args.prepare_from:
        if args.execute or args.calibration is None:
            parser.error('Offline --prepare-from needs --calibration and cannot execute')
        prepare_plan(args.prepare_from, args.calibration, args.plan, max_forward_m=args.max_forward_m)
    plan = load_plan(args.plan)
    reference = Features(plan['reference_frame'])
    if not args.execute:
        print(json.dumps(dict(mode='offline-plan', target=plan['target'], starts_motion=False,
            uses_lidar=False, localization_source='rgbd', collision_source='rgbd',
            max_forward_m=plan.get('max_forward_m', 1.), max_linear_m_s=.03, max_angular_rad_s=.06, motion_timeout_s=45,
            initial_front_m=.6, initial_sides_m=.4, stand_off_m=.5), ensure_ascii=False))
        return 0
    if args.output is None:
        parser.error('--execute needs a new --output directory')
    from .can_odometry import interface_info
    from .tracer_turn_10deg import require_idle_commands
    cv2.setNumThreads(1)
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(reached=False, nonzero_command_sent=False, uses_lidar=False,
        localization_source='rgbd', collision_source='rgbd', can_role='fault_checks_only',
        cloud_calls=0, shared_objectnav_fsm=False, controller='rgbd-verified-target-direct-approach',
        target=plan['target'], stand_off_is_estimate=True, plan_sha256=evidence(args.plan)['sha256'],
        max_forward_m=plan['max_forward_m'],
        source_sha256={p.name: evidence(p)['sha256'] for p in Path(__file__).parent.glob('*.py')})
    sensors = io = lock = None
    cancel = threading.Event(); handlers = {}
    try:
        lock = (Path(tempfile.gettempdir())/'apexnav-tracer-can0.lock').open('a')
        fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        can.validate_interface(interface_info()); require_idle_commands()
        io = ActionCanIO()
        for sig in (signal.SIGINT, signal.SIGTERM):
            handlers[sig] = signal.signal(sig, lambda *_: cancel.set())
        sensors = RgbdSensors(args.output, plan['calibration']['path'], seconds=70,
            initial_front=plan['initial_front_m'], initial_sides=plan['initial_sides_m'])
        sensors.start()
        started = time.monotonic()
        while True:
            if cancel.is_set() or time.monotonic()-started > 8:
                raise StopProbe('RGB-D startup cancelled or timed out')
            io.receive(.02)
            try:
                pose = sensors.pose()
            except LookupError:
                continue
            if pose['sequence'] >= 4:
                break
        io.feedback.check(time.monotonic(), stationary=True)
        goal, plane, normal, audit = align_while_stationary(plan, sensors, io, cancel, reference)
        report.update(goal_world_xy_m=goal.tolist(), anchor=audit)
        # Camera alignment can take longer than one CAN feedback interval.
        io.receive(.02); io.feedback.check(time.monotonic(), stationary=True)
        pose = sensors.pose(); sensors.check(pose, (0, 0))
        ApproachGuard(goal, pose, io.feedback.wheels(), time.monotonic(), max_distance=plan['max_forward_m'])
        if cancel.is_set():
            raise StopProbe('Cancelled before CAN control enable')
        io.send(0x111, motion_payload(0, 0))
        if io.feedback.latest[0x211][0][1] == 0:
            io.send(0x421, bytes([1])+bytes(7)); started = time.monotonic()
            while io.feedback.latest[0x211][0][1] != 1:
                if cancel.is_set() or time.monotonic()-started > .8:
                    raise StopProbe('CAN control acknowledgement missing')
                io.send(0x111, motion_payload(0, 0)); io.receive(.02)
                io.feedback.check(time.monotonic(), stationary=True)
        guard = ApproachGuard(goal, sensors.pose(), io.feedback.wheels(), time.monotonic(),
            max_distance=plan['max_forward_m'])
        report.update(execute_guard(io, sensors, guard, cancelled=cancel.is_set))
        if report['reached']:
            pose = sensors.pose()
            report['estimated_support_clearance_m'] = float((plane-np.asarray(pose['xy_m']))@normal)-.21375
            if not .45 <= report['estimated_support_clearance_m'] <= .56:
                raise StopProbe('Final support clearance outside 45..56 cm')
    except Exception as exc:
        report.update(reached=False, error=type(exc).__name__+': '+str(exc))
    finally:
        if io is not None:
            report['final_stop'] = can.stop_and_check(io)
            if not report['final_stop']['stationary_feedback_verified']:
                report['reached'] = False
            io.sock.close()
            (args.output/'can-events.json').write_text(json.dumps(io.events)+'\n')
        if sensors is not None:
            report['sensors'] = sensors.close()
            if not report['sensors']['camera_closed'] or not report['sensors']['worker_closed']:
                report['reached'] = False
        if lock is not None:
            lock.close()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
        (args.output/'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if report['reached'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
