"""Streaming branch of the single, locked CAN executor (never a second owner)."""
import copy
import json
import math
import threading
import time

from .action_execution import StopProbe, CollisionBlocked, MeasuredBlock, PoseTimingError, PoseBacklogWait, GridTimingError
from .action_executor_node import CommandWatchdog
from .continuous_control import Follower
from .environment_pose import ADAPTIVE_VISUAL_AGE_MS, relative_motion


class CanFeedbackReader:
    """Own RX only during continuous control. TX stays with CommandWatchdog."""

    def __init__(self, io, watchdog):
        self.io, self.watchdog = io, watchdog
        self.quit = threading.Event()
        self.worker = threading.Thread(target=self._run, name='can-feedback', daemon=True)
        self.failure = None
        self.turning = False
        self.polls = 0
        self.max_gap_s = 0.
        self.current = None

    def _record(self):
        now = time.monotonic()
        self.io.feedback.check(now, commanded=True)
        # Values and timestamps are immutable tuples. Give the controller
        # its own dictionary so a later receive cannot alter this tick.
        snapshot = copy.copy(self.io.feedback)
        snapshot.latest = self.io.feedback.latest.copy()
        if self.current is not None:
            self.max_gap_s = max(self.max_gap_s, now-self.current[0])
        self.current = (now, snapshot)
        self.polls += 1

    def start(self):
        self.io.receive(0)
        self._record()
        self.worker.start()

    def _run(self):
        try:
            while not self.quit.is_set():
                self.io.feedback.turning = self.turning
                self.io.receive(0)
                self._record()
                self.quit.wait(.005)
        except Exception as exc:
            # Queued frames, invalid data and bus errors remain hard faults.
            self.failure = exc
            self.watchdog.trip(f'CAN receiver: {exc}')

    def sample(self):
        if self.failure is not None: raise self.failure
        if not self.worker.is_alive() or self.current is None:
            raise StopProbe('CAN feedback receiver stopped')
        stamp, feedback = self.current
        now = time.monotonic()
        if not 0 <= now-stamp <= .10:
            raise StopProbe('CAN feedback receiver is not keeping up')
        feedback.check(now, commanded=True)
        return feedback

    def close(self):
        # Nonblocking receive is bounded to 512 packets. Relinquish the
        # socket before the normal final stop verification reads it.
        self.quit.set()
        if self.worker.ident is not None: self.worker.join()


class VisualRecovery:
    """Stop on stale visual odometry. Resume only after a planner hold and a new revision."""
    def __init__(self, seconds=3):
        if seconds not in (3,6,12): raise ValueError('Invalid visual recovery budget')
        self.seconds = seconds
        self.started = self.ready_route = None
        self.poses = 0
        self.sequence = -1
        self.count = self.completed = 0
        self.grid_count = self.grid_completed = 0
        self.grid_after = self.grid_fault = None
        self.grid_events = []
        self.brake_after = None
        self.last_rematch = 0.
        self.rematch_pending = False
        self.rematch_events = []

    def grid_timeout(self, now, pose, error, stage):
        if not error.transient:
            raise error
        if self.grid_after is None:
            self.grid_count += 1
            self.grid_events.append(dict(stage=stage, start_s=now, age_s=error.age_s,
                                         expired_stamp_s=error.stamp))
        # A delayed map queued before the hold must not count as a new view.
        self.grid_after = max(self.grid_after or error.stamp, error.stamp+error.age_s)
        self.grid_fault = stage
        self.interrupt(now,pose)

    def interrupt(self, now, pose):
        if self.started is None:
            self.started = now
            self.count += 1
        self.poses = 0
        self.sequence = pose['sequence']
        self.ready_route = None

    def after_brake(self, now, pose, stamp):
        self.brake_after = stamp
        self.interrupt(now, pose)

    def hold(self, now, pose, route, waiting):
        # The marker persists on all poses in the new segment. Even when
        # the executor misses the boundary sample, invalidate the old route.
        stamp = pose.get('rematch_stamp_s')
        if stamp is not None and stamp != self.last_rematch:
            if not math.isfinite(stamp) or not 0 < stamp <= pose['exposure_wall_s']:
                raise StopProbe('Invalid visual rematch timestamp')
            if stamp > self.last_rematch:
                self.last_rematch = stamp
                self.rematch_pending = True
                self.interrupt(now, pose)
                self.rematch_events.append(dict(start_s=self.started, rematch_stamp_s=stamp,
                                                received_s=now, sequence=pose['sequence']))
            elif not waiting:
                raise StopProbe('Visual rematch regressed')
        reason = route['reason'] if route else ''
        expired = now-pose['exposure_monotonic_s'] > ADAPTIVE_VISUAL_AGE_MS / 1000
        stale_route = reason in ('waiting_for_fresh_rgbd_pose', 'waiting_for_fresh_occupancy')
        if self.started is None:
            if not expired and not stale_route:
                return False
            self.interrupt(now, pose)
        if now-self.started >= self.seconds:
            raise StopProbe('Visual recovery timed out waiting for a fresh route')
        if self.grid_after is not None and pose.get('collision_stamp_s',0.)<=self.grid_after:
            waiting = True
        if self.brake_after is not None and pose.get('collision_stamp_s',0.) <= self.brake_after:
            waiting = True
        if self.rematch_pending and pose.get('collision_stamp_s',0.) <= self.last_rematch:
            waiting = True
        if waiting or expired or stale_route:
            self.interrupt(now, pose)
        elif self.ready_route is not None and route and route['id'] > self.ready_route:
            if (self.grid_after is not None or self.rematch_pending or self.brake_after is not None) and route['mode']==0:
                return True  # visual_replan is a HOLD, not a motion plan.
            if self.rematch_pending:
                self.rematch_events[-1].update(replanned_s=now, new_stamp_s=pose['collision_stamp_s'],
                                               hold_route=self.ready_route, new_route=route['id'])
                self.rematch_pending = False
            if self.grid_after is not None:
                self.grid_completed += 1
                self.grid_events[-1].update(replanned_s=now, new_stamp_s=pose['collision_stamp_s'],
                                            hold_route=self.ready_route, new_route=route['id'])
                self.grid_after = self.grid_fault = None
            # The old route is invalid. Even the first new command is held
            # for one tick so the next iteration rechecks all sensors.
            self.started = self.ready_route = None
            self.brake_after = None
            self.completed += 1
        elif pose['sequence'] > self.sequence and pose['exposure_monotonic_s'] >= self.started:
            self.sequence = pose['sequence']
            self.poses += 1
        return True

    def status(self, route, stopped, feedback, pose):
        if self.started is None:
            return ''
        if ((self.grid_after is not None or self.rematch_pending or self.brake_after is not None) and self.ready_route is not None and route
                and route['id']>self.ready_route and route['mode']==0):
            return ''  # Planner already accepted the handshake and is replanning.
        if (stopped and self.poses >= 3 and route and route['mode'] == 0
                and route['reason'] == 'visual_recovery'):
            since = max(self.started, feedback.last_motion_stamp or self.started)
            if min(feedback.latest[0x221][1],pose['exposure_monotonic_s'])-since >= .5:
                self.ready_route = route['id']
                return 'visual_ready'
        self.ready_route = None
        return 'visual_timeout'


def post_stop_sample(pose, zero_since, now):
    """Only an exposure after the first zero TX can witness the new pause."""
    stamp = pose['exposure_monotonic_s']
    if not math.isfinite(stamp) or stamp > now:
        raise StopProbe('Invalid stop exposure timestamp')
    return (stamp >= zero_since and now-stamp <= ADAPTIVE_VISUAL_AGE_MS / 1000
            and not pose.get('selection_hold'))


def quiet_interval(feedback, anchor, pose, since):
    start = max(since, anchor['exposure_monotonic_s'], feedback.last_motion_stamp or since)
    return min(feedback.latest[0x221][1], pose['exposure_monotonic_s'])-start >= .5


class SettlingHold:
    """Latch zero after a failed pause check, even if a new path arrives."""
    def __init__(self, seconds=2):
        self.seconds = seconds
        self.started = None
        self.anchor = None
        self.count = 0

    def required(self, now, zero_since, feedback, pose, *, waiting=False):
        last = feedback.last_motion_stamp
        if self.started is None:
            if (zero_since is None or now-zero_since < .5 or last is None
                    or last < zero_since or now-last >= .5):
                return False
            self.started = now
            self.count += 1
        if now-self.started >= self.seconds:
            raise StopProbe('Chassis did not settle within the zero-only hold')
        # Latch immediately, even on sensor backlog. Do not restart the
        # deadline when the first usable camera/laser pair eventually arrives.
        if waiting or not post_stop_sample(pose, zero_since, now):
            return True
        if self.anchor is None:
            self.anchor = dict(pose)
        delta = relative_motion(self.anchor, pose)
        if delta['displacement_m'] > .02 or abs(delta['angle_deg']) > 1.:
            raise StopProbe('Environmental motion during zero-only hold')
        return True

    def confirmed(self, feedback, pose, now):
        # Require a full quiet interval in actual feedback timestamps. The
        # caller still sends zero on this tick, then rechecks the next route.
        if self.anchor is None or not quiet_interval(feedback, self.anchor, pose, self.started):
            return False
        feedback.check(now, stationary=True, commanded=True)
        if not post_stop_sample(pose, self.started, now):
            return False
        self.started = self.anchor = None
        return True


def blocked_reason(error, command, grid_only):
    # Send the rejected, pre-brake pivot direction to the planner. A moving
    # curve, even with steering, must not rule out an in-place turn.
    linear, angular = command
    if grid_only and not linear and angular:
        return ('pivot_left_blocked ' if angular>0 else 'pivot_right_blocked ')+str(error)
    return str(error)


def route_data(msg):
    return dict(token=msg.episode_token, id=msg.route_id, mode=msg.mode,
        stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
        frame=msg.header.frame_id, reason=msg.reason, points=[(p.x, p.y) for p in msg.points],
        heading=msg.heading, rotation=msg.rotation)


def run_stream(node, args, io, sensors, cancelled):
    from plan_env.msg import ContinuousRoute, ContinuousStatus
    from std_msgs.msg import String
    state = dict(route=None, heartbeat=0, error=None)
    def route(msg):
        if not msg.episode_token: return  # Planner is waiting for its initial observation.
        if msg.episode_token != args.task_token:
            state['error'] = 'Foreign task route publisher'; return
        state['route'] = route_data(msg)
    def heartbeat(msg):
        try:
            value = json.loads(msg.data)
            if value['token'] != args.task_token: raise ValueError('Foreign heartbeat')
            state['heartbeat'] = int(value['stamp_ns'])
        except Exception as exc: state['error'] = str(exc)
    route_sub = node.create_subscription(ContinuousRoute, '/real_world/objectnav/route', route, 1)
    heartbeat_sub = node.create_subscription(String, '/real_world/objectnav/heartbeat', heartbeat, 1)
    pub = node.create_publisher(ContinuousStatus, '/real_world/objectnav/continuous_status', 1)
    from .supervised_retreat import Retreat
    retreat = Retreat(args.output.parent,args.task_token) if getattr(args,'supervised_retreat',False) else None
    stopped = False
    follower = Follower(args.task_token, sensors.pose(), time.monotonic(),
        distance_limit=args.max_forward_m, supervised_retreat=retreat is not None,
        turn_limit=None if args.max_turn_deg is None else math.radians(args.max_turn_deg),
        alternative_turns=args.motion_profile == 'navigation' and getattr(args,'collision_source',None)!='rgbd-grid',
        smooth_tracking=args.smooth_tracking, grid_only=getattr(args,'collision_source',None)=='rgbd-grid')
    watchdog = CommandWatchdog(io, early_brake=args.visual_recovery)
    reader = CanFeedbackReader(io,watchdog) if args.async_can_receive else None
    watchdog.start()
    zero_since = zero_pose = None
    published = 0.
    blocked_since = clear_since = None
    last_block = None
    last_block_reason = None
    pose_wait = PoseBacklogWait()
    receiver_wait_ticks = 0
    recovery = VisualRecovery(args.recovery_seconds) if args.visual_recovery else None
    settling = (SettlingHold(3 if args.recovery_seconds>=6 else 2) if args.localization_source == 'rgbd' and args.smooth_tracking
                and args.dynamic_obstacles else None)
    slow_ticks = []
    previous_cpu = time.thread_time()
    try:
        logged_route = -1
        if reader: reader.start()
        with ((args.output/'continuous.jsonl').open('w') as log,
              (args.output/'routes.jsonl').open('w') as routes):
            while not cancelled():
                tick = time.monotonic()
                previous_tx = watchdog.tick
                if state['error']: raise StopProbe(state['error'])
                if reader:
                    feedback = reader.sample()
                else:
                    io.receive(0)
                    feedback = io.feedback
                    feedback.check(time.monotonic(), commanded=True)
                pose = None
                current_route = state['route']
                try:
                    pose = sensors.pose()
                    inputs_ready = time.monotonic()
                    waiting_for_pose = bool(pose.get('selection_hold'))
                    command = follower.command(current_route, pose, time.monotonic(), time.time_ns(),
                                               state['heartbeat'], braked=watchdog.inhibited)
                    if waiting_for_pose: command = (0, 0)
                    pose_wait.clear()
                except GridTimingError as exc:
                    if recovery is None: raise
                    recovery.grid_timeout(tick,pose,exc,'follower')
                    waiting_for_pose = True
                    command = (0, 0)
                except PoseTimingError as exc:
                    pose_wait.hold(exc, tick)
                    if pose is None:
                        if not follower.grid_only or recovery is None: raise
                        inputs_ready = time.monotonic()
                        follower.account_tick(inputs_ready,braked=watchdog.inhibited)
                        # The last accepted pose is for reporting only. Never
                        # drive or count it as a fresh stationary observation.
                        pose = follower.previous_pose
                        receiver_wait_ticks += 1
                        recovery.interrupt(tick,pose)
                    waiting_for_pose = True
                    command = (0, 0)
                zero_only = settling is not None and settling.required(
                    time.monotonic(), zero_since, feedback, pose, waiting=waiting_for_pose)
                resumes = recovery.completed if recovery else 0
                recovering = recovery is not None and recovery.hold(tick,pose,current_route,waiting_for_pose)
                if zero_only or recovering:
                    command = (0, 0)
                if current_route is not None and current_route['mode'] == 0:
                    blocked_since = clear_since = last_block = None
                backing = current_route is not None and current_route['mode']==4
                if retreat:
                    if recovering or waiting_for_pose or watchdog.inhibited:
                        retreat.clear_block()
                    if backing:
                        if recovering or waiting_for_pose or watchdog.inhibited:
                            raise StopProbe('Retreat needs uninterrupted localization and map')
                        last_block = blocked_since = None
                        if not zero_only:
                            if stopped and retreat.started is None:
                                sensors.check_retreat(pose)
                            remaining = (math.inf if args.max_forward_m is None else
                                         args.max_forward_m-max(follower.distance,follower.command_distance))
                            command = retreat.step(current_route,pose,tick,stopped,feedback,remaining)
                    elif retreat.route is not None and not retreat.result:
                        raise StopProbe('Retreat interrupted by planner')
                control_ready = time.monotonic()
                geometry_start = geometry_end = None
                if command != (0, 0):
                    if node.count_publishers('/real_world/objectnav/route') != 1:
                        raise StopProbe('Expected exactly one continuous planner')
                    if node.count_publishers('/real_world/objectnav/heartbeat') != 1:
                        raise StopProbe('Expected exactly one semantic transport')
                    try:
                        geometry_start = time.monotonic()
                        if backing:
                            sensors.check_retreat(pose)
                        command = sensors.checked_continuous_command(pose, command)
                        clear_since = tick if clear_since is None else clear_since
                        if tick-clear_since > .5: blocked_since = None
                        last_block = None
                    except GridTimingError as exc:
                        if recovery is None: raise
                        recovery.grid_timeout(tick,pose,exc,'footprint')
                        waiting_for_pose = recovering = True
                        command = (0, 0)
                    except PoseTimingError as exc:
                        if not follower.grid_only or recovery is None: raise
                        pose_wait.hold(exc,tick)
                        recovery.interrupt(tick,pose)
                        waiting_for_pose = recovering = True
                        command = (0, 0)
                    except CollisionBlocked as exc:
                        if backing: raise StopProbe('Retreat obstructed') from exc
                        follower.try_alternative_turn(pose, command, sensors.checked_continuous_command)
                        last_block = blocked_reason(exc, command, follower.grid_only)
                        if retreat:
                            if isinstance(exc,MeasuredBlock):
                                last_block=retreat.measured_block(last_block,current_route,pose,command,tick)
                            else:
                                retreat.clear_block()
                        command = (0, 0)
                        blocked_since = tick if blocked_since is None else blocked_since
                        clear_since = None
                        last_block_reason = last_block
                    geometry_end = time.monotonic()
                if blocked_since is not None and tick-blocked_since > 10.:
                    raise StopProbe('No collision-free route after 10 s of replanning: '+str(last_block_reason))
                if cancelled(): break
                resume = recovery is not None and recovery.completed > resumes
                try:
                    if reader: feedback = reader.sample()
                    if backing and state['route'] is not None and state['route']['id']!=current_route['id']:
                        raise StopProbe('Retreat route changed during clearance check')
                    if command[0]<0:
                        if not (backing and retreat and retreat.started is not None and not retreat.result):
                            raise StopProbe('No active supervised retreat')
                        sent = watchdog.send(*command, resume=resume, retreat=True)
                    else:
                        sent = watchdog.send(*command, resume=resume)
                finally:
                    end = time.monotonic()
                    cpu = time.thread_time()
                    if end-previous_tx >= .04:
                        slow_ticks.append(dict(t=tick, tx_gap_s=end-previous_tx,
                            controller_cpu_s=cpu-previous_cpu,
                            before_loop_s=tick-previous_tx, inputs_s=inputs_ready-tick,
                            control_s=control_ready-inputs_ready, checks_and_send_s=end-control_ready,
                            geometry_s=geometry_end-geometry_start if geometry_end is not None else 0.,
                            early_brakes=watchdog.brake_count, fault=watchdog.reason))
                    previous_cpu = cpu
                if not sent:
                    # The independent guard already stopped the chassis.
                    # Discard this tick's command and require fresh observations,
                    # a verified pause and a new plan before releasing the lock.
                    if reader:
                        recovery.after_brake(watchdog.tick,pose,time.time())
                    else:
                        recovery.interrupt(watchdog.tick, pose)
                    waiting_for_pose = recovering = True
                    command = (0, 0)
                if retreat:
                    if backing and (not sent or recovering or waiting_for_pose):
                        raise StopProbe('Retreat stopped on stale inputs or early brake')
                    if not waiting_for_pose: retreat.record(pose,command,tick)
                follower.accept_command(command, tick)
                turning = command[0] == 0 and command[1] != 0
                if reader: reader.turning = turning
                else: feedback.turning = turning
                if command != (0, 0): zero_since = None
                if command == (0, 0) and zero_since is None:
                    zero_since = watchdog.tick
                    zero_pose = None if settling else dict(pose)
                # Archive the exact accepted polyline once per revision.
                if not waiting_for_pose and follower.route_id != logged_route:
                    routes.write(json.dumps(current_route)+'\n')
                    routes.flush()
                    logged_route = follower.route_id
                stopped = False
                if not waiting_for_pose and zero_since is not None:
                    if zero_only:
                        stopped = settling.confirmed(feedback, pose, time.monotonic())
                    elif not settling or post_stop_sample(pose, zero_since, time.monotonic()):
                        if zero_pose is None:
                            zero_pose = dict(pose)
                        if tick-zero_since >= .5:
                            delta = relative_motion(zero_pose, pose)
                            if delta['displacement_m'] > .02 or abs(delta['angle_deg']) > 1.:
                                zero_since, zero_pose = tick, None if settling else dict(pose)
                            elif not settling or quiet_interval(feedback, zero_pose, pose, zero_since):
                                feedback.check(time.monotonic(), stationary=True, commanded=True)
                                stopped = True
                if tick-published >= .1:
                    published = tick
                    recovery_reason = recovery.status(current_route,stopped,feedback,pose) if recovery else ''
                    if recovery_reason:
                        stopped = recovery_reason == 'visual_ready'
                    if retreat and backing and retreat.result and stopped:
                        io.feedback.reversing=False
                        follower.reached=True
                        recovery_reason=retreat.result
                    status = ContinuousStatus(episode_token=args.task_token,
                        route_id=max(0, follower.route_id), stopped=stopped, reached=follower.reached,
                        distance_m=follower.distance, turn_rad=follower.turn,
                        blocked=last_block is not None and not recovering, reason=recovery_reason or last_block or '')
                    status.header.stamp = node.get_clock().now().to_msg(); status.header.frame_id = 'world'
                    pub.publish(status)
                    log.write(json.dumps(dict(stamp_ns=time.time_ns(), route_id=follower.route_id,
                        xy_m=pose['xy_m'], yaw_rad=pose['yaw_rad'], source=pose['source'],
                        command_mm_mrad_s=command, stopped=stopped,
                        tracking_point_xy_m=follower.tracking_point,
                        distance_m=follower.distance, turn_rad=follower.turn,
                        raw_pose_path_length_m=follower.raw_distance,
                        grid_stamp_s=pose.get('collision_stamp_s') if follower.grid_only else None,
                        clearance=getattr(sensors,'last_clearance',None) if follower.grid_only else None,
                        grid_timeout_stage=recovery.grid_fault if recovery else None,
                        waiting_for_fresh_pose=waiting_for_pose, settling_hold=zero_only,
                        alternative_turn_target_rad=follower.alternative_target,
                        blocked=status.blocked, reason=status.reason, visual_recovery=recovering))+'\n')
                    log.flush()
                time.sleep(max(0., .02-(time.monotonic()-tick)))
    finally:
        try:
            watchdog.trip('Continuous stream ended')
        finally:
            if reader: reader.close()
            watchdog.close()
        (args.output/'continuous-metrics.json').write_text(json.dumps(dict(
            distance_m=follower.distance, turn_deg=math.degrees(follower.turn), smooth_tracking=args.smooth_tracking,
            raw_pose_path_length_m=follower.raw_distance, raw_absolute_turn_rad=follower.raw_turn,
            command_distance_m=follower.command_distance, command_turn_rad=follower.command_turn,
            max_turn_deg=args.max_turn_deg,
            settling_holds=settling.count if settling else 0,
            async_can_receive=reader is not None,
            can_polls=reader.polls if reader else 0,
            max_can_poll_gap_s=reader.max_gap_s if reader else None,
            can_reader_error=str(reader.failure) if reader and reader.failure else None,
            recovery_seconds=recovery.seconds if recovery else 0,
            settle_seconds=settling.seconds if settling else 0,
            visual_holds=recovery.count if recovery else 0,
            visual_resumes=recovery.completed if recovery else 0,
            grid_holds=recovery.grid_count if recovery else 0,
            grid_replans=recovery.grid_completed if recovery else 0,
            receiver_wait_ticks=receiver_wait_ticks,
            grid_events=recovery.grid_events if recovery else [],
            rematch_events=recovery.rematch_events if recovery else [],
            early_brakes=watchdog.brake_count, slow_ticks=slow_ticks,
            blocked_reason=last_block, last_collision_reason=last_block_reason,
            last_clearance=getattr(sensors,'last_clearance',None) if follower.grid_only else None,
            retreat_result=retreat.result if retreat else None,
            alternative_turn_count=follower.alternative_turn_count), indent=2)+'\n')
        node.destroy_subscription(route_sub); node.destroy_subscription(heartbeat_sub)
    return dict(distance_m=follower.distance, turn_deg=math.degrees(follower.turn),
        command_distance_m=follower.command_distance, command_turn_deg=math.degrees(follower.command_turn))
