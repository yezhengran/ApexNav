"""Single-use, onsite-authorized straight retrace. No independent CAN owner."""
import argparse
from collections import deque
import json
from pathlib import Path
import secrets
import time

from .action_execution import StopProbe
from .environment_pose import relative_motion
from .tracer_move_10cm import delta32


class Retreat:
    """Keep stopped until a new clearance acknowledgement for this exact blockage."""
    def __init__(self, root, token):
        self.root, self.token = root, token
        self.trail = deque(maxlen=600)
        self.offer = self.route = self.request = self.started = self.result = None
        self.anchor = self.wheels = self.forward_block = None

    def record(self, pose, command, now):
        if self.route is not None:
            return
        if command!=(0,0):
            self.clear_block()
        if not self.trail or self.trail[-1][0] != pose['sequence']:
            self.trail.append((pose['sequence'], now, dict(pose), command[0]))

    def straight(self, pose, now):
        # Never infer clearance behind the robot from a turn or an old map.
        advanced = False
        previous = now
        for _, stamp, sample, v in reversed(self.trail):
            if now-stamp > 10. or not 0 <= previous-stamp <= .4:
                break
            previous = stamp
            d = relative_motion(pose, sample)
            if abs(d['angle_deg']) > 5 or abs(d['lateral_m']) > .015 or d['forward_m'] > .01:
                return False
            advanced |= v > 0
            if d['forward_m'] <= -.10:
                return advanced
        return False

    def clear_block(self):
        self.forward_block=self.offer=None

    def measured_block(self, reason, route, pose, command, now):
        """Called only when a nonzero reference was rejected by a measured cell."""
        if self.route is not None or not route or route['token']!=self.token:
            return reason
        v,w=command
        if v>0 and route['mode']==1:
            self.offer=None
            self.forward_block=(route['id'],now,dict(pose))
            return 'forward_blocked '+reason
        if (not self.forward_block or v or not w or route['mode'] not in (1,3) or
                not reason.startswith(('pivot_left_blocked ', 'pivot_right_blocked '))):
            return reason
        revision,stamp,anchor=self.forward_block
        delta=relative_motion(anchor,pose)
        if (revision<route['id'] and 0<=now-stamp<=10. and delta['displacement_m']<=.02
                and abs(delta['angle_deg'])<=2 and self.straight(pose,now)):
            self.offer=(route['id'],now,dict(pose))
            return reason+' retreat_available'
        return reason

    def step(self, route, pose, now, stopped, feedback, remaining):
        if self.route is None:
            if route['reason']!='supervised_retreat':
                raise StopProbe('Invalid retreat request')
            if not self.offer or not (self.offer[0] < route['id'] and 0 <= now-self.offer[1] < 1.):
                raise StopProbe('No matching local retreat offer')
            self.route = route['id']
        if (self.route != route['id'] or route['token'] != self.token or route['mode'] != 4 or
                route['reason'] != 'supervised_retreat' or route['points']):
            raise StopProbe('Unexpected retreat revision')
        if self.result:
            if now-self.started > 9.:
                raise StopProbe('Retreat stop acknowledgement timed out')
            return (0,0)
        if self.started is None:
            d = relative_motion(self.offer[2],pose)
            if d['displacement_m'] > .02 or abs(d['angle_deg']) > 2:
                raise StopProbe('Pose changed while waiting for rear clearance')
            if now-self.offer[1] > 45. or remaining < .10:
                raise StopProbe('Retreat approval expired or insufficient travel budget')
            if not stopped:
                return (0,0)
            feedback.check(time.monotonic(), stationary=True, commanded=True)
            if self.request is None:
                self.request = dict(token=self.token, route=self.route, nonce=secrets.token_hex(16),
                                    expires=self.offer[1]+45.)
                with (self.root/'retreat-request.json').open('x') as f:
                    json.dump(self.request,f)
                return (0,0)
            reply = self.root/'retreat-clear.json'
            if not reply.exists():
                return (0,0)
            response = json.loads(reply.read_text())
            if (response.get('request') != self.request or not 0 <= now-response['time'] < 2.
                    or response.get('rear_clear') is not True):
                raise StopProbe('Invalid or stale onsite rear clearance')
            self.anchor, self.started = dict(pose), now
            self.wheels = feedback.latest[0x311][0]
        d = relative_motion(self.anchor, pose)
        elapsed = now-self.started
        wheels = [delta32(v,w) for v,w in zip(feedback.latest[0x311][0],self.wheels)]
        if (not -.070 <= d['forward_m'] <= .008 or abs(d['lateral_m']) > .015 or
                abs(d['angle_deg']) > 3. or min(wheels) < -70 or max(wheels) > 8 or
                abs(wheels[0]-wheels[1]) > 15 or elapsed > 6. or remaining < .02):
            raise StopProbe('Retreat exceeded straight motion envelope')
        if elapsed > 2 and (d['forward_m'] > -.005 or max(wheels)>-3):
            raise StopProbe('Unconfirmed reverse progress')
        if d['forward_m'] <= -.05 or min(wheels) <= -50 or elapsed >= 5.:
            if d['forward_m'] > -.005 or max(wheels)>-3:
                raise StopProbe('No paired visual and wheel confirmation of retreat')
            self.result='retreat_complete'
            return (0,0)
        return (-10,0)


def confirm(root):
    """Operator action after checking the actual rear, never a preauthorization."""
    if (root/'session.json').exists() or (root/'retreat-clear.json').exists():
        raise ValueError('Retreat session ended or clearance already supplied')
    request=json.loads((root/'retreat-request.json').read_text())
    now=time.monotonic()
    if not 0 < request['expires']-now <= 45.:
        raise ValueError('Request expired')
    tmp=root/('retreat-'+request['nonce']+'.tmp')
    with tmp.open('x') as f:
        json.dump(dict(request=request, time=now, rear_clear=True),f)
    tmp.replace(root/'retreat-clear.json')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--confirm-rear-clear',type=Path,required=True,metavar='RUN_DIRECTORY')
    confirm(parser.parse_args().confirm_rear_clear)
