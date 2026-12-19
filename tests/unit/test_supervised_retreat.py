"""Synthetic RGB-D, task and bus data only."""
import contextlib
import io
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from real_world_test_example.action_execution import CollisionBlocked, StopProbe, motion_payload
from real_world_test_example.action_executor_node import (
    ActionCanIO, CommandWatchdog, Feedback, RETREAT_PAYLOAD, SupervisedCanIO)
from real_world_test_example.navigation_session import arguments
from real_world_test_example.rgbd_grid_navigation import GridSensors
from real_world_test_example.supervised_retreat import Retreat, confirm
from tests.unit.test_rgbd_grid_navigation import visual


class SupervisedRetreatTests(unittest.TestCase):
    def setUp(self):
        root=tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.root=Path(root.name)
        self.guard=Retreat(self.root, 71)
        self.now=time.monotonic()
        self.p=visual(self.now,time.time())
        self.route=dict(id=9,token=71,mode=4,reason='supervised_retreat',points=[])
        self.bus=Mock(latest={0x311:((120,120),self.now)})

    def trail(self):
        for i in range(51):
            self.guard.record(dict(self.p,sequence=i,xy_m=[(i-50)*.0025,0.]),(25,0),self.now+(i-50)*.1)

    def forward(self):
        return self.guard.measured_block('synthetic',dict(id=7,mode=1,token=71),self.p,(20,0),self.now-.1)

    def pivot(self,pose=None):
        return self.guard.measured_block('pivot_left_blocked synthetic',dict(id=8,mode=3,token=71),
                                         pose or self.p,(0,50),self.now)

    def offer(self):
        self.trail()
        self.assertTrue(self.forward().startswith('forward_blocked '))
        msg=self.pivot()
        self.assertIn('retreat_available',msg)

    def step(self,t=0.,stopped=True,p=None,remaining=1.):
        return self.guard.step(self.route,p or self.p,self.now+t,stopped,self.bus,remaining)

    def test_defaults_and_incompatible_sessions(self):
        self.assertTrue(arguments([]).body_planning)
        self.assertFalse(arguments([]).supervised_retreat)
        self.assertFalse(arguments(['--no-body-planning']).body_planning)
        self.assertFalse(arguments(['--height-policy','legacy']).body_planning)
        for flag in ('--no-body-planning','--no-async-can-receive','--no-rgbd-only'):
            with self.assertRaises(SystemExit),contextlib.redirect_stderr(io.StringIO()):
                arguments(['--supervised-retreat','--directional-replan',flag])

    def test_retrace_then_zero_until_new_route(self):
        self.offer()
        self.assertEqual(self.step(stopped=False),(0,0))
        self.assertFalse((self.root/'retreat-request.json').exists())
        self.assertEqual(self.step(.02),(0,0))
        with patch('time.monotonic',return_value=self.now+.1):
            confirm(self.root)
        self.assertEqual(self.step(.2),(-10,0))
        self.bus.latest={0x311:((85,85),self.now+3.)}
        self.assertEqual(self.step(3.,False,dict(self.p,xy_m=[-.031,0.])),(-10,0))
        self.assertEqual(self.step(4.95,False,dict(self.p,xy_m=[-.051,0.])),(0,0))
        self.assertEqual(self.guard.result,'retreat_complete')
        self.assertEqual(self.step(6.),(0,0))
        self.route['id']+=1
        with self.assertRaises(StopProbe):self.step(7.)

    def test_precheck_and_straight_history_cannot_open_retreat(self):
        self.trail()
        self.route['reason']='turn_clearance_retreat'
        with self.assertRaises(StopProbe):self.step()
        self.assertFalse((self.root/'retreat-request.json').exists())

    def test_requires_two_measured_rejections_here_without_motion_in_between(self):
        self.trail()
        self.assertNotIn('retreat_available',self.pivot())
        self.forward()
        with self.assertRaises(StopProbe):self.step()
        self.assertNotIn('retreat_available',self.pivot(dict(self.p,xy_m=[.04,0.])))
        self.guard.record(self.p,(0,30),self.now)
        self.assertNotIn('retreat_available',self.pivot())
        self.forward()
        self.guard.clear_block()
        self.assertNotIn('retreat_available',self.pivot())
        with self.assertRaises(StopProbe):self.step()

    def test_stale_wrong_route_or_foreign_forward_is_not_a_trigger(self):
        self.trail()
        for rid,token,dt in [(7,72,0),(8,71,0),(7,71,11)]:
            self.guard.measured_block('test',dict(id=rid,mode=1,token=token),self.p,(30,0),self.now-dt)
            self.assertNotIn('retreat_available',self.pivot())
        self.assertFalse((self.root/'retreat-request.json').exists())

    def test_no_motion_without_new_approval_or_missing_trail(self):
        with self.assertRaises(StopProbe):self.step()
        self.offer()
        self.assertEqual(self.step(),(0,0))
        self.assertEqual(self.step(35.),(0,0))
        with self.assertRaises(StopProbe):self.step(46.)
        with self.assertRaises(StopProbe):self.step(.2,remaining=.08)
        self.assertFalse(self.guard.straight(dict(self.p,yaw_rad=.20),self.now))
        self.assertFalse(self.guard.straight(self.p,self.now+12.))

    def test_old_request_and_pose_change_are_not_consent(self):
        self.offer()
        self.step()
        with self.assertRaises(StopProbe):self.step(.2,p=dict(self.p,xy_m=[.05,0.]))
        (self.root/'retreat-clear.json').write_text(json.dumps(dict(request={},rear_clear=True,time=self.now)))
        with self.assertRaises(StopProbe):self.step(.3)

    def test_wrong_direction_wheels_or_heading_abort(self):
        self.offer()
        self.step()
        confirm(self.root)
        self.step(.2)
        with self.assertRaises(StopProbe):self.step(.7,False,dict(self.p,yaw_rad=.11))
        with self.assertRaises(StopProbe):self.step(2.5,False)
        self.bus.latest={0x311:((130,130),self.now+1.)}
        with self.assertRaises(StopProbe):self.step(1.,False)

    def test_only_supervised_can_owner_emits_fixed_payload(self):
        with self.assertRaises(StopProbe):motion_payload(-10,0)
        with self.assertRaises(StopProbe):ActionCanIO.validate_outgoing(0x111,RETREAT_PAYLOAD)
        bus=object.__new__(SupervisedCanIO)
        bus.feedback=Feedback()
        with self.assertRaises(StopProbe):bus.validate_outgoing(0x111,RETREAT_PAYLOAD)
        bus.send=Mock()
        watchdog=CommandWatchdog(bus)
        watchdog.send(-10,0,retreat=True)
        bus.send.assert_called_once_with(0x111,RETREAT_PAYLOAD)
        bus.validate_outgoing(0x111,RETREAT_PAYLOAD)
        bus.feedback.validate_value(0x221,(-10,0,0,0))
        with self.assertRaises(StopProbe):bus.feedback.validate_value(0x221,(-25,0,0,0))
        with self.assertRaises(StopProbe):watchdog.send(-10,1,retreat=True)
        with self.assertRaises(StopProbe):watchdog.send(-10,0)

    def test_rear_unknown_does_not_use_startup_seed(self):
        grid=GridSensors(self.root,measured_unknown=True,body_planning=True)
        self.assertEqual((grid.left_extent,grid.right_extent),(.385,.315))
        grid.node=Mock()
        grid.node.count_publishers.return_value=1
        data=np.zeros((400,400),np.int8)
        grid.current=dict(stamp_ns=time.time_ns(),grid=data)
        grid.check_retreat(self.p)
        for value in (-1,50,100):
            data[200,192]=value
            with self.assertRaises(CollisionBlocked):grid.check_retreat(self.p)
