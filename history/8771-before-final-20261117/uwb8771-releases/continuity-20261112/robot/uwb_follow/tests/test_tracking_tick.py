"""Real controller tick with fake sensors/transport, isolated from hardware."""
import math
import unittest
from types import SimpleNamespace, MethodType
from unittest.mock import Mock, patch
from dataclasses import replace
from pathlib import Path

from m20_follow.front_rear import FrontRearGuard
from m20_follow.tracking_continuity import TrackingContinuity
from m20_follow.straight_test import StraightTest
from uwb_follow.config import load_config
from test_native import ready
from test_tracking_continuity import anchor
try:
    from m20_follow.ros_node import FollowerNode
except ImportError:
    FollowerNode = None


@unittest.skipIf(FollowerNode is None, 'run in isolated ROS Docker environment')
class TickTest(unittest.TestCase):
    def setUp(self):
        cfg=load_config(Path(__file__).resolve().parents[1]/'config.json')
        front=next(a for a in cfg.anchors if a.name=='B')
        rear=next(a for a in cfg.anchors if a.name=='A')
        n=self.n=SimpleNamespace(config=cfg)
        n.front_rear=FrontRearGuard(front,rear,5435)
        n.continuity=TrackingContinuity()
        n.straight=StraightTest(5435,5435)
        n.straight.active=True;n.straight.epoch=5;n.straight.last_at=100.
        n.straight.forward.step=Mock(return_value=.7)
        n.runtime=Mock();n.session=Mock(test_fault=False)
        n.settings=SimpleNamespace(native=True)
        n.gate=Mock();n.gate.decide.return_value=(0.,0.)
        n.raw_pub=Mock();n.test_log=Mock();n.test_log.sample.return_value=True
        n.auto=Mock();n.automatic_tick=Mock();n.test_allowed=lambda:True;n.safety_ok=lambda *args:False
        n.safe=None;n.last_state=None;n.get_logger=Mock();n.next_log=math.inf
        n.tick=MethodType(FollowerNode.tick,n)

    def step(self,at,front=True,rear=True,az=0.):
        n=self.n
        n.runtime.tick.return_value=SimpleNamespace(now=at,planned=SimpleNamespace(vx=0.,wz=0.),
            target=SimpleNamespace(updated_at=None,valid=False))
        n.runtime.payload.return_value={'anchors':{'B':anchor(at=at,az=az) if front else {},
                                                   'A':anchor('A',at=at,distance=3.) if rear else {}}}
        n.session.state.return_value=replace(ready(at),yaw=0.)
        with patch('m20_follow.ros_node.time.monotonic',return_value=at):n.tick()

    def warm(self):
        for i in range(17):self.step(100+i*.05)
        self.assertGreater(self.n.straight.fraction,0.)

    def test_actual_tick_dual_to_front_only_then_expiry_stops(self):
        self.warm()
        self.step(100.85,rear=False)
        self.assertTrue(self.n.continuity.detail['front_only'])
        self.assertLessEqual(self.n.straight.fraction,.45)
        for i in range(18):self.step(100.9+i*.05,rear=False)
        self.step(101.9,rear=False)
        self.assertFalse(self.n.continuity.detail['front_only'])
        self.assertEqual(self.n.straight.fraction,0.)

    def test_actual_tick_without_target_sends_zero_axes(self):
        self.step(100,front=False,rear=False)
        self.assertEqual(self.n.straight.fraction,0.)
        self.assertEqual(self.n.session.set_test_axis.call_args.args[0],0.)
        self.assertEqual(self.n.session.set_test_axis.call_args.kwargs['yaw'],0.)

    def test_actual_tick_lateral_loss_never_retains_forward_axis(self):
        self.warm()
        for i in range(6):self.step(100.85+i*.05,az=40)
        self.step(101.15,front=False,rear=False)
        self.assertEqual(self.n.straight.fraction,0.)
        self.assertEqual(self.n.straight.yaw_fraction,.5)
        self.step(101.95,front=False,rear=False)
        self.assertEqual(self.n.straight.yaw_fraction,0.)
