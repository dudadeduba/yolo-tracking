import unittest
import math
from trajectory_gate import Gate,face_target


class GateTests(unittest.TestCase):
    def test_late_and_wrong_goal(self):
        g=Gate()
        g.begin(10)
        g.decision(10,1)
        g.receive(11,1,[1,2,3],True)
        self.assertEqual(g.status(12),'NEW_TRAJECTORY_STREAM')
        g.begin(13)
        g.decision(10,2)
        g.receive(15,2,[2,3,4],True)
        self.assertIsNone(g.cmd)
        self.assertEqual(g.status(2000000020),'PLAN_TIMEOUT')
        g.decision(13,3)
        g.receive(2000000021,3,[0,0,1],True)
        self.assertIsNone(g.cmd)

    def test_drop_and_reject(self):
        g=Gate()
        g.begin(1)
        g.decision(1,4)
        g.receive(2,4,[1,2,3],True)
        self.assertEqual(g.status(250000003),'COMMAND_STALE')
        g.begin(20)
        g.decision(20,-1)
        self.assertEqual(g.status(21),'PLANNER_REJECTED')
        g.begin(30)
        g.decision(30,5)
        g.receive(31,5,[math.nan,1,1],True)
        self.assertEqual(g.status(32),'INVALID_COMMAND')
        g.begin(0)
        self.assertEqual(g.status(33),'NO_ACTIVE_GOAL')

    def test_yaw_shortest_arc(self):
        start=math.radians(179)
        yaw=face_target(start,[0,0],[-1,-.05],.05)
        self.assertLess(yaw,0.)
        self.assertAlmostEqual(math.remainder(yaw-start,math.tau),.0325)
        self.assertEqual(face_target(start,[0,0],[0,0],1),start)
