import math
import unittest
from offboard_guard import Alignment, Guard, Pose


class Handoff(unittest.TestCase):
    def test_alignment(self):
        a=Alignment(Pose(3,4,5,math.pi/2),Pose(10,20,-1,0))
        p=a.convert(Pose(4,6,6,0))
        for x,y in zip((p.x,p.y,p.z,p.yaw),(12,21,-2,math.pi/2)):
            self.assertAlmostEqual(x,y)
        b=Alignment(Pose(0,0,0,0),Pose(0,0,0,0))
        self.assertEqual(b.convert(Pose(1,2,3,1)),Pose(1,-2,-3,-1))

    def start(self):
        g=Guard()
        for k in ['mode','airborne','pilot','valid']:
            g.update(k,10.,True)
        g.update('state',10.,'TRACK')
        g.update('local',10.,Pose(0,0,-1,0))
        g.update('odom',10.,Pose(0,0,1,0))
        g.update('resets',10.,(1,1,1))
        self.assertTrue(g.adopt(10.))
        g.update('ref',10.02,Pose(.8,0,1,1))
        p=g.tick(10.05)
        self.assertAlmostEqual(p.x,.0325)
        self.assertAlmostEqual(p.yaw,-.0325)
        return g

    def test_no_reentry(self):
        for k,bad in [('mode',False),('airborne',False),('pilot',False),('resets',(1,2,1))]:
            g=self.start()
            g.update(k,10.06,bad)
            g.update(k,10.07,True)
            self.assertIsNone(g.tick(10.08))
            self.assertEqual(g.phase,'EXIT')
            with self.assertRaises(RuntimeError):
                g.adopt(10.09)

    def test_cancel_old_ref(self):
        g=self.start()
        g.invalidate(10.075)
        g.update('ref',10.07,Pose(1,1,1,0))
        self.assertEqual(g.tick(10.10),Pose(0,0,-1,0))
        self.assertEqual(g.phase,'WAIT')

    def test_latched_hold(self):
        for k,v in [('state','PLANNER_REJECTED'),('ref',Pose(math.nan,0,0,0)),
                    ('ref',Pose(3,0,1,0)),('odom',Pose(2,0,1,0))]:
            g=self.start()
            g.update(k,10.06,v)
            fixed=g.tick(10.08)
            self.assertEqual(g.phase,'HOLD')
            g.update('local',10.1,Pose(.2,0,-1,0))
            g.update('ref',10.1,Pose(.3,0,1,0))
            self.assertEqual(g.tick(10.11),fixed)

    def test_loss_timeout(self):
        g=self.start()
        self.assertEqual(g.tick(10.18),Pose(0,0,-1,0))
        self.assertEqual(g.reason,'REFERENCE_TIMEOUT')
        self.assertIsNone(g.tick(10.25))
        self.assertEqual(g.phase,'EXIT')

    def test_no_bootstrap(self):
        g=Guard()
        self.assertIsNone(g.tick(0.))
        self.assertFalse(g.adopt(0.))
        self.assertEqual(g.phase,'EXIT')
