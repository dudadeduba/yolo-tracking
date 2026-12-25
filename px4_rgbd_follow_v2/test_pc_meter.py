import unittest
from types import SimpleNamespace
import numpy as np
from pc_meter import DesktopMeter, Detection, suppress
from depth_estimator import DepthConfig

a=Detection((100,100,200,300),.85,1)
b=Detection((400,100,500,300),.8,2)
new=Detection(a.box,.95,3)
intr=SimpleNamespace(fx=500,fy=500,ppx=320,ppy=240)


class MeterTests(unittest.TestCase):
    def setUp(self):
        self.m=DesktopMeter(DepthConfig())
        self.depth=np.full((480,640),2000,np.uint16)
        self.t=0

    def step(self,ds):
        self.t+=1/30
        return self.m.update(ds,self.depth,.001,intr,self.t)[1]

    def test_duplicate_and_distractor(self):
        small=Detection((110,110,195,160),.95,None)
        self.assertEqual(suppress([small,b,a]),[a,b])
        for _ in range(6):
            est=self.step([small,b,a])
        self.assertEqual(est.target.box,a.box)
        for _ in range(9):
            self.assertIsNone(self.step([b]).observation)

    def test_continuity_and_depth(self):
        for _ in range(6):
            self.step([a])
        self.m.associate=lambda ds,shape: ds
        self.depth.fill(3500)
        for _ in range(4):
            self.assertIsNone(self.step([new]).observation)
        self.assertEqual(self.m.relinks,0)
        self.depth.fill(2000)
        for _ in range(4):
            self.assertIsNone(self.step([new]).observation)
        self.assertEqual(self.step([new]).reason,'OK')
        self.assertEqual(self.m.relinks,1)

    def test_crossing(self):
        second=Detection((210,100,310,300),.8,2)
        for _ in range(6):
            self.step([a,second])
        self.assertEqual(self.step([Detection((155,100,255,300),.95,None)]).reason,'AMBIGUOUS_RESET')

    def test_long_gap(self):
        for _ in range(6):
            self.step([a])
        self.t+=1
        self.assertIsNone(self.step([a]).observation)
        self.m.reset()
        for _ in range(6):
            est=self.step([a])
        self.assertEqual(est.reason,'OK')
