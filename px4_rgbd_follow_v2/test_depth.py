import unittest
import numpy as np
from depth_estimator import DepthEstimator, DepthConfig


class DepthTests(unittest.TestCase):
    def setUp(self):
        self.cfg = DepthConfig(warmup_frames=3)
        self.est = DepthEstimator(self.cfg)
        self.frame = np.zeros((480, 640), dtype=np.uint16)
        self.box = (150, 130, 450, 370)
        self.scale = 0.001

    def fill(self, depth=2000, background=4000):
        self.frame[:] = background
        x1, y1, x2, y2 = self.box
        # Sampled rows cover 25%,40%,55% of bbox height.
        for ry in (0.25, 0.4, 0.55):
            for rx in (0.25, 0.5, 0.75):
                cx = round(x1+(x2-x1)*rx)
                cy = round(y1+(y2-y1)*ry)
                self.frame[cy-1:cy+2, cx-1:cx+2] = depth

    def test_9_points_and_background_gaps(self):
        self.fill()
        # Make three of the nine sampled points read background.
        x1,y1,x2,y2=self.box
        for ry,rx in ((0.4,0.75),(0.55,0.25),(0.55,0.5)):
            cx=round(x1+(x2-x1)*rx); cy=round(y1+(y2-y1)*ry)
            self.frame[cy-1:cy+2,cx-1:cx+2]=4000
        r=self.est.update(self.frame,self.box,self.scale,1.0)
        self.assertIsNotNone(r)
        self.assertAlmostEqual(r.filtered_m, 2.0, places=2)
        self.assertGreaterEqual(r.support,5)
        self.assertEqual(r.valid_samples,9)

    def test_invalid_depth_returns_none(self):
        self.assertIsNone(self.est.update(self.frame,self.box,self.scale,1.0))

    def test_jump_is_rejected(self):
        self.fill(2000)
        self.est.update(self.frame,self.box,self.scale,1.0)
        self.fill(4000)
        self.assertIsNone(self.est.update(self.frame,self.box,self.scale,1.1))
        self.assertEqual(self.est.last_reason, 'JUMP_REJECTED')

    def test_reacquire_after_gap(self):
        self.fill(2000)
        self.est.update(self.frame,self.box,self.scale,1.0)
        self.fill(3500)
        r=self.est.update(self.frame,self.box,self.scale,2.0)
        self.assertIsNotNone(r)
        self.assertAlmostEqual(r.filtered_m,3.5,places=2)
        self.assertEqual(r.consecutive,1)

    def test_low_support_rejected(self):
        self.frame[:]=0
        x1,y1,x2,y2=self.box
        cx=round(x1+(x2-x1)*.5); cy=round(y1+(y2-y1)*.4)
        self.frame[cy-1:cy+2,cx-1:cx+2]=2000
        self.assertIsNone(self.est.update(self.frame,self.box,self.scale,1.0))

    def test_bad_box_rejected(self):
        self.fill()
        self.assertIsNone(self.est.update(self.frame,(100,100,90,190),self.scale,1.0))

    def test_warmup_counter(self):
        self.fill()
        for k in range(1,4):
            result=self.est.update(self.frame,self.box,self.scale,1.0+k*.05)
            self.assertEqual(result.consecutive,k)

    def test_timestamp_gap_resets_filter(self):
        self.fill(2000)
        self.est.update(self.frame,self.box,self.scale,1.0)
        self.fill(3500)
        r=self.est.update(self.frame,self.box,self.scale,2.0)
        self.assertAlmostEqual(r.filtered_m,3.5,places=2)

if __name__ == '__main__':
    unittest.main()
