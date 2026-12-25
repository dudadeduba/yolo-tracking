import math
from types import SimpleNamespace
import unittest

import numpy as np

from depth_estimator import DepthConfig
from follow_core import Follower, Settings, Observation
from target_tracker import Detection, TargetTracker, position


INTR = SimpleNamespace(ppx=320, ppy=240, fx=500, fy=500)
A = Detection((270, 190, 370, 290), .85, 1)
B = Detection((450, 190, 550, 290), .99, 2)


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.frame = np.full((480, 640), 3000, dtype=np.uint16)
        self.tracker = TargetTracker(DepthConfig())
        self.follower = Follower(Settings())
        self.t = 0.

    def step(self, *detections, count=1):
        for _ in range(count):
            self.t += 1/30
            result = self.tracker.update(detections, self.frame, .001, INTR, self.t)
        return result, self.follower.command(result.observation, self.t)

    def test_lock_despite_confidence_and_order(self):
        self.step(A)
        self.frame[:, 425:] = 1200
        est, cmd = self.step(B, A, count=2)
        self.assertEqual(est.locked_id, 1)
        self.assertAlmostEqual(est.frd[0], 3, places=5)
        self.assertEqual(cmd.forward_m_s, .2)
        self.assertEqual(cmd.yaw_rate_deg_s, 0)

    def test_first_frame_tie_break_by_confidence(self):
        est, cmd = self.step(A, B, count=3)
        self.assertEqual(est.locked_id, 2)
        self.assertAlmostEqual(est.frd[1], 1.08, places=5)
        self.assertEqual(cmd.forward_m_s, 0)
        self.assertEqual(cmd.yaw_rate_deg_s, 12)

    def test_loss_then_warmup(self):
        self.step(A, count=3)
        est, cmd = self.step(B)
        self.assertEqual(est.reason, "LOCK_LOST")
        self.assertEqual(cmd.forward_m_s, 0)
        self.assertEqual(cmd.yaw_rate_deg_s, 0)
        self.assertIsNone(self.step(A, B, count=2)[0].observation)
        self.assertIsNotNone(self.step(A, B)[0].observation)

    def test_new_id_at_same_location_requires_reset(self):
        self.step(A)
        other = Detection(A.box, .98, 10)
        self.assertIsNone(self.step(other, count=40)[0].observation)
        self.tracker.reset()
        self.assertEqual(self.step(other)[0].depth.consecutive, 1)

    def test_ambiguous_crossing(self):
        self.step(A, count=3)
        self.step(A, Detection((300, 200, 400, 300), .99, 2))
        self.assertEqual(self.step(A, B, count=4)[0].reason, "AMBIGUOUS_RESET")
        self.tracker.reset()
        self.assertEqual(self.step(A, count=3)[0].reason, "OK")

    def test_no_track_id(self):
        self.assertIsNone(self.step(Detection(A.box, .99, None), count=3)[0].locked_id)

    def test_pitch(self):
        self.tracker = TargetTracker(DepthConfig(), 30)
        est, _ = self.step(B, count=3)
        f, r, d = est.frd
        self.assertAlmostEqual(f, 3*math.cos(math.pi/6), places=5)
        self.assertAlmostEqual(d, 1.5, places=5)
        self.assertAlmostEqual(est.observation.bearing_rad, math.atan2(1.08, f))
        self.assertEqual(position((170, 90, 270, 190), 2, INTR, 0), (2, -.4, -.4))

    def test_ema_lag(self):
        self.frame.fill(1700)
        self.step(A, count=3)
        self.frame.fill(1400)
        est, cmd = self.step(A)
        self.assertGreater(est.frd[0], 1.5)
        self.assertEqual(cmd.status, "TOO_CLOSE")

    def test_invalid_and_near_depth(self):
        self.step(A, count=3)
        self.frame.fill(0)
        self.assertIsNone(self.step(A)[0].observation)
        self.frame.fill(3000)
        self.frame[209:220] = 200
        self.assertEqual(self.step(A)[0].reason, "BELOW_MIN_DEPTH")

    def test_persistent_background_does_not_bypass_jump_gate(self):
        self.step(A, count=3)
        self.frame.fill(4500)
        est, cmd = self.step(A, count=40)
        self.assertEqual(est.reason, "JUMP_REJECTED")
        self.assertEqual(cmd.forward_m_s, 0)

    def test_nan_time(self):
        cmd = self.follower.command(Observation(math.nan, 0, 3, .9), self.t)
        self.assertEqual(cmd.status, "INVALID")
