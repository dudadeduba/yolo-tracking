import math
import unittest
from follow_core import Follower, Settings, Observation


class FollowerTests(unittest.TestCase):
    def setUp(self):
        self.f = Follower(Settings())
        self.now = 123.0

    def obs(self, distance, bearing=0, age=0, confidence=0.95):
        return Observation(self.now-age, math.radians(bearing), distance, confidence)

    def test_no_target(self):
        c = self.f.command(None, self.now)
        self.assertEqual(c.forward_m_s, 0)
        self.assertEqual(c.yaw_rate_deg_s, 0)

    def test_far(self):
        c = self.f.command(self.obs(3.5), self.now)
        self.assertGreater(c.forward_m_s, 0)
        self.assertLessEqual(c.forward_m_s, 0.2)

    def test_right(self):
        c = self.f.command(self.obs(3.0, bearing=8), self.now)
        self.assertGreater(c.yaw_rate_deg_s, 0)

    def test_left(self):
        c = self.f.command(self.obs(3.0, bearing=-8), self.now)
        self.assertLess(c.yaw_rate_deg_s, 0)

    def test_yaw_first(self):
        c = self.f.command(self.obs(3.0, bearing=20), self.now)
        self.assertEqual(c.forward_m_s, 0)

    def test_too_close_does_not_reverse(self):
        c = self.f.command(self.obs(0.9), self.now)
        self.assertEqual(c.forward_m_s, 0)
        self.assertEqual(c.yaw_rate_deg_s, 0)

    def test_stale(self):
        c = self.f.command(self.obs(3.5, age=1), self.now)
        self.assertEqual(c.forward_m_s, 0)
        self.assertEqual(c.yaw_rate_deg_s, 0)

    def test_invalid(self):
        c = self.f.command(self.obs(float('nan')), self.now)
        self.assertEqual(c.forward_m_s, 0)

    def test_default_hover(self):
        c = self.f.command(self.obs(2.2), self.now)
        self.assertEqual(c.forward_m_s, 0)
        self.assertEqual(c.down_m_s, 0)
        self.assertEqual(c.right_m_s, 0)


if __name__ == '__main__':
    unittest.main()
