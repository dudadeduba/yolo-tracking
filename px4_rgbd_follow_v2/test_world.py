import math
import unittest
import numpy as np
from follow_world import transform_point, FollowWorld, observation_goal


class WorldTests(unittest.TestCase):
    def test_optical_and_lever_arm(self):
        np.testing.assert_allclose(transform_point([.4,.2,3],[1,2,3],[-.5,.5,-.5,.5]),[4,1.6,2.8])
        a=math.pi/4
        np.testing.assert_allclose(transform_point([2,0,0],[1,2,3],[0,0,math.sin(a),math.cos(a)]),[1,4,3])
        with self.assertRaises(ValueError):
            transform_point([1,2,3],[0,0,0],[0,0,0,0])

    def test_goal_and_occlusion(self):
        p=np.array([0.,0.,1.])
        center=np.array([5.,0.,1.])
        direct=observation_goal(p,center,np.array([[5.,0.,1.]]))
        np.testing.assert_allclose(direct,[2.8,0,1],atol=1e-8)
        detour=observation_goal(p,center,np.array([[4.,0.,1.],direct]))
        self.assertGreater(np.linalg.norm(detour-direct),.44)
        self.assertAlmostEqual(np.linalg.norm(detour[:2]-center[:2]),2.2)
        a=np.arange(48)*math.tau/48
        ring=np.stack([5+2.2*np.cos(a),2.2*np.sin(a),np.ones(48)],axis=1)
        self.assertIsNone(observation_goal(p,center,ring))

    def test_noise_dropout_and_rate(self):
        f=FollowWorld()
        for i in range(20):
            f.observe(i*.05,np.array([4.+.01*i,0.,.8]))
        self.assertEqual(f.track.state,'TRACK')
        self.assertTrue(f.should_send(1.,f.center()))
        self.assertFalse(f.should_send(1.5,f.center()+1))
        self.assertFalse(f.should_send(2.1,f.center()+.01))
        f.observe(1.,np.array([10.,4.,8.]))
        self.assertIsNone(f.center())
        for i in range(21,75):
            f.observe(i*.05,None)
        self.assertEqual(f.track.state,'SEARCH')
        self.assertLessEqual(np.linalg.norm(f.center()[:2]-f.track.anchor),.90001)
        self.assertEqual(f.center()[2],.8)
        f.observe(4.05,None)
        self.assertEqual(f.track.state,'HOLD')
