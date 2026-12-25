import unittest
import math
import numpy as np

from tracking import clear, world_point, plan, Track
from run import simulate, metrics, BLOCKS


class SimulationTests(unittest.TestCase):
    def test_camera_right_and_yaw(self):
        np.testing.assert_allclose(world_point([2, 3], 0, 4, 1), [6, 2])
        np.testing.assert_allclose(world_point([2, 3], math.pi/2, 4, 1), [3, 7])

    def test_obstacle_boundaries(self):
        wall = [[1, 1, 2, 2]]
        self.assertFalse(clear([0, 1], [3, 1], wall))
        self.assertFalse(clear([1.5, 0], [1.5, 3], wall))
        self.assertTrue(clear([0, .8], [3, .8], wall))
        self.assertFalse(clear([0, .8], [3, .8], wall, .3))

    def test_recovery(self):
        for seed in (0, 7, 42):
            rows = simulate('normal', seed)
            hidden = [r for r in rows if not r['visible']]
            self.assertTrue(hidden)
            self.assertTrue(all(r['obs'] is None for r in hidden))
            self.assertTrue(any(r['state'] == 'SEARCH' and r['path'] for r in hidden))
            self.assertTrue(any(r['state'] == 'REACQUIRE' for r in rows))
            self.assertEqual(rows[-1]['state'], 'TRACK')
            self.assertLess(abs(rows[-1]['dist'] - 2.2), .4)
            stats = metrics(rows)
            self.assertLess(stats['filtered_rmse_m'], stats['raw_rmse_m'])
            self.assertEqual(stats['guard_count'], 0)
            for previous, current in zip(rows, rows[1:]):
                self.assertTrue(clear(previous['p'], current['p'], BLOCKS, .35))

    def test_outlier(self):
        rows = simulate('outlier')
        for row in rows:
            if 12 <= row['t'] < 12.25:
                self.assertEqual(row['state'], 'PREDICT')
                self.assertLess(np.linalg.norm(row['est'] - row['target']), .4)

    def test_stop(self):
        for case, deadline in [('loss', 8.05), ('pose', 6.)]:
            rows = simulate(case)
            for row in rows:
                if row['t'] >= deadline:
                    self.assertEqual(row['state'], 'HOLD')
                    self.assertFalse(row['path'])
            self.assertLess(np.linalg.norm(rows[-1]['v']), 1e-6)

    def test_no_path_and_stale(self):
        track = Track()
        for i in range(3):
            track.update(i*.05, np.array([5., 1.]))
        self.assertEqual(plan(np.zeros(2), track, [[4, 0, 6, 2]]), [])
        track.update(1.2, np.array([5., 1.]))
        self.assertEqual(track.state, 'HOLD')
