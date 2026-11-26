from math import hypot, pi
import unittest

from midterm.bt.algorithms import choose_approach_pose


class ApproachSelectionTests(unittest.TestCase):
    def test_robots_choose_opposite_approaches_inside_threshold(self):
        one = choose_approach_pose((0.0, 0.0), "robot1", lambda x, y: True)
        two = choose_approach_pose((0.0, 0.0), "robot2", lambda x, y: True)
        self.assertTrue(one[0] > 0.0 and two[0] < 0.0)
        self.assertLessEqual(hypot(one[0], one[1]), 2.0)
        self.assertLessEqual(hypot(two[0], two[1]), 2.0)
        self.assertLess(abs(abs(one[2] - two[2]) - pi), 1e-6)

    def test_occupied_preferred_sample_is_skipped(self):
        pose = choose_approach_pose((0.0, 0.0), "robot1", lambda x, y: x < 1.1)
        self.assertIsNotNone(pose)
        self.assertNotEqual(pose[:2], (1.2, 0.0))

    def test_no_free_sample_returns_none(self):
        self.assertIsNone(choose_approach_pose((0.0, 0.0), "robot1", lambda x, y: False))
