import unittest

from midterm.bt.algorithms import (
    exploration_partition_keep_left,
    partition_cells,
    within_threshold,
)


class PartitionAndSuccessTests(unittest.TestCase):
    def test_partition_maps_are_complementary_with_overlap(self):
        data = [0] * 5
        left = partition_cells(data, 5, 1, -2.5, 1.0, 0.0, 0.5, True)
        right = partition_cells(data, 5, 1, -2.5, 1.0, 0.0, 0.5, False)
        self.assertEqual(left, [0, 0, 0, 100, 100])
        self.assertEqual(right, [100, 100, 0, 0, 0])

    def test_two_metre_boundary_is_inclusive(self):
        self.assertTrue(within_threshold((2.0, 0.0), (0.0, 0.0)))
        self.assertFalse(within_threshold((2.01, 0.0), (0.0, 0.0)))

    def test_completed_robot_switches_to_peer_partition(self):
        self.assertTrue(exploration_partition_keep_left("robot1", False))
        self.assertFalse(exploration_partition_keep_left("robot2", False))
        self.assertFalse(exploration_partition_keep_left("robot1", True))
        self.assertTrue(exploration_partition_keep_left("robot2", True))
