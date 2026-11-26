import unittest

from midterm.bt.algorithms import response_retry_ready


class ResponseRetryTests(unittest.TestCase):
    def test_retry_is_blocked_during_exploration_cooldown(self):
        self.assertFalse(response_retry_ready(19, 20))

    def test_retry_boundary_is_inclusive(self):
        self.assertTrue(response_retry_ready(20, 20))
