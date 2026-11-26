import unittest

from midterm.bt.algorithms import transform_fallback_allowed


class TransformFallbackTests(unittest.TestCase):
    def test_accepts_snapshot_within_one_second(self):
        self.assertTrue(transform_fallback_allowed(10_000_000_000, 9_200_000_000, 1.0))

    def test_boundary_is_inclusive(self):
        self.assertTrue(transform_fallback_allowed(10_000_000_000, 9_000_000_000, 1.0))

    def test_rejects_stale_snapshot(self):
        self.assertFalse(transform_fallback_allowed(10_000_000_000, 8_999_999_999, 1.0))

    def test_rejects_unstamped_transform(self):
        self.assertFalse(transform_fallback_allowed(10_000_000_000, 0, 1.0))
