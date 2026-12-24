"""Two-state loss draws (issue #98). Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.loss import burst_stats, two_state_lost


class TwoStateLossTest(unittest.TestCase):
    def test_deterministic(self):
        a = two_state_lost(np.random.default_rng(7), 500, 0.3, 10)
        b = two_state_lost(np.random.default_rng(7), 500, 0.3, 10)
        self.assertTrue(np.array_equal(a, b))

    def test_zero_loss(self):
        self.assertFalse(two_state_lost(np.random.default_rng(0), 100, 0.0, 3).any())

    def test_long_run_matches_parameters(self):
        for p, burst in ((0.15, 3), (0.3, 3), (0.15, 10), (0.3, 10)):
            share, mean = burst_stats(two_state_lost(np.random.default_rng(1), 400_000, p, burst))
            self.assertAlmostEqual(share, p, delta=0.01)
            self.assertAlmostEqual(mean, burst, delta=0.05 * burst)

    def test_burst_stats(self):
        lost = np.array([1, 1, 0, 1, 0, 0, 1, 1, 1], dtype=bool)
        self.assertEqual(burst_stats(lost), (6 / 9, 2.0))
        self.assertEqual(burst_stats(np.zeros(4, dtype=bool)), (0.0, None))


if __name__ == "__main__":
    unittest.main()
