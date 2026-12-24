"""Two-state loss draws (issue #98). Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.loss import burst_stats, fixed_lost, pooled_burst_stats, two_state_lost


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


class FixedLossTest(unittest.TestCase):
    def test_exact_share_and_separate_bursts(self):
        for b in (1, 3, 10):
            for n, k in ((375, 56), (375, 112), (380, 0)):
                lost = fixed_lost(np.random.default_rng(b), n, k, b)
                self.assertEqual(int(lost.sum()), k)
        lost = fixed_lost(np.random.default_rng(0), 375, 112, 1)
        self.assertEqual(burst_stats(lost)[1], 1.0)  # b = 1: every loss isolated

    def test_long_run_burst(self):
        share, mean = burst_stats(fixed_lost(np.random.default_rng(2), 200_000, 60_000, 10))
        self.assertEqual(share, 0.3)
        self.assertAlmostEqual(mean, 10, delta=0.5)

    def test_deterministic(self):
        a = fixed_lost(np.random.default_rng(5), 375, 112, 3)
        self.assertTrue(np.array_equal(a, fixed_lost(np.random.default_rng(5), 375, 112, 3)))

    def test_pooled_counts_runs_per_array(self):
        a, b = np.array([0, 0, 1], dtype=bool), np.array([1, 0, 0], dtype=bool)
        self.assertEqual(burst_stats(np.concatenate([a, b]))[1], 2.0)  # joined: one run of 2
        self.assertEqual(pooled_burst_stats([a, b]), (2 / 6, 1.0))  # separate: two runs of 1


if __name__ == "__main__":
    unittest.main()
