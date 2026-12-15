"""Tests for the robot's paths. Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.paths import headings, positions


class PathsTest(unittest.TestCase):
    def test_positions_constant_speed(self):
        poly = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])
        pos = positions(poly, 0.5, 0.5)  # 0.25 m per step, 2 m in total: 8 steps + start
        self.assertEqual(len(pos), 9)
        self.assertTrue(np.allclose(pos[4], [1.0, 0.0]))
        self.assertTrue(np.allclose(pos[-1], [1.0, 1.0]))
        self.assertTrue(np.allclose(np.linalg.norm(np.diff(pos, axis=0), axis=1), 0.25))

    def test_headings(self):
        poly = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0]])
        h = headings(poly, np.array([[0.5, 0.0], [1.0, 0.5]]))
        self.assertAlmostEqual(h[0], 0.0)
        self.assertAlmostEqual(h[1], np.pi / 2)


if __name__ == "__main__":
    unittest.main()
