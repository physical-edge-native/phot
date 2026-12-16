"""Unit tests for phot's disc-box collisions. Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.collision import clearance, collides, path_samples


class CollisionTest(unittest.TestCase):
    def setUp(self):
        self.boxes = np.array([[0.0, 0.0, 1.0, 1.0]])  # x, y in -1..1

    def test_clearance_side_corner_inside(self):
        c = clearance(self.boxes, np.array([[3.0, 0.0], [4.0, 5.0], [0.5, 0.5]]))
        self.assertAlmostEqual(c[0], 2.0, places=12)
        self.assertAlmostEqual(c[1], 5.0, places=12)  # corner (1, 1) to (4, 5)
        self.assertEqual(c[2], 0.0)

    def test_collides(self):
        got = collides(self.boxes, np.array([[1.1, 0.0], [1.3, 0.0]]), 0.2)
        self.assertEqual(got.tolist(), [True, False])

    def test_path_samples(self):
        s = path_samples([0.0, 0.0], [1.0, 0.0], 0.3)
        self.assertEqual(len(s), 5)  # ceil(1 / 0.3) = 4 intervals
        self.assertTrue(np.array_equal(s[0], [0.0, 0.0]))
        self.assertTrue(np.array_equal(s[-1], [1.0, 0.0]))
        self.assertLessEqual(np.max(np.linalg.norm(np.diff(s, axis=0), axis=1)), 0.3)

    def test_path_through_box(self):
        s = path_samples([-3.0, 0.0], [3.0, 0.0], 0.05)
        self.assertTrue(collides(self.boxes, s, 0.1).any())
        s2 = path_samples([-3.0, 2.0], [3.0, 2.0], 0.05)
        self.assertFalse(collides(self.boxes, s2, 0.1).any())


if __name__ == "__main__":
    unittest.main()
