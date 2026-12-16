"""Unit tests for phot's planar ray casting. Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.raycast import cast


class RaycastTest(unittest.TestCase):
    def setUp(self):
        # one box from x 2..4, y -1..1
        self.boxes = np.array([[3.0, 0.0, 1.0, 1.0]])

    def test_hit_along_axes(self):
        d = cast(self.boxes, np.array([[0.0, 0.0]]), np.array([0.0, np.pi]), 10.0)[0]
        self.assertAlmostEqual(d[0], 2.0, places=12)
        self.assertEqual(d[1], 10.0)  # pointing away: capped at max_range

    def test_diagonal(self):
        d = cast(self.boxes, np.array([[0.0, 0.0]]), np.array([np.pi / 8]), 10.0)[0, 0]
        self.assertAlmostEqual(d, 2.0 / np.cos(np.pi / 8), places=12)

    def test_parallel_outside_slab_misses(self):
        d = cast(self.boxes, np.array([[0.0, 2.0]]), np.array([0.0]), 10.0)[0, 0]
        self.assertEqual(d, 10.0)

    def test_inside_box_is_zero(self):
        d = cast(self.boxes, np.array([[3.0, 0.0]]), np.array([0.3]), 10.0)[0, 0]
        self.assertEqual(d, 0.0)

    def test_nearest_of_two(self):
        boxes = np.vstack([self.boxes, [[6.0, 0.0, 0.5, 0.5]]])
        d = cast(boxes, np.array([[0.0, 0.0]]), np.array([0.0]), 10.0)[0, 0]
        self.assertAlmostEqual(d, 2.0, places=12)

    def test_deterministic(self):
        rng = np.random.default_rng(1)
        boxes = np.column_stack([rng.uniform(-5, 5, (50, 2)), rng.uniform(0.05, 0.5, (50, 2))])
        origins = rng.uniform(-5, 5, (20, 2))
        angles = rng.uniform(0, 2 * np.pi, 32)
        a = cast(boxes, origins, angles, 20.0)
        b = cast(boxes, origins, angles, 20.0)
        self.assertTrue(np.array_equal(a, b))


if __name__ == "__main__":
    unittest.main()
