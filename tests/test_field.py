"""Tests for phot's field sampling. Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.field import abs_error, sample


class FieldTest(unittest.TestCase):
    def setUp(self):
        x = np.arange(5) * 0.5
        y = np.arange(4) * 0.5
        X, Y = np.meshgrid(x, y)
        self.f = {"x0": 0.0, "y0": 0.0, "step": 0.5, "nx": 5, "ny": 4, "T": 2.0 * X + 3.0 * Y + 1.0}

    def test_linear_field_is_exact(self):
        pts = np.array([[0.3, 0.7], [1.9, 1.4], [0.0, 0.0], [2.0, 1.5]])
        want = 2.0 * pts[:, 0] + 3.0 * pts[:, 1] + 1.0
        self.assertTrue(np.allclose(sample(self.f, pts), want, rtol=0, atol=1e-12))

    def test_clamped_outside(self):
        self.assertAlmostEqual(sample(self.f, np.array([[-1.0, 0.0]]))[0], 1.0, places=12)

    def test_abs_error(self):
        g = dict(self.f, T=self.f["T"] + 0.25)
        e = abs_error(g, self.f, np.array([[1.0, 1.0], [0.2, 0.3]]))
        self.assertTrue(np.allclose(e, 0.25, rtol=0, atol=1e-12))


if __name__ == "__main__":
    unittest.main()
