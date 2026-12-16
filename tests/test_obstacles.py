"""Tests for the moving-obstacle estimator. Written by an AI assistant (Claude Code)."""

import unittest
from pathlib import Path

import numpy as np

from phot.obstacles import ObstacleParams, Tracker, clusters, detect, readings_to_points
from phot.scene import load_scene, parse_scene
from phot.sensors import SensorModel, read

ROOM6 = Path(__file__).resolve().parent.parent / "third_party/dyne/crates/dyne-sim2d/scenes/room6.txt"


class UnitTest(unittest.TestCase):
    def test_fit_circle(self):
        from phot.obstacles import fit_circle

        ang = np.linspace(-1.0, 1.0, 15)  # near side only
        pts = np.column_stack([2.0 - 0.2 * np.cos(ang), 1.0 + 0.2 * np.sin(ang)])
        c = fit_circle(pts, np.array([1.9, 1.05]), 0.2)
        self.assertLess(np.linalg.norm(c - [2.0, 1.0]), 1e-9)

    def test_signed_distance(self):
        sc = parse_scene("room 0 0 4 2\nbox 2 0 3 1\n")
        d = sc.static_signed_distance(np.array([[0.5, 1.0], [2.5, 0.5], [1.5, 0.5]]))
        self.assertAlmostEqual(d[0], 0.5, places=12)  # nearest wall at x = 0
        self.assertLess(d[1], 0.0)  # inside the box
        self.assertAlmostEqual(d[2], 0.5, places=12)  # box face at x = 2

    def test_clusters(self):
        pts = np.array([[0, 0], [0.1, 0], [3, 3], [0.2, 0.05], [5, 5], [5.05, 5]], dtype=float)
        cl = clusters(pts, 0.15, 2)
        self.assertEqual([c.tolist() for c in cl], [[0, 1, 3], [4, 5]])

    def test_tracker_follows_constant_velocity(self):
        tr = Tracker(ObstacleParams(confirm=2))
        out = []
        for k in range(20):
            out = tr.step(np.array([[0.1 * k, 1.0]]), dt=1.0)
        self.assertEqual(len(out), 1)
        self.assertLess(abs(out[0][0] - 1.9), 0.02)


@unittest.skipUnless(ROOM6.exists(), "dyne submodule not checked out")
class ScenarioTest(unittest.TestCase):
    def test_disc_crossing_tutorial_room(self):
        sc = load_scene(ROOM6)
        model = SensorModel()
        rng = np.random.default_rng(3)
        params = ObstacleParams()
        tr = Tracker(params)
        dt = 1.0 / 15.0
        errors = []
        # 3 s at 15 Hz, 0.4 m/s along y = 1.45 from x = 0.8: free floor, at least 0.2 m from every device
        for k in range(45):
            centre = np.array([0.8 + 0.4 * dt * k, 1.45])
            now = sc.with_circles([(centre[0], centre[1], 0.2)])
            poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
            frames = [read(now, model, x, y, yaw, rng) for x, y, yaw in poses]
            pts, src = readings_to_points(frames, poses, model)
            det = detect(pts, src, sc.static_signed_distance, params)
            est = tr.step(det, dt)
            if k >= 10 and est:
                errors.append(min(np.linalg.norm(e - centre) for e in est))
        self.assertGreater(len(errors), 30)  # tracked in most steps after the first 10
        print(f"\nscenario: disc tracked in {len(errors)}/35 steps; error median {1000 * np.median(errors):.2f} mm, "
              f"max {1000 * max(errors):.2f} mm")
        self.assertLess(np.median(errors), 0.10)


if __name__ == "__main__":
    unittest.main()
