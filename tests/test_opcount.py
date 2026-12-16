"""Operation counters of the obstacle estimator agree with the closed-form formulas, and do not change results.

Written by an AI assistant (Claude Code)."""

import unittest
from pathlib import Path

import numpy as np

from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, fit_circle, readings_to_points
from phot.opcount import Ops, fit_iteration, formula
from phot.scene import load_scene
from phot.sensors import SensorModel, read

ROOM6 = Path(__file__).resolve().parent.parent / "third_party/dyne/crates/dyne-sim2d/scenes/room6.txt"


class OpCountTest(unittest.TestCase):
    def test_fit_stopped_early(self):
        # two identical points: J has rank 1, so the determinant test stops the first iteration
        ops = Ops()
        pts = np.array([[1.0, 1.0], [1.0, 1.0]])
        fit_circle(pts, np.array([1.2, 1.0]), 0.2, ops=ops)
        self.assertEqual(ops.fits, [(2, 1, True)])
        self.assertEqual(ops.count["fit"], fit_iteration(2, True))
        self.assertEqual(formula(ops)["fit"], ops.count["fit"])

    def test_counters_match_formulas_and_results_unchanged(self):
        sc = load_scene(ROOM6)
        model = SensorModel()
        params = ObstacleParams()
        poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
        robot = np.array([2.0, 1.25])
        results = []
        for counted in (False, True):
            rng = np.random.default_rng(5)
            tr = Tracker(params)
            out = []
            for k in range(20):
                centre = np.array([0.8 + 0.03 * k, 1.45])
                now = sc.with_circles([(centre[0], centre[1], 0.2), (robot[0], robot[1], 0.15)])
                frames = [read(now, model, x, y, yaw, rng) for x, y, yaw in poses]
                ops = Ops() if counted else None
                pts, src = readings_to_points(frames, poses, model, ops)
                pts, src = drop_near(pts, src, robot, 0.2, ops)
                det = detect(pts, src, sc.static_signed_distance, params, ops)
                est = tr.step(det, 1.0 / 15.0, ops)
                out.append((det.tobytes(), [e.tobytes() for e in est]))
                if counted:
                    self.assertEqual(formula(ops), ops.count, f"step {k}")
                    self.assertGreater(ops.count["clusters"], 0)
                    self.assertEqual(sum(ops.per_unit.values()), ops.count["points"])
            results.append(out)
        self.assertEqual(results[0], results[1])


if __name__ == "__main__":
    unittest.main()
