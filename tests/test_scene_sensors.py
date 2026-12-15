"""Tests for the ground-truth scene and the range-sensor model. Written by an AI assistant (Claude Code)."""

import unittest
from pathlib import Path

import numpy as np

from phot.scene import load_scene, parse_scene
from phot.sensors import SensorModel, read, robot_sensor_poses, zone_offsets

ROOT = Path(__file__).resolve().parent.parent
ROOM6 = ROOT / "third_party/dyne/crates/dyne-sim2d/scenes/room6.txt"


class SceneTest(unittest.TestCase):
    def test_walls_and_box(self):
        sc = parse_scene("room 0 0 4 2\nbox 2 0 3 1\n")
        self.assertAlmostEqual(sc.raycast(0.5, 1.5, 1.0, 0.0), 3.5, places=12)  # east wall
        self.assertAlmostEqual(sc.raycast(0.5, 0.5, 1.0, 0.0), 1.5, places=12)  # box face at x = 2

    def test_circle(self):
        sc = parse_scene("room 0 0 10 10\n").with_circles([(5.0, 5.0, 1.0)])
        self.assertAlmostEqual(sc.raycast(1.0, 5.0, 1.0, 0.0), 3.0, places=12)

    def test_moving_box(self):
        sc = parse_scene("room 0 0 10 2\nmovebox b 4 0 5 2\nmove b 10 7 0 8 2\n")
        self.assertAlmostEqual(sc.at_step(0).raycast(1.0, 1.0, 1.0, 0.0), 3.0, places=12)
        self.assertAlmostEqual(sc.at_step(10).raycast(1.0, 1.0, 1.0, 0.0), 6.0, places=12)

    @unittest.skipUnless(ROOM6.exists(), "dyne submodule not checked out")
    def test_tutorial_room(self):
        sc = load_scene(ROOM6)
        self.assertEqual(len(sc.sensors), 54)
        self.assertEqual(len(sc.polys), 3)  # desk, bed, bookshelf


class SensorTest(unittest.TestCase):
    def test_zone_offsets_match_dyne(self):
        m = SensorModel(zones=4, fov=0.5)
        # dyne-wire zone_angle_offset(c, 4, 0.5) = 0.5 * (1.5 - c) / 4
        self.assertTrue(np.allclose(zone_offsets(m), [0.1875, 0.0625, -0.0625, -0.1875], atol=0, rtol=0))

    def test_exact_reading_and_no_target(self):
        sc = parse_scene("room 0 0 10 2\n")
        m = SensorModel(zones=1, fov=0.0, max_range=4.0, noise_m=0.0)
        self.assertAlmostEqual(read(sc, m, 1.0, 1.0, np.pi, None)[0], 1.0, places=12)
        self.assertTrue(np.isnan(read(sc, m, 1.0, 1.0, 0.0, None)[0]))  # wall 9 m away, beyond 4 m

    def test_noise_deterministic(self):
        sc = parse_scene("room 0 0 4 4\n")
        m = SensorModel()
        a = read(sc, m, 2.0, 2.0, 0.3, np.random.default_rng(7))
        b = read(sc, m, 2.0, 2.0, 0.3, np.random.default_rng(7))
        self.assertTrue(np.array_equal(a, b))

    def test_robot_sensors_cover_circle(self):
        poses = robot_sensor_poses(1.0, 2.0, 0.5)
        self.assertEqual(len(poses), 6)
        self.assertAlmostEqual(poses[1][2] - poses[0][2], np.pi / 3, places=12)


if __name__ == "__main__":
    unittest.main()


class VectorisedTest(unittest.TestCase):
    def test_read_many_equals_read(self):
        from phot.sensors import read_many

        sc = parse_scene("room 0 0 4 3\nbox 1 1 2 1.5\n").with_circles([(3.0, 2.0, 0.3)])
        m = SensorModel(zones=16, max_range=3.0)
        poses = [(0.5, 0.5, 0.2), (3.5, 0.4, 2.0), (2.5, 2.5, -1.0)]
        a = [read(sc, m, x, y, yaw, rng) for rng in [np.random.default_rng(5)] for (x, y, yaw) in poses]
        b = read_many(sc, m, poses, np.random.default_rng(5))
        for u, v in zip(a, b):
            self.assertTrue(np.array_equal(u, v, equal_nan=True))
