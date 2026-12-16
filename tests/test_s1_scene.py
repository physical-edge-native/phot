"""Dyne scene text for set-up S1 (robot alone). Written by an AI assistant (Claude Code)."""

import unittest

import numpy as np

from phot.scenarios import robot_scene_text

ROOM = "room 0 0 3.6 2.7\nbox 0 0 1 1 0.7\nsensor 0 0.5 1.0 0 1.0\nsensor 1 0.5 1.0 60 1.0\n"


class S1SceneTest(unittest.TestCase):
    def test_robot_sensors_replace_device_sensors(self):
        poses = [[(1.0, 1.5, 0.0), (1.0, 1.5, np.pi / 2)], [(1.1, 1.5, 0.0), (1.1, 1.5, np.pi / 2)]]
        t = robot_scene_text(ROOM, poses)
        lines = t.strip().split("\n")
        self.assertIn("room 0 0 3.6 2.7", lines)
        self.assertIn("box 0 0 1 1 0.7", lines)
        self.assertNotIn("sensor 0 0.5 1.0 0 1.0", lines)
        self.assertIn("sensor 0 1.000000 1.500000 0.000000 0.3", lines)
        self.assertIn("sensor 1 1.000000 1.500000 90.000000 0.3", lines)
        self.assertIn("movesensor 0 1 1.100000 1.500000 0.000000", lines)
        self.assertIn("movesensor 1 1 1.100000 1.500000 90.000000", lines)
        steps = [ln.split()[2] for ln in lines if ln.startswith("movesensor")]
        self.assertEqual(steps, ["1", "1"])  # the first pose is the `sensor` line

    def test_moved_box(self):
        poses = [[(1.0, 1.5, 0.0)]] * 3
        box = {"first": [2.65, 2.0, 2.95, 2.2], "second": [0.3, 2.0, 0.6, 2.2], "move_step": 1}
        t = robot_scene_text(ROOM, poses, box, 4)
        self.assertIn("movebox moved_box 2.65 2.0 2.95 2.2 0.3", t)
        self.assertIn("move moved_box 4 0.3 2.0 0.6 2.2", t)


if __name__ == "__main__":
    unittest.main()
