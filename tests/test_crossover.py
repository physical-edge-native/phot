"""Byte formulas of the raw-or-summary study. Written by an AI assistant (Claude Code)."""

import unittest

from phot.crossover import (SweepPoint, frame_bytes, per_second, raw_bytes_per_device, simulated, summary_bytes)


class CrossoverBytesTest(unittest.TestCase):
    def test_frame_matches_first_comparison(self):
        self.assertEqual(frame_bytes(64, "dyne-wire"), 1056)  # S1b's frame
        self.assertEqual(6 * frame_bytes(64, "dyne-wire"), 6336)  # S1b's uplink per step
        self.assertEqual(frame_bytes(64, "compact"), 32 + 128)

    def test_raw_per_device(self):
        p = SweepPoint(rows=8, cols=8, sensors=6, rate_hz=15.0)
        self.assertEqual(raw_bytes_per_device(p, "dyne-wire"), 6336)
        self.assertEqual(per_second(6336, 15.0), 95040.0)

    def test_summary(self):
        self.assertEqual(summary_bytes(0, 0), 8)
        self.assertEqual(summary_bytes(10, 2), 8 + 80 + 40)

    def test_simulated_points(self):
        self.assertTrue(simulated(SweepPoint(48, 64, 6, 15.0)))
        self.assertFalse(simulated(SweepPoint(240, 320, 6, 15.0)))  # 320 zones per frame
        self.assertFalse(simulated(SweepPoint(8, 8, 12, 15.0)))  # 108 sensors
        self.assertTrue(simulated(SweepPoint(8, 8, 1, 15.0)))


if __name__ == "__main__":
    unittest.main()
