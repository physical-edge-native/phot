"""Tests for Dyne's shape map. Written by an AI assistant (Claude Code)."""

import unittest
from pathlib import Path

import numpy as np

from phot.dynemap import DyneMap

VTI = Path(__file__).resolve().parent.parent / "target/dyne-room/tutorial/shape.vti"


@unittest.skipUnless(VTI.exists(), "run scripts/dyne_room.sh first")
class DyneMapTest(unittest.TestCase):
    def test_free_and_solid(self):
        m = DyneMap(VTI)
        d = m.free_distance(np.array([[1.8, 1.45], [3.1, 1.0]]))  # middle of the room; inside the bed
        self.assertGreater(d[0], 0.0)
        self.assertLess(d[1], 0.0)


if __name__ == "__main__":
    unittest.main()
