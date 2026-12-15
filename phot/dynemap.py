"""Dyne's computed room shape as a map: `phi` (signed distance) where observed, solid where not.

Follows Dyne's export rule (crates/dyne-export, SolidRule): a grid point is observed when its weight w > 0; a point
that was not observed counts as solid. `phi` = 1e30 marks an observed point whose distance is not set (far from any
surface); it counts as free. Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

DYNE_SCRIPTS = Path(__file__).resolve().parent.parent / "third_party" / "dyne" / "scripts"
UNSET = 1e29


class DyneMap:
    def __init__(self, vti_path: str | Path):
        if str(DYNE_SCRIPTS) not in sys.path:
            sys.path.insert(0, str(DYNE_SCRIPTS))
        import tutorial_room

        v = tutorial_room.read_vti(str(vti_path))
        nx, ny, _ = v["points"]
        self.nx, self.ny = nx, ny
        self.x0, self.y0 = v["origin"][0], v["origin"][1]
        self.step = v["spacing"][0]
        self.phi = v["arrays"]["phi"].reshape(ny, nx)
        self.w = v["arrays"]["w"].reshape(ny, nx)
        self.observed = self.w > 0.0

    def grid_points(self) -> np.ndarray:
        X, Y = np.meshgrid(self.x0 + self.step * np.arange(self.nx), self.y0 + self.step * np.arange(self.ny))
        return np.column_stack([X.ravel(), Y.ravel()])

    def _index(self, points):
        i = np.clip(np.rint((points[:, 0] - self.x0) / self.step).astype(int), 0, self.nx - 1)
        j = np.clip(np.rint((points[:, 1] - self.y0) / self.step).astype(int), 0, self.ny - 1)
        return j, i

    def free_distance(self, points: np.ndarray) -> np.ndarray:
        """Map's signed distance at the nearest grid point: phi where observed (unset = far, free), -1 where not."""
        j, i = self._index(np.asarray(points))
        return np.where(self.observed[j, i], self.phi[j, i], -1.0)
