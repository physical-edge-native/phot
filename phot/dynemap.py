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
    def __init__(self, vti_path: str | Path | None = None, *, arrays: dict | None = None):
        """From Dyne's shape `.vti`, or from `arrays` (nx, ny, x0, y0, step, phi, w as (ny, nx) arrays)."""
        if arrays is not None:
            self.nx, self.ny = arrays["nx"], arrays["ny"]
            self.x0, self.y0, self.step = arrays["x0"], arrays["y0"], arrays["step"]
            self.phi, self.w = arrays["phi"], arrays["w"]
            self.observed = self.w > 0.0
            return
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


def read_snapshot_csv(path: str | Path, like: "DyneMap") -> "DyneMap":
    """One of dyne-sim2d's --snapshot-every files (columns gx, gy, x, y, phi, d, w, truth), on the grid of `like`."""
    data = np.loadtxt(path, delimiter=",", skiprows=1, usecols=(0, 1, 4, 6))
    phi = np.full((like.ny, like.nx), np.nan)
    w = np.zeros((like.ny, like.nx))
    gi, gj = data[:, 0].astype(int), data[:, 1].astype(int)
    phi[gj, gi] = data[:, 2]
    w[gj, gi] = data[:, 3]
    return DyneMap(arrays={"nx": like.nx, "ny": like.ny, "x0": like.x0, "y0": like.y0, "step": like.step,
                           "phi": phi, "w": w})
