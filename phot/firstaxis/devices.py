"""The devices, their Voronoi split of the floor and their neighbours (design record, section 3.1).

Each device owns the floor cells nearest to it among the devices that are alive. The split is rasterised on a square
grid of `GRID_M` over the room's bounding box, clipped to the room's outline. Two devices are neighbours when a cell
of one touches a cell of the other along an edge of the grid. When a device fails, `split` is called again with the
devices that remain: the graph and the cells are recomputed, and the remaining devices take over the failed device's
cells (condition 3 of a Structure-Native Model).

Ties in distance go to the lower device index, so the split is deterministic.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

GRID_M = 0.05
SENSORS_PER_DEVICE = 6  # sensor ids 6k .. 6k + 5 are on device k (the tutorial's scene)


def device_positions(scene) -> np.ndarray:
    """(n, 2) positions of the devices, one per group of six sensors; all six of a group must share a position."""
    sens = scene.sensors
    if len(sens) % SENSORS_PER_DEVICE:
        raise ValueError(f"{len(sens)} sensors is not a multiple of {SENSORS_PER_DEVICE}")
    out = []
    for k in range(len(sens) // SENSORS_PER_DEVICE):
        group = sens[SENSORS_PER_DEVICE * k:SENSORS_PER_DEVICE * (k + 1)]
        xy = {(round(s.x, 9), round(s.y, 9)) for s in group}
        if len(xy) != 1:
            raise ValueError(f"device {k}: its sensors are at {sorted(xy)}, not at one position")
        out.append(next(iter(xy)))
    return np.array(out, dtype=np.float64)


@dataclass(frozen=True)
class Split:
    owner: np.ndarray  # (ny, nx) device index owning each cell, -1 outside the room
    x0: float
    y0: float
    step: float
    alive: tuple[int, ...]
    edges: tuple[tuple[int, int], ...]  # neighbour pairs (i < j), sorted

    def neighbours(self, i: int) -> list[int]:
        return sorted({b for a, b in self.edges if a == i} | {a for a, b in self.edges if b == i})

    def cell_centres(self) -> np.ndarray:
        ny, nx = self.owner.shape
        X, Y = np.meshgrid(self.x0 + self.step * (np.arange(nx) + 0.5), self.y0 + self.step * (np.arange(ny) + 0.5))
        return np.stack([X, Y], axis=-1)

    def owner_at(self, points: np.ndarray) -> np.ndarray:
        """Owner of the cell containing each point (-1 outside)."""
        ny, nx = self.owner.shape
        p = np.asarray(points, dtype=np.float64)
        i = np.floor((p[:, 0] - self.x0) / self.step).astype(int)
        j = np.floor((p[:, 1] - self.y0) / self.step).astype(int)
        ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        out = np.full(len(p), -1)
        out[ok] = self.owner[j[ok], i[ok]]
        return out


def _inside_polygon(px: np.ndarray, py: np.ndarray, ring) -> np.ndarray:
    ring = np.asarray(ring, dtype=np.float64)
    inside = np.zeros(px.shape, dtype=bool)
    n = len(ring)
    for a in range(n):
        x1, y1 = ring[a]
        x2, y2 = ring[(a + 1) % n]
        crosses = (y1 > py) != (y2 > py)
        with np.errstate(divide="ignore", invalid="ignore"):
            xint = x1 + (py - y1) * (x2 - x1) / (y2 - y1)
        inside ^= crosses & (px < xint)
    return inside


def split(positions: np.ndarray, room_ring, alive=None, step: float = GRID_M) -> Split:
    """The Voronoi split of the room among the alive devices (all by default), and its neighbour graph."""
    positions = np.asarray(positions, dtype=np.float64)
    alive = tuple(range(len(positions))) if alive is None else tuple(sorted(alive))
    if not alive:
        raise ValueError("no device is alive")
    ring = np.asarray(room_ring, dtype=np.float64)
    x0, y0 = ring.min(axis=0)
    x1, y1 = ring.max(axis=0)
    nx = int(np.ceil((x1 - x0) / step - 1e-9))
    ny = int(np.ceil((y1 - y0) / step - 1e-9))
    X, Y = np.meshgrid(x0 + step * (np.arange(nx) + 0.5), y0 + step * (np.arange(ny) + 0.5))
    inside = _inside_polygon(X, Y, ring)
    al = np.array(alive)
    d2 = (X[..., None] - positions[al, 0]) ** 2 + (Y[..., None] - positions[al, 1]) ** 2
    owner = al[np.argmin(d2, axis=-1)]  # argmin takes the first minimum: the lower index wins a tie
    owner = np.where(inside, owner, -1)
    pairs = set()
    for a, b in ((owner[:, :-1], owner[:, 1:]), (owner[:-1, :], owner[1:, :])):
        m = (a != b) & (a >= 0) & (b >= 0)
        for u, v in zip(a[m].tolist(), b[m].tolist()):
            pairs.add((min(u, v), max(u, v)))
    return Split(owner, float(x0), float(y0), float(step), alive, tuple(sorted(pairs)))
