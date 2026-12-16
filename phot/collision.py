"""Collisions of a disc-shaped robot with the room's axis-aligned boxes, in the plane.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np


def clearance(boxes: np.ndarray, centres: np.ndarray) -> np.ndarray:
    """Distance from each centre (p, 2) to the nearest box footprint (n, 4: cx, cy, hx, hy); 0 inside a box."""
    boxes = np.asarray(boxes, dtype=np.float64)
    c = np.asarray(centres, dtype=np.float64)[:, None, :]  # (p, 1, 2)
    d = np.abs(c - boxes[None, :, 0:2]) - boxes[None, :, 2:4]  # (p, n, 2)
    outside = np.sqrt(np.sum(np.maximum(d, 0.0) ** 2, axis=2))  # (p, n)
    return outside.min(axis=1)


def path_samples(start, end, step: float) -> np.ndarray:
    """Points along the straight path from start to end, at most `step` apart, both ends included."""
    start = np.asarray(start, dtype=np.float64)
    end = np.asarray(end, dtype=np.float64)
    n = max(1, int(np.ceil(np.linalg.norm(end - start) / step)))
    t = np.arange(n + 1, dtype=np.float64) / n
    return start[None, :] + t[:, None] * (end - start)[None, :]


def collides(boxes: np.ndarray, centres: np.ndarray, radius: float) -> np.ndarray:
    """Whether a disc of `radius` at each centre overlaps a box (touching counts as no overlap)."""
    return clearance(boxes, centres) < radius
