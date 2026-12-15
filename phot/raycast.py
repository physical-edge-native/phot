"""Planar ray casting against axis-aligned boxes (the slab method), vectorised with NumPy.

All arithmetic is IEEE double precision with a fixed order of operations, so the same inputs give the same bits on
the same machine.
"""

from __future__ import annotations

import numpy as np


def cast(boxes: np.ndarray, origins: np.ndarray, angles: np.ndarray, max_range: float) -> np.ndarray:
    """Distance from each origin along each angle to the first box surface, capped at max_range.

    boxes: (n, 4) cx, cy, hx, hy. origins: (p, 2). angles: (r,) radians. Returns (p, r).
    A ray that starts inside a box returns 0.
    """
    boxes = np.asarray(boxes, dtype=np.float64)
    origins = np.asarray(origins, dtype=np.float64)
    angles = np.asarray(angles, dtype=np.float64)
    dx, dy = np.cos(angles), np.sin(angles)  # (r,)
    lo = boxes[:, 0:2] - boxes[:, 2:4]  # (n, 2)
    hi = boxes[:, 0:2] + boxes[:, 2:4]
    ox = origins[:, 0][:, None, None]  # (p, 1, 1)
    oy = origins[:, 1][:, None, None]
    with np.errstate(divide="ignore", invalid="ignore"):
        inv_x = 1.0 / dx[None, :, None]  # (1, r, 1)
        inv_y = 1.0 / dy[None, :, None]
        tx1 = (lo[None, None, :, 0] - ox) * inv_x
        tx2 = (hi[None, None, :, 0] - ox) * inv_x
        ty1 = (lo[None, None, :, 1] - oy) * inv_y
        ty2 = (hi[None, None, :, 1] - oy) * inv_y
    # A ray parallel to an axis: inside the slab means the whole line, outside means never
    par_x = dx[None, :, None] == 0.0
    in_x = (ox >= lo[None, None, :, 0]) & (ox <= hi[None, None, :, 0])
    tx_near = np.where(par_x, np.where(in_x, -np.inf, np.inf), np.minimum(tx1, tx2))
    tx_far = np.where(par_x, np.where(in_x, np.inf, -np.inf), np.maximum(tx1, tx2))
    par_y = dy[None, :, None] == 0.0
    in_y = (oy >= lo[None, None, :, 1]) & (oy <= hi[None, None, :, 1])
    ty_near = np.where(par_y, np.where(in_y, -np.inf, np.inf), np.minimum(ty1, ty2))
    ty_far = np.where(par_y, np.where(in_y, np.inf, -np.inf), np.maximum(ty1, ty2))
    t_near = np.maximum(tx_near, ty_near)  # (p, r, n)
    t_far = np.minimum(tx_far, ty_far)
    hit = (t_far >= t_near) & (t_far >= 0.0)
    t = np.where(hit, np.maximum(t_near, 0.0), np.inf)
    return np.minimum(t.min(axis=2), max_range)
