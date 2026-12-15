"""Moving-obstacle estimator, the same in every set-up of the first effect study.

1. Points: each zone's reading becomes a point in the plane, from its sensor's pose.
2. Candidates: points where the room-shape map says the space is free by more than `surface_margin` (not on a known
   wall or piece of furniture).
3. Clusters: points within `eps` of each other join one cluster (single linkage, in a fixed order); clusters with
   fewer than `min_points` are dropped.
4. Centre: a circle of `nominal_radius` is fitted to the cluster's points by least squares (Gauss-Newton, fixed
   iterations), starting from the centroid moved by `nominal_radius` away from the sensors that saw it, since a disc
   is seen on its near side. A real obstacle of another size or shape biases the centre; that bias is part of the
   measured error.
5. Tracking: nearest neighbour within `gate`, a constant-velocity (alpha-beta) filter per track; a track is reported
   after `confirm` hits and dropped after `max_misses` steps without a cluster.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from phot.sensors import SensorModel, zone_offsets


@dataclass(frozen=True)
class ObstacleParams:
    surface_margin: float = 0.05  # metres
    eps: float = 0.15
    min_points: int = 2
    nominal_radius: float = 0.2  # people-like disc
    gate: float = 0.5
    alpha: float = 0.6
    beta: float = 0.3
    confirm: int = 2
    max_misses: int = 3


def readings_to_points(frames, poses, model: SensorModel):
    """frames: list of (zones,) arrays (NaN = no target); poses: list of (x, y, yaw). Returns points (k, 2) and the
    sensor position each point came from (k, 2)."""
    offs = zone_offsets(model)
    pts, src = [], []
    for d, (x, y, yaw) in zip(frames, poses):
        ok = ~np.isnan(d)
        th = yaw + offs[ok]
        pts.append(np.column_stack([x + d[ok] * np.cos(th), y + d[ok] * np.sin(th)]))
        src.append(np.tile([x, y], (int(ok.sum()), 1)))
    if not pts:
        return np.zeros((0, 2)), np.zeros((0, 2))
    return np.vstack(pts), np.vstack(src)


def clusters(points: np.ndarray, eps: float, min_points: int) -> list[np.ndarray]:
    """Single-linkage clusters as lists of point indices, in order of their smallest index."""
    n = len(points)
    if n == 0:
        return []
    d2 = np.sum((points[:, None, :] - points[None, :, :]) ** 2, axis=2)
    adj = d2 <= eps * eps
    label = -np.ones(n, dtype=int)
    out = []
    for i in range(n):
        if label[i] >= 0:
            continue
        label[i] = len(out)
        stack, members = [i], [i]
        while stack:
            j = stack.pop()
            for k in np.nonzero(adj[j] & (label < 0))[0]:
                label[k] = label[i]
                stack.append(int(k))
                members.append(int(k))
        out.append(np.array(sorted(members)))
    return [m for m in out if len(m) >= min_points]


def detect(points, sources, free_distance, p: ObstacleParams) -> np.ndarray:
    """Estimated obstacle centres (m, 2) in one step. `free_distance(points)` is the map's signed distance."""
    if len(points) == 0:
        return np.zeros((0, 2))
    keep = free_distance(points) > p.surface_margin
    pts, src = points[keep], sources[keep]
    centres = []
    for idx in clusters(pts, p.eps, p.min_points):
        c = pts[idx].mean(axis=0)
        away = c - src[idx].mean(axis=0)
        norm = np.linalg.norm(away)
        if norm > 0:
            c = c + p.nominal_radius * away / norm
        centres.append(fit_circle(pts[idx], c, p.nominal_radius))
    return np.asarray(centres).reshape(-1, 2)


def fit_circle(points: np.ndarray, start: np.ndarray, radius: float, iterations: int = 10) -> np.ndarray:
    """Centre c minimising sum (|p - c| - radius)^2 over the points, by Gauss-Newton from `start`."""
    c = np.asarray(start, dtype=np.float64).copy()
    for _ in range(iterations):
        d = points - c
        r = np.sqrt(np.sum(d * d, axis=1))
        r = np.maximum(r, 1e-9)
        res = r - radius
        J = -d / r[:, None]  # d(res)/dc
        JTJ = J.T @ J
        if abs(np.linalg.det(JTJ)) < 1e-12:
            break
        c = c - np.linalg.solve(JTJ, J.T @ res)
    return c


@dataclass
class Track:
    pos: np.ndarray
    vel: np.ndarray
    hits: int = 1
    misses: int = 0


@dataclass
class Tracker:
    params: ObstacleParams = field(default_factory=ObstacleParams)
    tracks: list[Track] = field(default_factory=list)

    def step(self, detections: np.ndarray, dt: float) -> list[np.ndarray]:
        """Update with one step's detections; return the positions of confirmed tracks."""
        p = self.params
        for t in self.tracks:
            t.pos = t.pos + t.vel * dt
        free = list(range(len(detections)))
        # associate tracks in creation order with the nearest unused detection inside the gate
        for t in self.tracks:
            if free:
                d = [np.linalg.norm(detections[k] - t.pos) for k in free]
                j = int(np.argmin(d))
                if d[j] <= p.gate:
                    r = detections[free.pop(j)] - t.pos
                    t.pos = t.pos + p.alpha * r
                    t.vel = t.vel + (p.beta / dt) * r
                    t.hits += 1
                    t.misses = 0
                    continue
            t.misses += 1
        self.tracks = [t for t in self.tracks if t.misses <= p.max_misses]
        for k in free:
            self.tracks.append(Track(detections[k].copy(), np.zeros(2)))
        return [t.pos.copy() for t in self.tracks if t.hits >= p.confirm and t.misses == 0]
