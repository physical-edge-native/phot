"""The robot's fixed paths (scenarios/paths.json): polylines followed at a constant speed.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def load_paths(path: str | Path) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != "phot-paths 1":
        raise ValueError(f"{path}: unknown format {data.get('format')!r}")
    data["paths"] = {k: np.asarray(v, dtype=np.float64) for k, v in data["paths"].items()}
    data["devices"] = np.asarray(data["devices"], dtype=np.float64)
    return data


def positions(polyline: np.ndarray, speed: float, step: float) -> np.ndarray:
    """Robot centre at each step (s, 2), from the first vertex to the last, at `speed`; the last step ends on the
    final vertex. Heading changes at vertices are instantaneous (the robot's control is not compared)."""
    seg = np.diff(polyline, axis=0)
    seg_len = np.sqrt(np.sum(seg * seg, axis=1))
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    total = cum[-1]
    n = int(np.ceil(total / (speed * step)))
    s = np.minimum(np.arange(n + 1) * speed * step, total)
    out = np.empty((len(s), 2))
    for k, d in enumerate(s):
        i = min(int(np.searchsorted(cum, d, side="right")) - 1, len(seg) - 1)
        t = (d - cum[i]) / seg_len[i]
        out[k] = polyline[i] + t * seg[i]
    return out


def headings(polyline: np.ndarray, pos: np.ndarray) -> np.ndarray:
    """Heading (radians) of the segment each position lies on."""
    seg = np.diff(polyline, axis=0)
    ang = np.arctan2(seg[:, 1], seg[:, 0])
    out = np.empty(len(pos))
    for k, p in enumerate(pos):
        d = [np.linalg.norm(np.cross(np.append(seg[i], 0), np.append(p - polyline[i], 0)))
             / max(np.linalg.norm(seg[i]), 1e-12) for i in range(len(seg))]
        out[k] = ang[int(np.argmin(d))]
    return out
