"""Physical fields near the robot: Dyne's computed field against the tutorial's ground truth.

The computed field is Dyne's heat model nudged to the thermometers, written by Dyne's simulator as a `.vti` file.
The ground truth is the made-up field of Dyne's room tutorial; it is taken from Dyne's own code at the pinned
commit (third_party/dyne/scripts/tutorial_room.py, truth_field), not copied, so that phot and Dyne use the same.

A field here is a dict with x0, y0, step (metres), nx, ny and T (array ny x nx), as Dyne's scripts use.
Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import importlib
import sys
from pathlib import Path

import numpy as np

DYNE_SCRIPTS = Path(__file__).resolve().parent.parent / "third_party" / "dyne" / "scripts"


def _dyne(module: str):
    if str(DYNE_SCRIPTS) not in sys.path:
        sys.path.insert(0, str(DYNE_SCRIPTS))
    return importlib.import_module(module)


def read_dyne_field(vti_path: str | Path) -> dict:
    """Dyne's computed 2D field (array `u` of dyne-sim2d's .vti)."""
    return _dyne("twin_demo").read_temp_vti(str(vti_path))


def truth_field(scene_path: str | Path) -> dict:
    """The tutorial's made-up field (heater, window, constants as in Dyne's tutorial)."""
    tr = _dyne("tutorial_room")
    sc = _dyne("twin_demo").parse_scene(str(scene_path))
    return tr.truth_field(sc)


def sample(field: dict, points: np.ndarray) -> np.ndarray:
    """Bilinear interpolation of the field at points (p, 2); points outside the grid are clamped to its edge."""
    T = np.asarray(field["T"], dtype=np.float64)
    ny, nx = T.shape
    fx = (np.asarray(points)[:, 0] - field["x0"]) / field["step"]
    fy = (np.asarray(points)[:, 1] - field["y0"]) / field["step"]
    fx = np.clip(fx, 0.0, nx - 1.0)
    fy = np.clip(fy, 0.0, ny - 1.0)
    i0 = np.minimum(np.floor(fx).astype(int), nx - 2)
    j0 = np.minimum(np.floor(fy).astype(int), ny - 2)
    tx, ty = fx - i0, fy - j0
    a = T[j0, i0] * (1 - tx) + T[j0, i0 + 1] * tx
    b = T[j0 + 1, i0] * (1 - tx) + T[j0 + 1, i0 + 1] * tx
    return a * (1 - ty) + b * ty


def abs_error(estimate: dict, truth: dict, points: np.ndarray) -> np.ndarray:
    return np.abs(sample(estimate, points) - sample(truth, points))
