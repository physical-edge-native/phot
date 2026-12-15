"""Rooms for the 2D simulator, read from Dyne's MJCF export and its spawn file.

Dyne's exporter writes every obstacle as a static, axis-aligned box from the floor up (dyne docs-site/connect.md).
The 2D simulator keeps each box's footprint in the plane: centre (x, y) and half sizes (hx, hy), in metres, in the
export's frame (x, y = coordinates of the shape grid, z up).
"""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class Room:
    boxes: np.ndarray  # shape (n, 4): cx, cy, hx, hy
    names: tuple[str, ...]
    grid_spacing: float  # metres, from the export's custom field dyne_grid_spacing
    height: float  # metres, box height above the floor (dyne_room_height)


def _floats(text: str) -> list[float]:
    return [float(v) for v in text.split()]


def load_mjcf(path: str | Path) -> Room:
    """Read the box geoms of the world body. Rotated boxes are refused: Dyne writes none."""
    root = ET.parse(path).getroot()
    custom = {n.get("name"): _floats(n.get("data", "")) for n in root.iter("numeric")}
    spacing = custom.get("dyne_grid_spacing")
    height = custom.get("dyne_room_height")
    if not spacing or not height:
        raise ValueError(f"{path}: no dyne_grid_spacing or dyne_room_height (not a Dyne export?)")
    if abs(spacing[0] - spacing[1]) > 1e-12:
        raise ValueError(f"{path}: unequal grid spacing {spacing}")
    worldbody = root.find("worldbody")
    if worldbody is None:
        raise ValueError(f"{path}: no worldbody")
    boxes, names = [], []
    for geom in worldbody.iter("geom"):
        if geom.get("type") != "box":
            continue
        if any(geom.get(k) for k in ("quat", "euler", "axisangle", "xyaxes", "zaxis")):
            raise ValueError(f"{path}: rotated box {geom.get('name')} is not supported")
        cx, cy, _ = _floats(geom.get("pos", "0 0 0"))
        hx, hy, _ = _floats(geom.get("size"))
        boxes.append((cx, cy, hx, hy))
        names.append(geom.get("name", ""))
    return Room(np.asarray(boxes, dtype=np.float64), tuple(names), spacing[0], height[0])


def load_spawn_points(path: str | Path) -> np.ndarray:
    """All spawn points of Dyne's spawn file, as an array (n, 2), in a fixed order (rectangles, then x, then y)."""
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != "dyne-room-spawn 1":
        raise ValueError(f"{path}: unknown format {data.get('format')!r}")
    (ox, oy), (sx, sy) = data["grid"]["origin"], data["grid"]["spacing"]
    points = []
    for x0, y0, x1, y1 in data["rectangles"]:
        i0, i1 = round((x0 - ox) / sx), round((x1 - ox) / sx)
        j0, j1 = round((y0 - oy) / sy), round((y1 - oy) / sy)
        for i in range(i0, i1 + 1):
            for j in range(j0, j1 + 1):
                points.append((ox + i * sx, oy + j * sy))
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) != data["spawn_points"]:
        raise ValueError(f"{path}: {len(pts)} spawn points read, file says {data['spawn_points']}")
    return pts
