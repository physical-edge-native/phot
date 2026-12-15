"""Ground truth: Dyne's scene files (the room of the first effect study) and ray casts against them.

Follows Dyne's simulator (third_party/dyne/crates/dyne-sim2d/src/scene.rs at the pinned commit): the room's outline
and every box are closed polygons whose edges are intersected by the ray; circles are intersected analytically; the
nearest hit beyond 1e-9 m counts. Units are metres; yaw is in degrees in the file and radians here.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class SceneSensor:
    id: int
    x: float
    y: float
    yaw: float  # radians, counter-clockwise from +x


@dataclass
class Scene:
    room: list[tuple[float, float]]
    polys: list[list[tuple[float, float]]] = field(default_factory=list)
    circles: list[tuple[float, float, float]] = field(default_factory=list)
    sensors: list[SceneSensor] = field(default_factory=list)
    # moving boxes: name -> list of (step, rectangle or None), in increasing step order
    movers: dict[str, list[tuple[int, list[tuple[float, float]] | None]]] = field(default_factory=dict)

    def at_step(self, step: int) -> "Scene":
        """The scene with each moving box placed as at `step` (sensors and fixed obstacles unchanged)."""
        polys = list(self.polys)
        for poses in self.movers.values():
            cur = None
            for s, rect in poses:
                if s <= step:
                    cur = rect
            if cur is not None:
                polys.append(cur)
        return Scene(self.room, polys, list(self.circles), list(self.sensors), {})

    def with_circles(self, circles) -> "Scene":
        """The scene with extra circles (cx, cy, r), for example moving obstacles at one time."""
        return Scene(self.room, list(self.polys), list(self.circles) + [tuple(c) for c in circles],
                     list(self.sensors), dict(self.movers))

    def edges(self) -> np.ndarray:
        """All outline edges as an array (e, 4): ax, ay, bx, by."""
        out = []
        for ring in [self.room] + self.polys:
            n = len(ring)
            for i in range(n):
                (ax, ay), (bx, by) = ring[i], ring[(i + 1) % n]
                out.append((ax, ay, bx, by))
        return np.asarray(out, dtype=np.float64)

    def raycast(self, ox: float, oy: float, vx: float, vy: float) -> float | None:
        """Distance along the unit vector (vx, vy) to the first surface, or None (as Dyne's Scene::raycast)."""
        best = None
        for ax, ay, bx, by in self.edges():
            ex, ey = bx - ax, by - ay
            den = vx * ey - vy * ex
            if abs(den) < 1e-15:
                continue
            wx, wy = ax - ox, ay - oy
            t = (wx * ey - wy * ex) / den
            u = (wx * vy - wy * vx) / den
            if 0.0 <= u <= 1.0 and t > 1e-9 and (best is None or t < best):
                best = t
        for cx, cy, r in self.circles:
            px, py = ox - cx, oy - cy
            b = px * vx + py * vy
            c = px * px + py * py - r * r
            disc = b * b - c
            if disc >= 0.0:
                sq = np.sqrt(disc)
                for t in (-b - sq, -b + sq):
                    if t > 1e-9 and (best is None or t < best):
                        best = t
        return best


def _rect(v):
    x0, y0, x1, y1 = v[:4]
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def parse_scene(text: str) -> Scene:
    sc = Scene(room=[])
    for ln, raw in enumerate(text.splitlines(), start=1):
        body = raw.split("#", 1)[0].strip()
        if not body:
            continue
        tok = body.split()
        kind = tok[0]
        if kind == "movebox":
            sc.movers[tok[1]] = [(0, _rect([float(v) for v in tok[2:6]]))]
            continue
        if kind == "move":
            step = int(tok[2])
            pose = None if tok[3] == "off" else _rect([float(v) for v in tok[3:7]])
            sc.movers[tok[1]].append((step, pose))
            continue
        v = [float(x) for x in tok[1:]]
        if kind == "room":
            sc.room = _rect(v)
        elif kind == "roompoly":
            sc.room = list(zip(v[0::2], v[1::2]))
        elif kind == "box":
            sc.polys.append(_rect(v))
        elif kind == "poly":
            sc.polys.append(list(zip(v[0::2], v[1::2])))
        elif kind == "circle":
            sc.circles.append((v[0], v[1], v[2]))
        elif kind == "sensor":
            sc.sensors.append(SceneSensor(int(v[0]), v[1], v[2], np.radians(v[3])))
        elif kind == "pan":
            raise ValueError(f"line {ln}: 'pan' is not supported by phot's scene reader")
        else:
            raise ValueError(f"line {ln}: unknown element {kind!r}")
    if not sc.room:
        raise ValueError("no room or roompoly")
    return sc


def load_scene(path: str | Path) -> Scene:
    return parse_scene(Path(path).read_text(encoding="utf-8"))
