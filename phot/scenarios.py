"""The moving-obstacle scenarios (scenarios/obstacles.json): seeded discs and a moved box.

Disc trajectories: for a seed, each disc gets `waypoints` points drawn (NumPy generator seeded with
1000 * seed + disc index) from a 5 cm grid of the free floor, keeping clearance from walls, furniture and devices;
a pair of consecutive waypoints is accepted only if the straight segment between them keeps the same clearance.
The disc walks the polyline at a constant speed, one step every 1/15 s, and stops at the last waypoint.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

from phot.collision import path_samples
from phot.paths import positions
from phot.scene import Scene

STEP_S = 1.0 / 15.0


def load_obstacles(path: str | Path) -> dict:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    if data.get("format") != "phot-obstacles 1":
        raise ValueError(f"{path}: unknown format {data.get('format')!r}")
    return data


def _ok(scene: Scene, devices: np.ndarray, pts: np.ndarray, wall: float, dev: float) -> bool:
    if scene.static_signed_distance(pts).min() < wall:
        return False
    return bool(np.sqrt(np.sum((pts[:, None, :] - devices[None]) ** 2, axis=2)).min() >= dev)


def disc_trajectories(scene: Scene, devices: np.ndarray, cfg: dict, seed: int) -> list[np.ndarray]:
    """One array (steps, 2) of centres per disc, for this seed."""
    d = cfg["discs"]
    x0, y0 = np.min(np.array(scene.room), axis=0)
    x1, y1 = np.max(np.array(scene.room), axis=0)
    gx, gy = np.meshgrid(np.arange(x0, x1 + 1e-9, 0.05), np.arange(y0, y1 + 1e-9, 0.05))
    grid = np.column_stack([gx.ravel(), gy.ravel()])
    ok = scene.static_signed_distance(grid) >= d["clearance_walls_m"]
    ok &= np.sqrt(np.sum((grid[:, None, :] - devices[None]) ** 2, axis=2)).min(axis=1) >= d["clearance_devices_m"]
    free = grid[ok]
    out = []
    for i in range(int(d["count_by_seed"][str(seed)])):
        rng = np.random.default_rng(1000 * seed + i)
        way = [free[rng.integers(len(free))]]
        tries = 0
        while len(way) < d["waypoints"]:
            cand = free[rng.integers(len(free))]
            tries += 1
            if tries > 10000:
                raise RuntimeError(f"seed {seed}: no valid waypoint found")
            seg = path_samples(way[-1], cand, 0.01)
            if np.linalg.norm(cand - way[-1]) > 0.3 and _ok(scene, devices, seg, d["clearance_walls_m"],
                                                             d["clearance_devices_m"]):
                way.append(cand)
        pos = positions(np.asarray(way), d["speed_m_per_s"], STEP_S)
        steps = d["steps"]
        if len(pos) < steps:
            pos = np.vstack([pos, np.repeat(pos[-1:], steps - len(pos), axis=0)])
        out.append(pos[:steps])
    return out


def scene_with_box(scene: Scene, cfg: dict) -> Scene:
    """The scene with the moved box: at `first` before `move_step`, at `second` from then on."""
    b = cfg["moved_box"]

    def rect(v):
        x0, y0, x1, y1 = v
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]

    sc = Scene(scene.room, list(scene.polys), list(scene.circles), list(scene.sensors), dict(scene.movers))
    sc.movers["moved_box"] = [(0, rect(b["first"])), (int(b["move_step"]), rect(b["second"]))]
    return sc


def moved_box_scene_text(room_text: str, cfg: dict, warmup: int) -> str:
    """Dyne scene text for the moved-box scenario: the room's own lines plus the box, moved at warmup + move_step."""
    b = cfg["moved_box"]
    x0, y0, x1, y1 = b["first"]
    u0, v0, u1, v1 = b["second"]
    return (room_text.rstrip("\n") + "\n# moved box (phot scenarios/obstacles.json, issue #48)\n"
            f"movebox moved_box {x0} {y0} {x1} {y1} 0.3\n"
            f"move moved_box {warmup + int(b['move_step'])} {u0} {v0} {u1} {v1}\n")


def robot_scene_text(room_text: str, poses_per_step, moved_box: dict | None = None, move_at: int | None = None) -> str:
    """Dyne scene text for set-up S1 (issue #62): the room's walls and furniture without its device sensors, and the
    robot's sensors as `sensor` lines at their first pose and `movesensor` lines for every later step.
    `poses_per_step[s]` is the list of (x, y, yaw) of the robot's sensors at Dyne step s. With `moved_box`
    (scenarios/obstacles.json's "moved_box"), the box starts at its first place and moves at Dyne step `move_at`."""
    lines = [ln for ln in room_text.rstrip("\n").split("\n") if not ln.lstrip().startswith("sensor ")]
    lines.append("# robot's sensors (phot set-up S1, issue #62)")
    for i, (x, y, yaw) in enumerate(poses_per_step[0]):
        lines.append(f"sensor {i} {x:.6f} {y:.6f} {np.degrees(yaw):.6f} 0.3")
    for s in range(1, len(poses_per_step)):
        for i, (x, y, yaw) in enumerate(poses_per_step[s]):
            lines.append(f"movesensor {i} {s} {x:.6f} {y:.6f} {np.degrees(yaw):.6f}")
    if moved_box is not None:
        x0, y0, x1, y1 = moved_box["first"]
        u0, v0, u1, v1 = moved_box["second"]
        lines.append("# moved box (phot scenarios/obstacles.json, issue #48)")
        lines.append(f"movebox moved_box {x0} {y0} {x1} {y1} 0.3")
        lines.append(f"move moved_box {move_at} {u0} {v0} {u1} {v1}")
    return "\n".join(lines) + "\n"
