"""Check phot's 2D ray casting against MuJoCo's on the same room (design record, simulator check).

Draws poses from the room's spawn points with a fixed seed, casts planar rays with phot's simulator and with
MuJoCo's mj_ray on the MJCF (at a height inside every box), and passes when every ray agrees within one grid spacing
of the export. Written by an AI assistant (Claude Code).

Usage: python scripts/check_sim_vs_mujoco.py ROOM_MJCF SPAWN_JSON [--poses 100] [--rays 64] [--seed 0]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from phot.raycast import cast  # noqa: E402
from phot.room import load_mjcf, load_spawn_points  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mjcf")
    ap.add_argument("spawn")
    ap.add_argument("--poses", type=int, default=100)
    ap.add_argument("--rays", type=int, default=64)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--max-range", type=float, default=10.0)
    ap.add_argument("--height", type=float, default=0.3, help="ray height in metres (inside every box)")
    a = ap.parse_args()

    room = load_mjcf(a.mjcf)
    spawn = load_spawn_points(a.spawn)
    rng = np.random.default_rng(a.seed)
    origins = spawn[rng.choice(len(spawn), size=a.poses, replace=False)]
    headings = rng.uniform(0.0, 2.0 * np.pi, size=a.poses)
    offsets = np.arange(a.rays) * (2.0 * np.pi / a.rays)

    model = mujoco.MjModel.from_xml_path(a.mjcf)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    geomid = np.zeros(1, dtype=np.int32)

    worst = 0.0
    misses = 0
    for p in range(a.poses):
        angles = headings[p] + offsets
        ours = cast(room.boxes, origins[p : p + 1], angles, a.max_range)[0]
        for r, ang in enumerate(angles):
            pnt = np.array([origins[p, 0], origins[p, 1], a.height])
            vec = np.array([np.cos(ang), np.sin(ang), 0.0])
            d = mujoco.mj_ray(model, data, pnt, vec, None, 1, -1, geomid)
            theirs = a.max_range if d < 0 else min(d, a.max_range)
            diff = abs(ours[r] - theirs)
            worst = max(worst, diff)
            if diff > room.grid_spacing:
                misses += 1
    total = a.poses * a.rays
    print(f"rays: {total} ({a.poses} poses x {a.rays}), seed {a.seed}; {len(room.boxes)} boxes; "
          f"largest difference {worst:.3e} m; tolerance {room.grid_spacing} m; outside tolerance {misses}")
    ok = misses == 0
    print("sim-vs-mujoco PASS" if ok else "sim-vs-mujoco FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
