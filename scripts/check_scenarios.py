"""Check the moving-obstacle scenarios: clearances, and the same trajectories for the same seed.

Written by an AI assistant (Claude Code). Usage: python scripts/check_scenarios.py
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from phot.collision import path_samples  # noqa: E402
from phot.paths import load_paths  # noqa: E402
from phot.scenarios import disc_trajectories, load_obstacles, scene_with_box  # noqa: E402
from phot.scene import load_scene  # noqa: E402


def main() -> int:
    paths = load_paths(ROOT / "scenarios" / "paths.json")
    cfg = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    sc = load_scene(ROOT / paths["room"])
    dev = paths["devices"]
    ok = True
    d = cfg["discs"]
    for seed in cfg["seeds"]:
        trajs = disc_trajectories(sc, dev, cfg, seed)
        again = disc_trajectories(sc, dev, cfg, seed)
        same = all(np.array_equal(a, b) for a, b in zip(trajs, again))
        allpts = np.vstack(trajs)
        wall = float(sc.static_signed_distance(allpts).min())
        dmin = float(np.sqrt(np.sum((allpts[:, None, :] - dev[None]) ** 2, axis=2)).min())
        good = same and wall >= d["clearance_walls_m"] - 1e-9 and dmin >= d["clearance_devices_m"] - 1e-9
        ok &= good
        dist = sum(float(np.sum(np.linalg.norm(np.diff(t, axis=0), axis=1))) for t in trajs)
        print(f"seed {seed}: {len(trajs)} disc(s), {dist:.2f} m walked in {d['steps']} steps; clearance to walls "
              f"{wall:.3f} m, to devices {dmin:.3f} m; repeatable {same} {'OK' if good else 'FAIL'}")
    b = cfg["moved_box"]
    robot_pts = np.vstack([np.vstack([path_samples(p[i], p[i + 1], 0.005) for i in range(len(p) - 1)])
                           for p in paths["paths"].values()])
    for key in ("first", "second"):
        x0, y0, x1, y1 = b[key]
        boxes = np.array([[(x0 + x1) / 2, (y0 + y1) / 2, (x1 - x0) / 2, (y1 - y0) / 2]])
        from phot.collision import clearance

        to_paths = float(clearance(boxes, robot_pts).min()) - paths["robot_radius_m"]
        to_dev = float(clearance(boxes, dev).min())
        inside = sc.static_signed_distance(np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])).min() > 0
        good = inside and to_paths >= b["clearance_paths_m"] - 1e-9 and to_dev >= b["clearance_devices_m"] - 1e-9
        ok &= good
        print(f"moved box at its {key} place: clearance to the robot's paths {to_paths:.3f} m, to devices "
              f"{to_dev:.3f} m, in free space {inside} {'OK' if good else 'FAIL'}")
    moved = scene_with_box(sc, cfg)
    ok &= len(moved.at_step(0).polys) == len(sc.polys) + 1
    print("scenarios PASS" if ok else "scenarios FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
