"""Check phot's 2D simulator against MuJoCo on the same room (design record, simulator check).

1. Rays: draws poses from the room's spawn points with a fixed seed, casts planar rays with phot's simulator and
   with MuJoCo's mj_ray on the MJCF (at a height inside every box); every ray must agree within one grid spacing.
2. Path collisions: draws straight paths between spawn points with a fixed seed and samples them densely. At each
   sample, phot's disc-box overlap is compared with MuJoCo's contacts for a cylinder of the same radius on a free
   body placed there (contact computation only, no time step). Every path's outcome must agree, and every sample
   must agree except those whose clearance is within a stated numerical margin of the radius (counted, reported).

Written by an AI assistant (Claude Code).

Usage: python scripts/check_sim_vs_mujoco.py ROOM_MJCF SPAWN_JSON [--poses 100] [--rays 64] [--paths 100] [--seed 0]
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from phot.collision import clearance, path_samples  # noqa: E402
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
    ap.add_argument("--paths", type=int, default=100)
    ap.add_argument("--radius", type=float, default=0.15, help="robot radius in metres")
    ap.add_argument("--margin", type=float, default=1e-4, help="numerical margin around the radius, metres")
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
    rays_ok = misses == 0
    paths_ok = check_paths(a, room, spawn)
    ok = rays_ok and paths_ok
    print("sim-vs-mujoco PASS" if ok else "sim-vs-mujoco FAIL")
    return 0 if ok else 1


def check_paths(a, room, spawn) -> bool:
    """Path collisions: phot's disc against MuJoCo's cylinder, on the same room."""
    import xml.etree.ElementTree as ET

    tree = ET.parse(a.mjcf)
    world = tree.getroot().find("worldbody")
    body = ET.SubElement(world, "body", name="phot_robot", pos=f"0 0 {a.height}")
    ET.SubElement(body, "freejoint")
    ET.SubElement(body, "geom", name="phot_robot", type="cylinder", size=f"{a.radius} 0.05", contype="1",
                  conaffinity="1", margin="0", gap="0")
    model = mujoco.MjModel.from_xml_string(ET.tostring(tree.getroot(), encoding="unicode"))
    data = mujoco.MjData(model)
    robot = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "phot_robot")
    box_ids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n) for n in room.names}

    rng = np.random.default_rng(a.seed + 1)
    step = room.grid_spacing / 5.0
    samples = sample_disagree = ambiguous = 0
    path_disagree = collide_ours = collide_theirs = 0
    for _ in range(a.paths):
        i, j = rng.choice(len(spawn), size=2, replace=False)
        pts = path_samples(spawn[i], spawn[j], step)
        clear = clearance(room.boxes, pts)
        ours = clear < a.radius
        theirs = np.zeros(len(pts), dtype=bool)
        for k, (x, y) in enumerate(pts):
            data.qpos[0:3] = (x, y, a.height)
            data.qpos[3:7] = (1.0, 0.0, 0.0, 0.0)
            mujoco.mj_forward(model, data)
            for c in data.contact[: data.ncon]:
                pair = {int(c.geom1), int(c.geom2)}
                if robot in pair and (pair - {robot}) <= box_ids and c.dist < 0.0:
                    theirs[k] = True
                    break
        near = np.abs(clear - a.radius) <= a.margin
        samples += len(pts)
        ambiguous += int(near.sum())
        sample_disagree += int(((ours != theirs) & ~near).sum())
        path_disagree += int(ours.any() != theirs.any())
        collide_ours += int(ours.any())
        collide_theirs += int(theirs.any())
    print(f"paths: {a.paths} (seed {a.seed + 1}), robot radius {a.radius} m, {samples} samples {step} m apart; "
          f"colliding paths phot {collide_ours}, MuJoCo {collide_theirs}; paths disagreeing {path_disagree}; "
          f"samples disagreeing {sample_disagree} (excluding {ambiguous} within {a.margin} m of the radius)")
    return path_disagree == 0 and sample_disagree == 0


if __name__ == "__main__":
    sys.exit(main())
