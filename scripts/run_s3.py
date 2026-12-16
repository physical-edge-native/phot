"""Set-up S3 (robot and devices together), S3-i and S3-ii, on the same paths, scenarios and seeds as S1 and S2.

Written by an AI assistant (Claude Code). Choices fixed before measuring: design record, section "S3 details"
(issue #69). Usage: python scripts/run_s3.py [--out docs/results/s3-first-table.md] [--seeds 0-9] [--paths ...]
Needs scripts/dyne_room.sh to have run.

- The devices' frames use the generator of S2 (seed 10_000 + seed) and the robot's frames the generator of S1 (a
  second generator with the same seed), so each sensor sees exactly what it saw in S2 or S1: the comparison is
  paired.
- Room shape and field are the devices', exactly as in S2, so their errors are those of `s2-first-table.md` and are
  not repeated here.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from run_s2 import (BOUND_OBST_M, HEADER_BYTES, NEAR_M, TRACK_BYTES, moved_box_maps, pct,  # noqa: E402
                    seen_cells)

from phot.dynemap import DyneMap  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.opcount import Ops, formula  # noqa: E402
from phot.paths import headings, load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles, scene_with_box  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many, robot_sensor_poses  # noqa: E402

SHORT_RANGE_M = 0.5  # S3-ii: the robot's check uses its readings within this distance of its centre
KEEP_FROM_ROBOT_M = 0.3  # S3-ii: a device track is kept when farther than this from every robot track


def counted(ops):
    if formula(ops) != ops.count:
        raise SystemExit(f"operation counters and formulas disagree: {ops.count} vs {formula(ops)}")
    return ops.total()


def run_one(sc, model, dmap, maps, sens_poses, rpos, rhd, discs, robot_r, seed, params):
    dev_rng = np.random.default_rng(10_000 + seed)  # as S2
    rob_rng = np.random.default_rng(10_000 + seed)  # as S1
    tr_i, tr_dev, tr_ii = Tracker(params), Tracker(params), Tracker(params)
    ny, nx = dmap.ny, dmap.nx
    grid = dmap.grid_points()
    gx, gy = grid[:, 0].reshape(ny, nx), grid[:, 1].reshape(ny, nx)
    static_truth = sc.static_signed_distance(grid).reshape(ny, nx) if not sc.movers else None
    recs = {v: {"obst_err": [], "missed": 0, "near_disc_steps": 0, "delays": [], "never": 0, "bytes": [],
                "false_track_steps": 0, "max_tracks": 0, "robot_ops": []} for v in ("S3-i", "S3-ii")}
    blind = []
    entered = {v: {} for v in recs}
    for k, r in enumerate(rpos):
        sck = sc.at_step(k) if sc.movers else sc
        m = maps[k] if maps is not None else dmap
        disc_circles = [(t[k][0], t[k][1], 0.2) for t in discs]
        # devices: as S2 (they see the robot too)
        dev_frames = read_many(sck.with_circles(disc_circles + [(r[0], r[1], robot_r)]), model, sens_poses, dev_rng)
        # robot: as S1 (not its own disc)
        rposes = robot_sensor_poses(r[0], r[1], rhd[k])
        rob_frames = read_many(sck.with_circles(disc_circles), model, rposes, rob_rng)

        # S3-i: the robot's estimator on its own readings, against the devices' map
        ops_i = Ops()
        pts, src = readings_to_points(rob_frames, rposes, model, ops_i)
        tracks_i = tr_i.step(detect(pts, src, m.free_distance, params, ops_i), STEP_S, ops_i)
        recs["S3-i"]["robot_ops"].append(counted(ops_i))
        recs["S3-i"]["bytes"].append(0)  # no tracks are sent; the map as in S2 (map-traffic.md)

        # S3-ii: devices' tracks (as S2) and the robot's short-range check
        dpts, dsrc = readings_to_points(dev_frames, sens_poses, model)
        dpts, dsrc = drop_near(dpts, dsrc, r, robot_r + 0.05)
        dev_tracks = tr_dev.step(detect(dpts, dsrc, m.free_distance, params), STEP_S)
        ops = Ops()  # the same points as S3-i (stage 1), then the range test and the estimator on the near ones
        ops.zones, ops.valid = ops_i.zones, ops_i.valid
        ops.add("points", ops_i.count["points"])
        near = np.linalg.norm(pts - r, axis=1) <= SHORT_RANGE_M
        ops.add("free", 7 * len(pts))  # the range test: subtract 2, square 2, add, sqrt, compare per point
        ops.near_robot_checked += len(pts)
        own = tr_ii.step(detect(pts[near], src[near], m.free_distance, params, ops), STEP_S, ops)
        kept = [t for t in dev_tracks if all(np.linalg.norm(t - o) > KEEP_FROM_ROBOT_M for o in own)]
        fusion = 7 * len(dev_tracks) * len(own)  # norm (6) and comparison per pair of tracks
        recs["S3-ii"]["robot_ops"].append(counted(ops) + fusion)
        tracks_ii = own + kept
        recs["S3-ii"]["bytes"].append(HEADER_BYTES + TRACK_BYTES * len(dev_tracks))

        for v, tracks in (("S3-i", tracks_i), ("S3-ii", tracks_ii)):
            rec = recs[v]
            rec["max_tracks"] = max(rec["max_tracks"], len(tracks))
            if not discs and tracks:
                rec["false_track_steps"] += 1
            for i, t in enumerate(discs):
                c = t[k]
                if np.linalg.norm(c - r) > NEAR_M:
                    entered[v].pop(i, None)
                    continue
                rec["near_disc_steps"] += 1
                e = min((np.linalg.norm(tp - c) for tp in tracks), default=np.inf)
                if e <= params.gate:
                    rec["obst_err"].append(e)
                else:
                    rec["missed"] += 1
                st = entered[v].setdefault(i, {"start": k, "done": False})
                if not st["done"] and e <= BOUND_OBST_M:
                    rec["delays"].append(k - st["start"])
                    st["done"] = True

        truth_sd = static_truth if static_truth is not None else sck.static_signed_distance(grid).reshape(ny, nx)
        area = (np.hypot(gx - r[0], gy - r[1]) <= NEAR_M) & (truth_sd > 0) & ~(np.hypot(gx - r[0], gy - r[1]) <= robot_r)
        seen = (seen_cells(dev_frames, sens_poses, model, m.step, nx, ny, m.x0, m.y0)
                | seen_cells(rob_frames, rposes, model, m.step, nx, ny, m.x0, m.y0))
        blind.append(float(np.mean(~seen[area])) if area.any() else 0.0)
    for v in recs:
        recs[v]["never"] = sum(1 for st in entered[v].values() if not st["done"])
        recs[v]["blind"] = blind
    return recs


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "s3-first-table.md"))
    ap.add_argument("--seeds", default="0-9")
    ap.add_argument("--paths", default="P1,P2,P3")
    a = ap.parse_args()
    lo, hi = (int(v) for v in a.seeds.split("-"))
    seeds = list(range(lo, hi + 1))
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    sc = load_scene(ROOT / cfgp["room"])
    model = SensorModel()
    params = ObstacleParams()
    dmap = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    sens_poses = [(s.x, s.y, s.yaw) for s in sc.sensors]

    rows = []
    for name in a.paths.split(","):
        poly = np.asarray(cfgp["paths"][name], dtype=np.float64)
        rpos = positions(cfgp["paths"][name], cfgp["speed_m_per_s"], cfgp["step_s"])
        rhd = headings(poly, rpos)
        for scen in ("static", "discs", "moved_box"):
            scs, maps = sc, None
            if scen == "moved_box":
                scs = scene_with_box(sc, cfgo)
                maps = moved_box_maps((ROOT / cfgp["room"]).read_text(encoding="utf-8"), cfgo, dmap, len(rpos))
            agg = {"S3-i": {}, "S3-ii": {}}
            for seed in seeds:
                discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed) if scen == "discs" else []
                discs = [np.vstack([t, np.repeat(t[-1:], max(0, len(rpos) - len(t)), axis=0)]) for t in discs]
                recs = run_one(scs, model, dmap, maps, sens_poses, rpos, rhd, discs, cfgp["robot_radius_m"], seed,
                               params)
                for v, rec in recs.items():
                    g = agg[v]
                    for key, val in rec.items():
                        if isinstance(val, list):
                            g.setdefault(key, []).extend(val)
                        elif key == "max_tracks":
                            g[key] = max(g.get(key, 0), val)
                        else:
                            g[key] = g.get(key, 0) + val
            for v in agg:
                rows.append((name, v, scen, len(rpos), agg[v]))
            print(f"{name} {scen}: done")

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Set-up S3 (robot and devices together): first table (static, discs and moved box)\n",
         f"Generated by `scripts/run_s3.py` with dyne `{dyne}`, seeds {seeds[0]}–{seeds[-1]}; CI regenerates it and "
         "fails if it differs. Written by an AI assistant (Claude Code). Choices fixed before measuring: design "
         "record, section \"S3 details\" (issue #69). Values are measured as they are.\n",
         "**S3-i:** the devices compute the room's shape and the field (as in S2); the robot tracks obstacles from "
         "its own six sensors against the devices' map. **S3-ii:** the devices also track obstacles from their 54 "
         f"sensors and send their tracks; the robot checks its own readings within {SHORT_RANGE_M} m and keeps the "
         f"devices' tracks farther than {KEEP_FROM_ROBOT_M} m from all of its own. Each sensor sees what it saw in "
         "S1 (robot) or S2 (devices): the same noise draws, so the set-ups are paired.\n",
         "Room shape and field are the devices', so their errors are those of `s2-first-table.md` (shape, field at "
         "the robot and within 1 m). Map traffic: `map-traffic.md` (S2 rows).\n",
         "| Path | Variant | Scenario | Steps | Obstacle error median / P95 (m) | Missed (share of disc-steps within "
         "1 m) | Delay to within 10 cm, median / max (steps) | Discs never within 10 cm | Blind share within 1 m, "
         "median / max | Track bytes to the robot per step, max | Robot's estimator operations per step, mean (max) |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
    for name, v, scen, nsteps, g in rows:
        ob = f"{np.median(g['obst_err']):.3f} / {pct(g['obst_err'], 95):.3f}" if g["obst_err"] else "—"
        miss = (f"{g['missed'] / g['near_disc_steps']:.3f} ({g['missed']}/{g['near_disc_steps']})"
                if g["near_disc_steps"] else "—")
        dl = f"{np.median(g['delays']):.0f} / {max(g['delays'])}" if g["delays"] else "—"
        ro = np.array(g["robot_ops"], dtype=float)
        L.append(f"| {name} | {v} | {scen} | {nsteps} | {ob} | {miss} | {dl} | {g['never'] if scen == 'discs' else '—'} "
                 f"| {np.median(g['blind']):.3f} / {max(g['blind']):.3f} | {max(g['bytes'])} | "
                 f"{ro.mean():,.0f} ({ro.max():,.0f}) |")
    L.append("")
    L.append("Definitions as in `s2-first-table.md`. Blind share = free cells within 1.0 m (outside the robot) that no "
             "ray of the robot's six or the devices' 54 sensors crossed in that step. Robot's estimator operations: "
             "the counters of `phot/opcount.py` (checked against the formulas every step in S3-i), plus in S3-ii the "
             "range test (7 per reading) and the fusion test (7 per pair of tracks); the robot runs no shape or "
             "field solver. False tracks in the moved-box scenario count steps with any track when no disc exists.")
    false = [(name, v, g["false_track_steps"], nsteps * len(seeds)) for name, v, scen, nsteps, g in rows
             if scen == "moved_box"]
    L.append("")
    L.append("Moved box, steps with a false track (no disc exists), all seeds: "
             + "; ".join(f"{n} {v} {f} of {t}" for n, v, f, t in false) + ".")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
