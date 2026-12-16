"""Set-up S3 (robot and devices together), S3-i and S3-ii, on the same paths, scenarios and seeds as S1 and S2.

Written by an AI assistant (Claude Code). Choices fixed before measuring: design record, section "S3 details"
(issue #69, with the coordinator's decision there). Usage:
python scripts/run_s3.py [--out docs/results/s3-first-table.md] [--seeds 0-9] [--paths P1,P2,P3]
Needs scripts/dyne_room.sh to have run.

- The devices' frames use the generator of S2 (seed 10_000 + seed) and the robot's frames the generator of S1 (a
  second generator with the same seed), so each sensor sees exactly what it saw in S2 or S1: the set-ups are paired.
- Delay d (d = 0 ideal; 2, 3, 9, 12 as S1b): at robot step k the robot has the devices' map, tracks and rays of step
  k - d, and its own readings of step k. Before step d it has the map the devices sent before the run.
- Room shape and field are the devices', exactly as in S2 (the field is S2's by construction).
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

from map_traffic import static_maps, traffic  # noqa: E402
from run_s1 import LAGS  # noqa: E402
from run_s2 import (BOUND_OBST_M, HEADER_BYTES, NEAR_M, TRACK_BYTES, WARMUP, moved_box_maps, pct,  # noqa: E402
                    seen_cells)

from phot.dynemap import DyneMap, read_snapshot_csv  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.opcount import Ops, formula  # noqa: E402
from phot.perseed import dump, stats  # noqa: E402
from phot.paths import headings, load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles, scene_with_box  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many, robot_sensor_poses  # noqa: E402

SHORT_RANGE_M = 0.5  # S3-ii: the robot's check uses its readings within this distance of its centre
KEEP_FROM_ROBOT_M = 0.3  # S3-ii: a device track is kept when farther than this from every robot track
DS = (0,) + LAGS


def counted(ops):
    if formula(ops) != ops.count:
        raise SystemExit(f"operation counters and formulas disagree: {ops.count} vs {formula(ops)}")
    return ops.total()


def run_one(sc, model, dmap, maps, pre_map, sens_poses, rpos, rhd, discs, robot_r, seed, params):
    dev_rng = np.random.default_rng(10_000 + seed)  # as S2
    rob_rng = np.random.default_rng(10_000 + seed)  # as S1
    ny, nx = dmap.ny, dmap.nx
    grid = dmap.grid_points()
    gx, gy = grid[:, 0].reshape(ny, nx), grid[:, 1].reshape(ny, nx)
    static_truth = sc.static_signed_distance(grid).reshape(ny, nx) if not sc.movers else None

    # the devices' side and the robot's readings do not depend on d: compute them once
    tr_dev = Tracker(params)
    dev_tracks, dev_seen, rob = [], [], []
    for k, r in enumerate(rpos):
        sck = sc.at_step(k) if sc.movers else sc
        m = maps[k] if maps is not None else dmap
        circles = [(t[k][0], t[k][1], 0.2) for t in discs]
        dev_frames = read_many(sck.with_circles(circles + [(r[0], r[1], robot_r)]), model, sens_poses, dev_rng)
        rposes = robot_sensor_poses(r[0], r[1], rhd[k])
        rob_frames = read_many(sck.with_circles(circles), model, rposes, rob_rng)
        dpts, dsrc = readings_to_points(dev_frames, sens_poses, model)
        dpts, dsrc = drop_near(dpts, dsrc, r, robot_r + 0.05)
        dev_tracks.append(tr_dev.step(detect(dpts, dsrc, m.free_distance, params), STEP_S))
        dev_seen.append(seen_cells(dev_frames, sens_poses, model, m.step, nx, ny, m.x0, m.y0))
        rob.append((rob_frames, rposes, seen_cells(rob_frames, rposes, model, m.step, nx, ny, m.x0, m.y0)))

    recs = {}
    for d in DS:
        tr_i, tr_ii = Tracker(params), Tracker(params)
        out = {v: {"obst_err": [], "missed": 0, "near_disc_steps": 0, "delays": [], "never": 0, "blind": [],
                   "false_track_steps": 0, "max_tracks": 0, "robot_ops": [], "tracks_sent": []}
               for v in ("S3-i", "S3-ii")}
        entered = {v: {} for v in out}
        for k, r in enumerate(rpos):
            j = k - d
            m = (maps[j] if j >= 0 else pre_map) if maps is not None else dmap  # the map the robot has
            frames, rposes, rseen = rob[k]
            ops_i = Ops()
            pts, src = readings_to_points(frames, rposes, model, ops_i)
            tracks_i = tr_i.step(detect(pts, src, m.free_distance, params, ops_i), STEP_S, ops_i)
            out["S3-i"]["robot_ops"].append(counted(ops_i))
            out["S3-i"]["tracks_sent"].append(0)

            ops = Ops()  # the same points as S3-i (stage 1), then the range test and the estimator on the near ones
            ops.zones, ops.valid = ops_i.zones, ops_i.valid
            ops.add("points", ops_i.count["points"])
            near = np.linalg.norm(pts - r, axis=1) <= SHORT_RANGE_M
            ops.add("free", 7 * len(pts))  # the range test: subtract 2, square 2, add, sqrt, compare per point
            ops.near_robot_checked += len(pts)
            own = tr_ii.step(detect(pts[near], src[near], m.free_distance, params, ops), STEP_S, ops)
            got = dev_tracks[j] if j >= 0 else []
            kept = [t for t in got if all(np.linalg.norm(t - o) > KEEP_FROM_ROBOT_M for o in own)]
            fusion = 7 * len(got) * len(own)  # norm (6) and comparison per pair of tracks
            out["S3-ii"]["robot_ops"].append(counted(ops) + fusion)
            out["S3-ii"]["tracks_sent"].append(TRACK_BYTES * len(dev_tracks[k]))
            tracks_ii = own + kept

            sck = sc.at_step(k) if sc.movers else sc
            truth_sd = static_truth if static_truth is not None else sck.static_signed_distance(grid).reshape(ny, nx)
            dist = np.hypot(gx - r[0], gy - r[1])
            area = (dist <= NEAR_M) & (truth_sd > 0) & ~(dist <= robot_r)
            seen = rseen | dev_seen[j] if j >= 0 else rseen
            blind = float(np.mean(~seen[area])) if area.any() else 0.0
            for v, tracks in (("S3-i", tracks_i), ("S3-ii", tracks_ii)):
                rec = out[v]
                rec["blind"].append(blind)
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
        for v in out:
            out[v]["never"] = sum(1 for st in entered[v].values() if not st["done"])
        recs[d] = out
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
    room_text = (ROOT / cfgp["room"]).read_text(encoding="utf-8")
    model = SensorModel()
    params = ObstacleParams()
    dmap = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    sens_poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
    longest = max(len(positions(p, cfgp["speed_m_per_s"], cfgp["step_s"])) for p in cfgp["paths"].values())
    upd_static = static_maps(dmap, longest)  # the devices' map as they keep updating it: for the bytes (#67)
    box_maps_all = moved_box_maps(room_text, cfgo, dmap, longest)
    box_pre = read_snapshot_csv(ROOT / "target" / "s2-moved-box" / "snap" / f"shape_step{WARMUP:05d}.csv", dmap)

    rows = []
    perseed = []
    for name in a.paths.split(","):
        poly = np.asarray(cfgp["paths"][name], dtype=np.float64)
        rpos = positions(cfgp["paths"][name], cfgp["speed_m_per_s"], cfgp["step_s"])
        rhd = headings(poly, rpos)
        n = len(rpos)
        for scen in ("static", "discs", "moved_box"):
            scs, maps, pre = sc, None, None
            if scen == "moved_box":
                scs, maps, pre = scene_with_box(sc, cfgo), box_maps_all[:n], box_pre
            map_a, map_b = traffic(maps if maps is not None else upd_static[:n])
            agg = {d: {"S3-i": {}, "S3-ii": {}} for d in DS}
            for seed in seeds:
                discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed) if scen == "discs" else []
                discs = [np.vstack([t, np.repeat(t[-1:], max(0, n - len(t)), axis=0)]) for t in discs]
                recs = run_one(scs, model, dmap, maps, pre, sens_poses, rpos, rhd, discs, cfgp["robot_radius_m"],
                               seed, params)
                for d, out in recs.items():
                    for v, rec in out.items():
                        perseed.append({"setup": v, "path": name, "scenario": scen, "seed": seed, "d": d,
                                        **stats(rec, ops_key="robot_ops")})
                        g = agg[d][v]
                        for key, val in rec.items():
                            if key == "tracks_sent":
                                g.setdefault("bytes_a", []).extend(map_a[k] + val[k] for k in range(n))
                                g.setdefault("bytes_b", []).extend(map_b[k] + val[k] for k in range(n))
                            elif isinstance(val, list):
                                g.setdefault(key, []).extend(val)
                            elif key == "max_tracks":
                                g[key] = max(g.get(key, 0), val)
                            else:
                                g[key] = g.get(key, 0) + val
            for v in ("S3-i", "S3-ii"):
                rows.append((name, v, scen, n, {d: agg[d][v] for d in DS}))
            print(f"{name} {scen}: done")

    dump(ROOT / "target" / "perseed" / "s3.json", perseed)
    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Set-up S3 (robot and devices together): first table (static, discs and moved box)\n",
         f"Generated by `scripts/run_s3.py` with dyne `{dyne}`, seeds {seeds[0]}–{seeds[-1]}; CI regenerates it and "
         "fails if it differs. Written by an AI assistant (Claude Code). Choices fixed before measuring: design "
         "record, section \"S3 details\" (issue #69, with the coordinator's decision there). Values are measured as "
         "they are.\n",
         "**S3-i:** the devices compute the room's shape and the field (as in S2); the robot tracks obstacles from "
         "its own six sensors against the devices' map. **S3-ii:** the devices also track obstacles from their 54 "
         f"sensors and send their tracks; the robot checks its own readings within {SHORT_RANGE_M} m and keeps the "
         f"devices' tracks farther than {KEEP_FROM_ROBOT_M} m from all of its own. Each sensor sees what it saw in "
         "S1 (robot) or S2 (devices): the same noise draws, so the set-ups are paired. **The robot sends nothing** "
         "(a design choice of this first S3, and a limit: its readings do not improve the devices' map).\n",
         "Room shape and field are the devices'; the field is S2's by construction and the shape map is S2's, so "
         "their errors are those of `s2-first-table.md` at d = 0 (with a delay d, the robot has the map of step "
         "k − d, which differs only in the moved-box scenario).\n",
         "**d = 0 (ideal):** the devices' estimate reaches the robot in the same step, the most favourable case for "
         "S3. Bytes from the devices to the robot per step: the map by rule (a) every change or (b) changes above "
         "5 mm (`map-traffic.md`, S2's rows: the devices keep updating their map), plus 20 bytes per device track "
         "in S3-ii; an 8-byte header is in the map's count. The robot's estimator operations: counters of "
         "`phot/opcount.py` checked against the formulas every step, plus in S3-ii the range test (7 per reading) "
         "and the fusion test (7 per pair of tracks); the robot runs no shape or field solver.\n",
         "| Path | Variant | Scenario | Steps | Obstacle error median / P95 (m) | Missed (share of disc-steps within "
         "1 m) | Delay to within 10 cm, median / max (steps) | Discs never within 10 cm | Blind share within 1 m, "
         "median / max | Bytes to the robot per step, (a) median / max | (b) median / max | Robot's estimator "
         "operations per step, mean (max) |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for name, v, scen, nsteps, gd in rows:
        g = gd[0]
        ob = f"{np.median(g['obst_err']):.3f} / {pct(g['obst_err'], 95):.3f}" if g["obst_err"] else "—"
        miss = (f"{g['missed'] / g['near_disc_steps']:.3f} ({g['missed']}/{g['near_disc_steps']})"
                if g["near_disc_steps"] else "—")
        dl = f"{np.median(g['delays']):.0f} / {max(g['delays'])}" if g["delays"] else "—"
        ro = np.array(g["robot_ops"], dtype=float)
        L.append(f"| {name} | {v} | {scen} | {nsteps} | {ob} | {miss} | {dl} | {g['never'] if scen == 'discs' else '—'} "
                 f"| {np.median(g['blind']):.3f} / {max(g['blind']):.3f} | {np.median(g['bytes_a']):,.0f} / "
                 f"{max(g['bytes_a']):,} | {np.median(g['bytes_b']):,.0f} / {max(g['bytes_b']):,} | "
                 f"{ro.mean():,.0f} ({ro.max():,.0f}) |")
    L.append("")
    L.append("**With S1b's link delays (d = 2, 3, 9, 12 steps, M4):** compare with S1b in `s1-first-table.md` only at "
             "equal d. The bytes per step are those of d = 0, sent d steps later.\n")
    L.append("| Path | Variant | Scenario | Obstacle error P95 (m), d = 2 / 3 / 9 / 12 | Missed share, d = 2 / 3 / 9 / 12 "
             "| Delay max (steps; never = —), d = 2 / 3 / 9 / 12 | Discs never within 10 cm, d = 2 / 3 / 9 / 12 "
             "| Blind share within 1 m, median / max, d = 2 / 3 / 9 / 12 |")
    L.append("|---|---|---|---|---|---|---|---|")
    for name, v, scen, nsteps, gd in rows:
        def per(f):
            return " / ".join(f(gd[d]) for d in LAGS)
        ob = per(lambda g: f"{pct(g['obst_err'], 95):.3f}" if g["obst_err"] else "—")
        miss = per(lambda g: f"{g['missed'] / g['near_disc_steps']:.3f}" if g["near_disc_steps"] else "—")
        dl = per(lambda g: str(max(g["delays"])) if g["delays"] else "—")
        nv = per(lambda g: str(g["never"])) if scen == "discs" else "—"
        bl = per(lambda g: f"{np.median(g['blind']):.3f}–{max(g['blind']):.3f}")
        L.append(f"| {name} | {v} | {scen} | {ob} | {miss} | {dl} | {nv} | {bl} |")
    L.append("")
    L.append("Definitions as in `s2-first-table.md`. Blind share = free cells within 1.0 m (outside the robot) that no "
             "ray of the robot's six sensors (step k) or the devices' 54 sensors (step k − d) crossed. With d > 0, a "
             "cell the devices saw d steps earlier counts as seen although it may have changed since; the shadow of "
             "the robot's own body in the devices' view is then also d steps old, which lowers the blind share "
             "slightly. This is how the measure was fixed, and it is stated here rather than changed.")
    false = [(name, v, gd[0]["false_track_steps"], nsteps * len(seeds)) for name, v, scen, nsteps, gd in rows
             if scen == "moved_box"]
    L.append("")
    L.append("Moved box, d = 0, steps with a false track (no disc exists), all seeds: "
             + "; ".join(f"{n} {v} {f} of {t}" for n, v, f, t in false) + ".")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
