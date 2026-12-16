"""Set-up S1 (robot alone) along the robot's fixed paths: the same scenarios, seeds and measures as S2.

Written by an AI assistant (Claude Code). Choices fixed before measuring: design record, section "S1 details"
(issue #62). Usage: python scripts/run_s1.py [--out docs/results/s1-first-table.md] [--seeds 0-9] [--paths P1,P2,P3]
Needs scripts/dyne_room.sh to have run (dyne-sim2d and the shape solver built, target/dyne-room).

- The robot's six sensors are at its centre (phot.sensors.robot_sensor_poses); its own disc is not in its rays.
- Dyne's shape solver runs on one region with the six sensors as `movesensor` lines. (A) cold start: Dyne step k is
  robot step k. (B) second pass: Dyne runs the path twice; robot step k of the scored pass is Dyne step N + k.
  The map at robot step k is Dyne's shape after that Dyne step (as in S2).
- S1a uses the estimate of the same step; S1b the estimate of step k - d (M4: d = 2, 3, 9, 12), the frames having
  gone up and the estimate down.
- Field: the robot's own thermometer (normal, sigma 0.1 C, rounded to 0.01 C).
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from run_s2 import BOUND_OBST_M, NEAR_M, TRACK_BYTES, HEADER_BYTES, box_delay, pct, seen_cells  # noqa: E402

from phot.dynemap import UNSET, DyneMap, read_snapshot_csv  # noqa: E402
from phot.field import sample, truth_field  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, readings_to_points  # noqa: E402
from phot.paths import headings, load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles, robot_scene_text, scene_with_box  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many, robot_sensor_poses  # noqa: E402

LAGS = (2, 3, 9, 12)  # M4: S1b cloud link, main cases 2 / 3 steps, stress 9 / 12
FRAME_BYTES = 24 + 8 + 16 * 64  # Dyne's wire format: header, count and columns, 16 bytes per zone
CHANGED_POINT_BYTES = 8  # float32 phi + 4-byte index
THERMO_SIGMA_C = 0.1


def robot_maps(room_text, poses, like, passes, box_cfg=None, key="static"):
    """Dyne's shape solver on the robot's sensors; one map per robot step of the scored (last) pass."""
    n = len(poses)
    per_step = poses * passes
    move_at = (passes - 1) * n + int(box_cfg["move_step"]) if box_cfg else None
    text = robot_scene_text(room_text, per_step, box_cfg, move_at)
    out = ROOT / "target" / "s1" / f"{key}-pass{passes}"
    snap = out / "snap"
    scene = out / "scene.txt"
    total = len(per_step)
    if not (scene.exists() and scene.read_text(encoding="utf-8") == text
            and (snap / f"shape_step{total:05d}.csv").exists()):
        snap.mkdir(parents=True, exist_ok=True)
        scene.write_text(text, encoding="utf-8")
        exe = ".exe" if os.name == "nt" else ""
        dyne = ROOT / "third_party" / "dyne"
        cmd = [str(dyne / "target" / "release" / f"dyne-sim2d{exe}"),
               "--wasm", str(dyne / "crates/sdf2d-grid-actor/target/wasm32-unknown-unknown/release/sdf2d_grid_actor.wasm"),
               "--scene", str(scene), "--steps", str(total), "--px", "1", "--py", "1", "--h", "0.025", "--zones", "64",
               "--fov-deg", "60", "--noise-m", "0.002", "--snapshot-every", "1", "--snapshot-dir", str(snap)]
        log = subprocess.run(cmd, cwd=dyne, capture_output=True, text=True)
        (out / "log.txt").write_text(log.stdout + log.stderr, encoding="utf-8")
        if log.returncode != 0 or "PASS (bit-exact)" not in log.stdout:
            raise SystemExit(f"dyne-sim2d failed on {scene}, see {out / 'log.txt'}")
    first = (passes - 1) * n
    return [read_snapshot_csv(snap / f"shape_step{first + k + 1:05d}.csv", like) for k in range(n)]


def changed_points(prev, cur):
    """Map points that differ from the previous step's map (observed flag or phi); all observed points at first."""
    if prev is None:
        return int(cur.observed.sum())
    return int(np.count_nonzero((prev.observed != cur.observed) | (cur.observed & (prev.phi != cur.phi))))


def run_one(sc, model, maps, truths, ftru, robot_pos, robot_hd, discs, robot_r, seed, params):
    """Estimates at every step (S1a), then the measures with lag 0 (S1a) and each lag of S1b."""
    rng = np.random.default_rng(10_000 + seed)
    trng = np.random.default_rng(20_000 + seed)
    tracker = Tracker(params)
    ny, nx = maps[0].ny, maps[0].nx
    grid = maps[0].grid_points()
    gx, gy = grid[:, 0].reshape(ny, nx), grid[:, 1].reshape(ny, nx)
    hist = []  # per step: tracks, frames, sensor poses
    for k, r in enumerate(robot_pos):
        sck = sc.at_step(k) if sc.movers else sc
        now = sck.with_circles([(t[k][0], t[k][1], 0.2) for t in discs])  # its own disc is not in its rays
        poses = robot_sensor_poses(r[0], r[1], robot_hd[k])
        frames = read_many(now, model, poses, rng)
        pts, src = readings_to_points(frames, poses, model)
        det = detect(pts, src, maps[k].free_distance, params)
        hist.append((tracker.step(det, STEP_S), frames, poses))
    field_err, reading = [], []
    for r in robot_pos:
        t = float(sample(ftru, r[None])[0])
        reading.append(round(t + float(trng.normal(0.0, THERMO_SIGMA_C)), 2))
        field_err.append(abs(reading[-1] - t))
    f_tru = sample(ftru, grid).reshape(ny, nx)

    recs = {}
    for lag in (0,) + LAGS:
        rec = {"obst_err": [], "missed": 0, "near_disc_steps": 0, "delays": [], "never": 0, "shape_err": [],
               "unobserved": [], "blind": [], "field_near": [], "bytes_down": [], "false_track_steps": 0, "max_tracks": 0,
               "field_err": field_err}
        entered = {}
        for k, r in enumerate(robot_pos):
            j = k - lag  # the estimate the robot has at step k
            tracks = hist[j][0] if j >= 0 else []
            if not discs and tracks:
                rec["false_track_steps"] += 1
            rec["max_tracks"] = max(rec["max_tracks"], len(tracks))
            if lag:
                rec["bytes_down"].append(HEADER_BYTES + TRACK_BYTES * len(tracks)
                                         + CHANGED_POINT_BYTES * changed_points(maps[k - 1] if k else None, maps[k]))
            for i, t in enumerate(discs):
                c = t[k]
                if np.linalg.norm(c - r) > NEAR_M:
                    entered.pop(i, None)
                    continue
                rec["near_disc_steps"] += 1
                e = min((np.linalg.norm(tp - c) for tp in tracks), default=np.inf)
                if e <= params.gate:
                    rec["obst_err"].append(e)
                else:
                    rec["missed"] += 1
                if i not in entered:
                    entered[i] = {"start": k, "done": False}
                st = entered[i]
                if not st["done"] and e <= BOUND_OBST_M:
                    rec["delays"].append(k - st["start"])
                    st["done"] = True
            truth_sd = truths[k]
            near = (np.hypot(gx - r[0], gy - r[1]) <= NEAR_M) & (truth_sd > 0)
            robot_cells = np.hypot(gx - r[0], gy - r[1]) <= robot_r
            if lag == 0:  # its own reading of this step held constant over the free points within 1 m (#62)
                rec["field_near"].append(np.abs(reading[k] - f_tru[near & ~robot_cells]))
            if j >= 0:
                m = maps[j]
                sel = near & m.observed & (m.phi < UNSET)
                rec["shape_err"].append(np.abs(m.phi[sel] - truth_sd[sel]))
                area = near & ~robot_cells
                rec["unobserved"].append(float(np.mean(~m.observed[area])) if area.any() else 0.0)
                frames, poses = hist[j][1], hist[j][2]
                seen = seen_cells(frames, poses, model, m.step, nx, ny, m.x0, m.y0)
                rec["blind"].append(float(np.mean(~seen[area])) if area.any() else 0.0)
            else:
                rec["unobserved"].append(1.0)
                rec["blind"].append(1.0)
        rec["never"] = sum(1 for st in entered.values() if not st["done"])
        recs[lag] = rec
    return recs


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "s1-first-table.md"))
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
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    ftru = truth_field(ROOT / cfgp["room"])

    rows = []
    for name in a.paths.split(","):
        poly = np.asarray(cfgp["paths"][name], dtype=np.float64)
        rpos = positions(poly, cfgp["speed_m_per_s"], cfgp["step_s"])
        rhd = headings(poly, rpos)
        poses = [robot_sensor_poses(p[0], p[1], h) for p, h in zip(rpos, rhd)]
        for start, passes in (("A cold start", 1), ("B second pass", 2)):
            for scen in ("static", "discs", "moved_box"):
                scs, box = sc, None
                if scen == "moved_box":
                    scs, box = scene_with_box(sc, cfgo), cfgo["moved_box"]
                maps = robot_maps(room_text, poses, like, passes, box, f"{name}-{'box' if box else 'static'}")
                grid = maps[0].grid_points()
                if scs.movers:
                    truths = [scs.at_step(k).static_signed_distance(grid).reshape(like.ny, like.nx)
                              for k in range(len(rpos))]
                else:
                    truths = [scs.static_signed_distance(grid).reshape(like.ny, like.nx)] * len(rpos)
                agg = {lag: {} for lag in (0,) + LAGS}
                if box:
                    agg[0]["box_delay"] = box_delay(maps, scs, cfgo)
                for seed in seeds:
                    discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed) if scen == "discs" else []
                    discs = [np.vstack([t, np.repeat(t[-1:], max(0, len(rpos) - len(t)), axis=0)]) for t in discs]
                    recs = run_one(scs, model, maps, truths, ftru, rpos, rhd, discs, cfgp["robot_radius_m"], seed, params)
                    for lag, rec in recs.items():
                        g = agg[lag]
                        for key, v in rec.items():
                            if isinstance(v, list):
                                g.setdefault(key, []).extend(v)
                            elif key == "max_tracks":
                                g[key] = max(g.get(key, 0), v)
                            else:
                                g[key] = g.get(key, 0) + v
                for g in agg.values():
                    g["shape_err"] = np.concatenate(g["shape_err"])
                    g["field_near"] = np.concatenate(g["field_near"]) if g["field_near"] else np.zeros(0)
                rows.append((name, start, scen, len(rpos), agg))
                print(f"{name} {start} {scen}: done")

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Set-up S1 (robot alone): first table (static, discs and moved box)\n",
         f"Generated by `scripts/run_s1.py` with dyne `{dyne}`, seeds {seeds[0]}–{seeds[-1]}; CI regenerates it and "
         "fails if it differs. Written by an AI assistant (Claude Code). S1: only the robot's six sensors sense "
         "(at its centre, every 60° from its heading; its own disc is not in its rays); Dyne's shape solver runs on "
         "one region from them; phot's obstacle estimator runs on the robot's map. Choices fixed before measuring: "
         "design record, section \"S1 details\" (issue #62). Measures and definitions as in `s2-first-table.md`; "
         "values are measured as they are. Computation per step is its own issue.\n",
         "S1a (computed on the robot, no delay):\n",
         "| Path | Start | Scenario | Steps | Obstacle error median / P95 (m) | Missed (share of disc-steps within 1 m) "
         "| Delay to within 10 cm, median / max (steps) | Discs never within 10 cm | Shape error median / P95 (m) "
         "| Unobserved share within 1 m, median / max | Field error median / max (°C) ² | Field error within 1 m, "
         "median / P95 (°C) ³ | Blind share within 1 m, median / max |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for name, start, scen, nsteps, agg in rows:
        g = agg[0]
        ob = f"{np.median(g['obst_err']):.3f} / {pct(g['obst_err'], 95):.3f}" if g["obst_err"] else "—"
        miss = (f"{g['missed'] / g['near_disc_steps']:.3f} ({g['missed']}/{g['near_disc_steps']})"
                if g["near_disc_steps"] else "—")
        dl = f"{np.median(g['delays']):.0f} / {max(g['delays'])}" if g["delays"] else "—"
        L.append(f"| {name} | {start} | {scen} | {nsteps} | {ob} | {miss} | {dl} | "
                 f"{g['never'] if scen == 'discs' else '—'} | "
                 f"{np.median(g['shape_err']):.4f} / {pct(g['shape_err'], 95):.4f} | "
                 f"{np.median(g['unobserved']):.3f} / {max(g['unobserved']):.3f} | "
                 f"{np.median(g['field_err']):.3f} / {max(g['field_err']):.3f} | "
                 f"{np.median(g['field_near']):.3f} / {pct(g['field_near'], 95):.3f} | "
                 f"{np.median(g['blind']):.3f} / {max(g['blind']):.3f} |")
    L.append("")
    L.append("² The robot's own thermometer at its own position: this measure favours S1 by construction (design "
             "record, S1 details); its error is the thermometer's own (σ 0.1 °C, rounded to 0.01 °C). ³ The same measure "
             "as in S2 (free grid cells within 1 m, outside the robot); the robot holds its own reading of that step "
             "constant over them (coordinator's decision on issue #62, fixed before measuring). The robot's thermometer "
             "is on the robot, so S1b has the same field values.\n")
    L.append("S1b (computed in the cloud; the robot has the estimate of step k − d at step k, d from M4). Sent up: "
             f"the six frames in Dyne's wire format, {6 * FRAME_BYTES} bytes per step. Sent down: tracks (8 + 20 bytes "
             "each) and the map points changed since the last step (8 bytes each). Before step d the robot has no "
             "estimate (counted as missed, unobserved and blind).\n")
    L.append("| Path | Start | Scenario | Obstacle error P95 (m), d = 2 / 3 / 9 / 12 | Missed share, d = 2 / 3 / 9 / 12 "
             "| Delay max (steps; never = —), d = 2 / 3 / 9 / 12 | Discs never within 10 cm, d = 2 / 3 / 9 / 12 "
             "| Shape error P95 (m), d = 2 / 3 / 9 / 12 | Bytes down per step, median / max |")
    L.append("|---|---|---|---|---|---|---|---|---|")
    for name, start, scen, nsteps, agg in rows:
        def per(f):
            return " / ".join(f(agg[d]) for d in LAGS)
        ob = per(lambda g: f"{pct(g['obst_err'], 95):.3f}" if g["obst_err"] else "—")
        miss = per(lambda g: f"{g['missed'] / g['near_disc_steps']:.3f}" if g["near_disc_steps"] else "—")
        dl = per(lambda g: str(max(g["delays"])) if g["delays"] else "—")
        nv = per(lambda g: str(g["never"])) if scen == "discs" else "—"
        sh = per(lambda g: f"{pct(g['shape_err'], 95):.4f}")
        bd = agg[LAGS[0]]["bytes_down"]
        L.append(f"| {name} | {start} | {scen} | {ob} | {miss} | {dl} | {nv} | {sh} | "
                 f"{np.median(bd):.0f} / {max(bd)} |")
    L.append("")
    L.append("Moved box, S1a (the room's shape changes at robot step 60; measures fixed on issue #53 for S1 and S3):\n")
    L.append("| Path | Start | Steps after the move | 95th-pct shape error within 0.3 m of the box: before the move / "
             "at the end (m) | Steps until ≤ 2 cm (as first written) | Steps until half the new place is solid "
             "| Steps until half the old place is free | Steps until back at the pre-move error | Steps with a false "
             "track (no disc exists), all seeds | Most tracks in one step |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")

    def st(v):
        return "not within the run" if v is None else str(v)

    for name, start, scen, nsteps, agg in rows:
        if scen != "moved_box":
            continue
        g = agg[0]
        bd = g["box_delay"]
        after = nsteps - int(cfgo["moved_box"]["move_step"])
        if bd["p95_steps"] is not None:
            first = str(bd["p95_steps"])
        elif np.isfinite(bd["p95_before"]) and bd["p95_before"] > 0.02:
            first = f"fails: the error is {bd['p95_before']:.3f} m before the move"
        else:
            first = "not within the run"
        before = f"{bd['p95_before']:.3f}" if np.isfinite(bd["p95_before"]) else "no observed point"
        L.append(f"| {name} | {start} | {after} | {before} / {bd['p95_end']:.3f} | {first} | "
                 f"{st(bd['new_steps'])} | {st(bd['old_steps'])} | {st(bd['back_steps'])} | "
                 f"{g['false_track_steps']} of {nsteps * len(seeds)} | {g['max_tracks']} |")
    L.append("")
    L.append("Definitions as in `s2-first-table.md`, and: unobserved share = share of the free grid cells within "
             "1.0 m (outside the robot) that the robot's map has not observed (shape error is scored only at "
             "observed points, so this is reported beside it). Blind share = cells no ray of the robot's six "
             "sensors crossed in that step.")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
