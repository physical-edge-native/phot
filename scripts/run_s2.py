"""Set-up S2 (devices in the space only) along the robot's fixed paths: the first table (static and discs).

Written by an AI assistant (Claude Code). See docs/design/2026-12-12-first-comparison-perception.md and issue #50.
Usage: python scripts/run_s2.py [--out docs/results/s2-first-table.md] [--seeds 0-9] [--paths P1,P2,P3]
Needs scripts/dyne_room.sh to have run (target/dyne-room).
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
import os  # noqa: E402

from phot.dynemap import UNSET, DyneMap, read_snapshot_csv  # noqa: E402
from phot.field import read_dyne_field, sample, truth_field  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.opcount import STAGES, Ops, formula  # noqa: E402
from phot.perseed import dump, stats  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles, moved_box_scene_text, scene_with_box  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many, zone_offsets  # noqa: E402

NEAR_M = 1.0  # "within 1.0 m of the robot"
BOUND_OBST_M = 0.10  # M2
TRACK_BYTES = 4 * 5  # x, y, vx, vy, r as float32 per track
HEADER_BYTES = 8  # step number and count
WARMUP = 40  # Dyne steps with the box at its first place before the robot starts (the tutorial runs 40 steps)
BOX_NEAR_M = 0.3
BOUND_SHAPE_P95_M = 0.02  # M2
SENSORS_PER_DEVICE = 6  # sensor ids 6k .. 6k + 5 are on device k (the tutorial's scene)
POINT_BYTES = 8  # float32 x, y per valid reading sent to the gathering device
MSG_HEADER_BYTES = 8


def moved_box_maps(room_text, cfgo, like, nsteps):
    """Dyne's shape solver on the moved-box scene (8 x 4, as the tutorial), one map per robot step."""
    out = ROOT / "target" / "s2-moved-box"
    snap = out / "snap"
    scene_text = moved_box_scene_text(room_text, cfgo, WARMUP)
    key = out / "scene.txt"
    total = WARMUP + nsteps
    if not (key.exists() and key.read_text(encoding="utf-8") == scene_text
            and (snap / f"shape_step{total:05d}.csv").exists()):
        snap.mkdir(parents=True, exist_ok=True)
        key.write_text(scene_text, encoding="utf-8")
        exe = ".exe" if os.name == "nt" else ""
        dyne = ROOT / "third_party" / "dyne"
        cmd = [str(dyne / "target" / "release" / f"dyne-sim2d{exe}"),
               "--wasm", str(dyne / "crates/sdf2d-grid-actor/target/wasm32-unknown-unknown/release/sdf2d_grid_actor.wasm"),
               "--scene", str(key), "--steps", str(total), "--px", "8", "--py", "4", "--h", "0.025", "--zones", "64",
               "--fov-deg", "60", "--noise-m", "0.002", "--snapshot-every", "1", "--snapshot-dir", str(snap)]
        log = subprocess.run(cmd, cwd=dyne, capture_output=True, text=True)
        (out / "log.txt").write_text(log.stdout + log.stderr, encoding="utf-8")
        if log.returncode != 0 or "PASS (bit-exact)" not in log.stdout:
            raise SystemExit(f"dyne-sim2d failed on the moved-box scene, see {out / 'log.txt'}")
    # map at robot step k = Dyne's shape after its step WARMUP + k + 1
    return [read_snapshot_csv(snap / f"shape_step{WARMUP + k + 1:05d}.csv", like) for k in range(nsteps)]


def box_delay(maps, scene_box, cfgo):
    """Response of the map to the move. Returns a dict:
    - p95_steps: steps after the move until the 95th-percentile |phi - truth| at observed points within BOX_NEAR_M of
      either box place is at most BOUND_SHAPE_P95_M (the measure as first written; None if never);
    - p95_before / p95_end: that error just before the move and at the last step;
    - new_steps: steps until at least half of the grid points inside the box's new place are solid in the map
      (observed and phi < 0); old_steps: until at least half inside its old place are free (observed and phi > 0).
      These two were added on 2026-12-16 after a first look at the data (issue #53) and are reported as such;
    - back_steps: steps until that 95th-percentile error is back at most at its value just before the move (added on
      2026-12-16 after a first look, with the coordinator's decision on #53).
    The three later measures are fixed for S1 and S3 (coordinator, #53)."""
    b = cfgo["moved_box"]
    move = int(b["move_step"])
    grid = maps[0].grid_points()
    ny, nx = maps[0].ny, maps[0].nx

    def dist_to(r):
        x0, y0, x1, y1 = r
        dx = np.maximum(np.maximum(x0 - grid[:, 0], grid[:, 0] - x1), 0.0)
        dy = np.maximum(np.maximum(y0 - grid[:, 1], grid[:, 1] - y1), 0.0)
        return np.hypot(dx, dy).reshape(ny, nx)

    d_old, d_new = dist_to(b["first"]), dist_to(b["second"])
    near = (np.minimum(d_old, d_new) <= BOX_NEAR_M)
    inside_old, inside_new = d_old == 0.0, d_new == 0.0

    def p95(k):
        truth = scene_box.at_step(k).static_signed_distance(grid).reshape(ny, nx)
        m = maps[k]
        sel = near & m.observed & (m.phi < UNSET)
        return float(np.percentile(np.abs(m.phi[sel] - truth[sel]), 95)) if sel.any() else float("inf")

    out = {"p95_steps": None, "p95_before": p95(move - 1), "p95_end": p95(len(maps) - 1),
           "new_steps": None, "old_steps": None, "back_steps": None}
    for k in range(move, len(maps)):
        m = maps[k]
        e = p95(k)
        if out["p95_steps"] is None and e <= BOUND_SHAPE_P95_M:
            out["p95_steps"] = k - move
        if out["back_steps"] is None and e <= out["p95_before"]:
            out["back_steps"] = k - move
        if out["new_steps"] is None and np.mean(m.observed[inside_new] & (m.phi[inside_new] < 0)) >= 0.5:
            out["new_steps"] = k - move
        if out["old_steps"] is None and np.mean(m.observed[inside_old] & (m.phi[inside_old] > 0)) >= 0.5:
            out["old_steps"] = k - move
    return out

def seen_cells(frames, poses, model, step, nx, ny, x0, y0):
    """Grid cells crossed by any ray this step (rays end at the reading, or at max range when no target)."""
    offs = zone_offsets(model)
    seen = np.zeros((ny, nx), dtype=bool)
    ts = np.arange(0.0, model.max_range + 1e-9, step / 2)
    for d, (x, y, yaw) in zip(frames, poses):
        th = yaw + offs
        reach = np.where(np.isnan(d), model.max_range, d)
        tt = ts[None, :]
        px = x + tt * np.cos(th)[:, None]
        py = y + tt * np.sin(th)[:, None]
        m = tt <= reach[:, None]
        i = np.rint((px[m] - x0) / step).astype(int)
        j = np.rint((py[m] - y0) / step).astype(int)
        ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        seen[j[ok], i[ok]] = True
    return seen


def step_costs(ops, frames):
    """Placement in S2 (issue #60): stage 1 (readings to points) on each sensor's own device; stages 2-5 on one
    gathering device that keeps a copy of the whole shape map. Largest device = stages 2-5 plus the largest per-device
    stage 1, an upper bound whichever device gathers."""
    ndev = len(frames) // SENSORS_PER_DEVICE
    dev_ops = [0] * ndev
    dev_pts = [0] * ndev
    for f, n in ops.per_unit.items():
        dev_ops[f // SENSORS_PER_DEVICE] += n
    for f, d in enumerate(frames):
        dev_pts[f // SENSORS_PER_DEVICE] += int(np.count_nonzero(~np.isnan(d)))
    gather = sum(ops.count[s] for s in STAGES[1:])
    return {"total": ops.total(), "stages": dict(ops.count), "largest": gather + max(dev_ops),
            "bytes": ndev * MSG_HEADER_BYTES + POINT_BYTES * sum(dev_pts),
            "bytes_one": MSG_HEADER_BYTES + POINT_BYTES * max(dev_pts), "candidates": ops.candidates}


def run_one(sc, model, dmap, fest, ftru, sens_poses, robot_pos, discs, robot_r, seed, params, maps=None):
    rng = np.random.default_rng(10_000 + seed)
    tracker = Tracker(params)
    grid = dmap.grid_points()
    static_truth = sc.static_signed_distance(grid).reshape(dmap.ny, dmap.nx) if not sc.movers else None
    gx = grid[:, 0].reshape(dmap.ny, dmap.nx)
    gy = grid[:, 1].reshape(dmap.ny, dmap.nx)
    f_est = sample(fest, grid).reshape(dmap.ny, dmap.nx)  # the field estimate and truth on the shape grid
    f_tru = sample(ftru, grid).reshape(dmap.ny, dmap.nx)
    rec = {"obst_err": [], "missed": 0, "near_disc_steps": 0, "delays": [], "never": 0,
           "shape_err": [], "field_err": [], "field_near": [], "blind": [], "bytes": [], "false_track_steps": 0, "max_tracks": 0,
           "ops": []}
    entered = {}
    for k, r in enumerate(robot_pos):
        sck = sc.at_step(k) if sc.movers else sc
        if maps is not None:
            dmap = maps[k]
        truth_sd = static_truth if static_truth is not None else sck.static_signed_distance(grid).reshape(dmap.ny, dmap.nx)
        phi_ok = dmap.observed & (dmap.phi < UNSET)
        circles = [(t[k][0], t[k][1], 0.2) for t in discs] + [(r[0], r[1], robot_r)]
        now = sck.with_circles(circles)
        frames = read_many(now, model, sens_poses, rng)
        ops = Ops()
        pts, src = readings_to_points(frames, sens_poses, model, ops)
        pts, src = drop_near(pts, src, r, robot_r + 0.05, ops)  # the robot's own position is known
        det = detect(pts, src, dmap.free_distance, params, ops)
        tracks = tracker.step(det, STEP_S, ops)
        if formula(ops) != ops.count:
            raise SystemExit(f"operation counters and formulas disagree at step {k}: {ops.count} vs {formula(ops)}")
        rec["ops"].append(step_costs(ops, frames))
        rec["bytes"].append(HEADER_BYTES + TRACK_BYTES * len(tracks))
        rec["max_tracks"] = max(rec["max_tracks"], len(tracks))
        if not discs and tracks:
            rec["false_track_steps"] += 1
        # obstacles within 1 m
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
        # shape, field, blind spots within 1 m
        near = (np.hypot(gx - r[0], gy - r[1]) <= NEAR_M) & (truth_sd > 0)
        sel = near & phi_ok
        rec["shape_err"].extend(np.abs(dmap.phi[sel] - truth_sd[sel]).tolist())
        rec["field_err"].append(float(abs(sample(fest, r[None])[0] - sample(ftru, r[None])[0])))
        seen = seen_cells(frames, sens_poses, model, dmap.step, dmap.nx, dmap.ny, dmap.x0, dmap.y0)
        robot_cells = np.hypot(gx - r[0], gy - r[1]) <= robot_r
        area = near & ~robot_cells
        rec["blind"].append(float(np.mean(~seen[area])) if area.any() else 0.0)
        rec["field_near"].append(np.abs(f_est[area] - f_tru[area]))  # free points within 1 m (issue #62)
    rec["never"] = sum(1 for st in entered.values() if not st["done"])
    return rec


def pct(a, q):
    return float(np.percentile(a, q)) if len(a) else float("nan")


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):  # the table has non-ASCII characters; Windows consoles default to cp1252
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "s2-first-table.md"))
    ap.add_argument("--ops-out", default=str(ROOT / "docs" / "results" / "s2-estimator-costs.md"))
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
    room = ROOT / "target" / "dyne-room" / "tutorial"
    dmap = DyneMap(room / "shape.vti")
    fest, ftru = read_dyne_field(room / "temperature.vti"), truth_field(ROOT / cfgp["room"])
    sens_poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
    map_bytes = 4 * int(dmap.observed.sum()) + dmap.nx * dmap.ny // 8  # float32 per observed point + a bit mask
    field_bytes = 4 * fest["T"].size

    rows = []
    perseed = []
    for name in a.paths.split(","):
        rpos = positions(cfgp["paths"][name], cfgp["speed_m_per_s"], cfgp["step_s"])
        for scen in ("static", "discs", "moved_box"):
            agg = {}
            per_seed = []
            maps = None
            scs = sc
            if scen == "moved_box":
                scs = scene_with_box(sc, cfgo)
                maps = moved_box_maps((ROOT / cfgp["room"]).read_text(encoding="utf-8"), cfgo, dmap, len(rpos))
                agg["box_delay"] = box_delay(maps, scs, cfgo)
            for seed in seeds:
                discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed) if scen == "discs" else []
                discs = [np.vstack([t, np.repeat(t[-1:], max(0, len(rpos) - len(t)), axis=0)]) for t in discs]
                rec = run_one(scs, model, dmap, fest, ftru, sens_poses, rpos, discs, cfgp["robot_radius_m"], seed,
                              params, maps)
                per_seed.append(rec)
                perseed.append({"setup": "S2", "path": name, "scenario": scen, "seed": seed, "d": 0,
                                **stats(rec, bytes_key="bytes")})
                for key, v in rec.items():
                    if isinstance(v, list):
                        agg.setdefault(key, []).extend(v)
                    elif key == "max_tracks":
                        agg[key] = max(agg.get(key, 0), v)
                    else:
                        agg[key] = agg.get(key, 0) + v
            agg["field_near"] = np.concatenate(agg["field_near"])
            for rec in per_seed:
                rec.pop("field_near")
            rows.append((name, scen, len(rpos), agg, per_seed))
            print(f"{name} {scen}: done")

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = []
    L.append("# Set-up S2: first table (static, discs and moved box)\n")
    L.append(f"Generated by `scripts/run_s2.py` with dyne `{dyne}`, seeds {seeds[0]}–{seeds[-1]}; CI regenerates it and "
             "fails if it differs. "
             "Written by an AI assistant (Claude Code). S2: only the 54 sensors of the 9 devices in the space sense; "
             "the devices compute the room's shape (Dyne's shape solver), the field (Dyne's heat model on the 12 "
             "thermometers) and the moving obstacles (phot's estimator), and hand them to the robot. Values are "
             "measured as they are; the bounds are those of the design record (M2). Computation per device and data "
             "between devices: `s2-costs.md` (Dyne's solvers) and `s2-estimator-costs.md` (phot's obstacle "
             "estimator); the moved-box scenario is in the second table below.\n")
    L.append("| Path | Scenario | Steps | Obstacle error median / P95 (m) | Missed (share of disc-steps within 1 m) "
             "| Delay to within 10 cm, median / max (steps) | Discs never within 10 cm | Shape error median / P95 (m) "
             "| Field error median / max (°C) | Field error within 1 m, median / P95 (°C) | Blind share within 1 m, median / max | Bytes to robot per step, max |")
    L.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
    for name, scen, nsteps, g, _ in rows:
        ob = f"{np.median(g['obst_err']):.3f} / {pct(g['obst_err'], 95):.3f}" if g["obst_err"] else "—"
        miss = f"{g['missed'] / g['near_disc_steps']:.3f} ({g['missed']}/{g['near_disc_steps']})" if g["near_disc_steps"] else "—"
        dl = f"{np.median(g['delays']):.0f} / {max(g['delays'])}" if g["delays"] else "—"
        L.append(f"| {name} | {scen} | {nsteps} | {ob} | {miss} | {dl} | {g['never'] if scen == 'discs' else '—'} | "
                 f"{np.median(g['shape_err']):.4f} / {pct(g['shape_err'], 95):.4f} | "
                 f"{np.median(g['field_err']):.3f} / {max(g['field_err']):.3f} | "
                 f"{np.median(g['field_near']):.3f} / {pct(g['field_near'], 95):.3f} | "
                 f"{np.median(g['blind']):.3f} / {max(g['blind']):.3f} | {max(g['bytes'])} |")
    L.append("")
    L.append("Moved box (the room's shape changes at robot step 60; Dyne's shape solver, 8 x 4 regions as in the "
             f"tutorial, after {WARMUP} warm-up steps with the box at its first place; Dyne's default seed, so the "
             "shape part is the same for all seeds):\n")
    L.append("| Path | Steps after the move | 95th-pct shape error within 0.3 m of the box: before the move / at the end (m) "
             "| Steps until ≤ 2 cm (as first written) | Steps until half the new place is solid ¹ | Steps until half the "
             "old place is free ¹ | Steps until back at the pre-move error ¹ | Steps with a false track (no disc exists), "
             "all seeds | Most tracks in one step |")
    L.append("|---|---|---|---|---|---|---|---|---|")

    def st(v):
        return "not within the run" if v is None else str(v)

    for name, scen, nsteps, g, _ in rows:
        if scen != "moved_box":
            continue
        bd = g["box_delay"]
        after = nsteps - int(cfgo["moved_box"]["move_step"])
        first = (st(bd["p95_steps"]) if bd["p95_steps"] is not None
                 else f"fails: the error is {bd['p95_before']:.3f} m before the move")
        L.append(f"| {name} | {after} | {bd['p95_before']:.3f} / {bd['p95_end']:.3f} | {first} | "
                 f"{st(bd['new_steps'])} | {st(bd['old_steps'])} | {st(bd['back_steps'])} | "
                 f"{g['false_track_steps']} of {nsteps * len(seeds)} | {g['max_tracks']} |")
    L.append("")
    L.append("The measure as first written (95th-percentile error near the box ≤ 2 cm, M2's shape bound) fails: the "
             "error is already above 2 cm before the move, so it cannot show the response. ¹ Added on 2026-12-16 after a "
             "first look at the data; kept, with the original, by the coordinator's decision on issue #53 (option C). "
             "These measures are fixed for S1 and S3 and are not changed after seeing their results.")
    L.append("")
    L.append(f"Sent once before the run: the shape map, {map_bytes} bytes (float32 per observed grid point and a "
             f"one-bit observed mask), and the field, {field_bytes} bytes (float32 per grid point).\n")
    L.append("Definitions: obstacle error = distance from a disc's true centre to the nearest confirmed track, for "
             "discs within 1.0 m of the robot, when that track is within the 0.5 m gate; otherwise the disc counts "
             "as missed in that step. Delay = steps from a disc coming within 1.0 m of the robot until a track is "
             "within 10 cm of it. Shape error = |Dyne's phi − true signed distance| at observed free grid points "
             "within 1.0 m whose phi is set. Blind share = share of the free grid cells within 1.0 m (outside the "
             "robot) that no ray of the 54 sensors crossed in that step. Field error within 1 m = |estimate − truth| "
             "at the same free grid cells, every step (added by the coordinator's decision on issue #62, the same "
             "measure in every set-up). Bytes = 8-byte header + 20 bytes per track.")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    dump(ROOT / "target" / "perseed" / "s2.json", perseed)
    E = estimator_costs(rows, dyne, seeds, map_bytes)
    Path(a.ops_out).write_text("\n".join(E) + "\n", encoding="utf-8")
    print("\n".join(E))
    return 0


def estimator_costs(rows, dyne, seeds, map_bytes):
    E = ["# Set-up S2: operations of phot's obstacle estimator, per device\n",
         f"Generated by `scripts/run_s2.py` with dyne `{dyne}`, seeds {seeds[0]}–{seeds[-1]}, on the same runs as "
         "`s2-first-table.md`; CI regenerates it and fails if it differs. Written by an AI assistant (Claude Code). "
         "Issue #60; method as decided on #52 (counters plus formulas). Every step, the counters inside the "
         "estimator (`phot/obstacles.py`) and the closed-form formulas (`phot/opcount.py`) are checked to agree "
         "exactly; the run stops if they do not.\n",
         "One operation = one floating-point add, subtract, multiply, divide, negation, comparison, square root, "
         "sine or cosine (a stated convention, not a cycle count; integer bookkeeping and memory reads are not "
         "counted). Stages: 1 readings to points, 2 free-space check (the robot's own body, then the shape map), "
         "3 clustering, 4 circle fit, 5 tracking.\n",
         "Placement (a level-0 choice in #60): stage 1 runs on the device that owns the sensor; stages 2–5 on one "
         "gathering device that keeps a copy of the whole shape map. The robot runs none of it, so the central part "
         "is 0. Largest device = stages 2–5 plus the largest per-device stage 1, an upper bound whichever device "
         "gathers. Bytes between devices = each of the 9 devices sends an 8-byte header and 8 bytes (float32 x, y) "
         "per valid reading to the gathering device; the gathering device's own readings are counted too, so this "
         "is an upper bound.\n",
         "| Path | Scenario | Operations per step: total / central / largest device, mean (max) | Share by stage "
         "1 / 2 / 3 / 4 / 5 (of all operations) | Candidate points per step, mean / max | Bytes between devices per "
         "step: total, mean (max) / most from one device (max) |",
         "|---|---|---|---|---|---|"]
    for name, scen, _, g, _ in rows:
        o = g["ops"]
        tot = np.array([x["total"] for x in o], dtype=float)
        lg = np.array([x["largest"] for x in o], dtype=float)
        st = np.array([[x["stages"][s] for s in STAGES] for x in o], dtype=float).sum(axis=0)
        share = " / ".join(f"{v / st.sum():.2f}" for v in st)
        cand = np.array([x["candidates"] for x in o])
        by = np.array([x["bytes"] for x in o], dtype=float)
        E.append(f"| {name} | {scen} | {tot.mean():,.0f} ({tot.max():,.0f}) / 0 / {lg.mean():,.0f} ({lg.max():,.0f}) "
                 f"| {share} | {cand.mean():.1f} / {cand.max()} | {by.mean():,.0f} ({by.max():,.0f}) / "
                 f"{max(x['bytes_one'] for x in o)} |")
    mmax = max(x["candidates"] for _, _, _, g, _ in rows for x in g["ops"])
    E.append("")
    E.append(f"Memory on the gathering device: the copy of the shape map, {map_bytes} bytes (as sent to the robot), "
             "plus, in this implementation, the pairwise arrays of the clustering, 9 bytes per pair of candidate "
             f"points (float64 squared distance and a one-byte flag): at most {mmax} candidates, so "
             f"{9 * mmax * mmax:,} bytes. A device implementation need not keep the n x n arrays. The other devices "
             "hold only their own readings.")
    return E


if __name__ == "__main__":
    sys.exit(main())
