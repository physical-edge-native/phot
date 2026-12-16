"""Set-up S2: behaviour when a device fails (a region with its sensors) or the link to the robot is lost.

Written by an AI assistant (Claude Code). Definition fixed before running: design record, section "Devices failing in
S2" (issue #74, with the coordinator's decision there). Usage: python scripts/run_s2_failure.py
[--out docs/results/s2-failure.md] [--seeds 0-9] [--paths P1,P2,P3]. Needs scripts/dyne_room.sh to have run.

- Dyne's shape solver on the 3 x 3 split (L = 11, the field of S2's table), run once without a failure and once with
  each region failing (`--fail r@step`) at robot step 60, with Dyne's default detection; snapshots every step.
- Dyne assigns each sensor to the region that contains it (read from its log), so a failing region takes the sensors
  inside it: from robot step 60 those sensors give nothing to phot's obstacle estimator and see nothing.
- A region that is away is left empty by Dyne (dyne#426): phi is NaN and w = 0 there. phot reads w = 0 as not
  observed, so by Dyne's export rule those cells count as solid: no shape error is scored there, readings landing
  there are not obstacle candidates, and the share of the free area within 1 m that lies in an empty region is
  reported in its own column.
- The devices' frames are drawn once per seed for all 54 sensors, exactly as in S2 (seed 10_000 + seed), and the
  failed sensors are masked, so every case sees the same noise.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from map_traffic import traffic  # noqa: E402
from run_s2 import BOUND_OBST_M, NEAR_M, WARMUP, pct, seen_cells  # noqa: E402

from phot.dynemap import UNSET, DyneMap, read_snapshot_csv  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many  # noqa: E402

FAIL_STEP = 60  # robot step at which the region fails (design record)
REGIONS = list(range(9))
SENSORS_PER_DEVICE = 6


def dyne_run(tag, extra, like, nsteps):
    """Dyne's shape solver, 3 x 3, L = 11, the tutorial's room; one map per robot step and the run's log."""
    out = ROOT / "target" / "s2-failure" / tag
    snap = out / "snap"
    total = WARMUP + nsteps
    log_path = out / "log.txt"
    if not ((snap / f"shape_step{total:05d}.csv").exists() and log_path.exists()):
        snap.mkdir(parents=True, exist_ok=True)
        exe = ".exe" if os.name == "nt" else ""
        dyne = ROOT / "third_party" / "dyne"
        cmd = [str(dyne / "target" / "release" / f"dyne-sim2d{exe}"),
               "--wasm", str(dyne / "crates/sdf2d-grid-actor/target/wasm32-unknown-unknown/release/sdf2d_grid_actor.wasm"),
               "--scene", "crates/dyne-sim2d/scenes/room6.txt", "--steps", str(total), "--px", "3", "--py", "3",
               "--delay", "11", "--h", "0.025", "--zones", "64", "--fov-deg", "60", "--noise-m", "0.002",
               "--snapshot-every", "1", "--snapshot-dir", str(snap)] + extra
        log = subprocess.run(cmd, cwd=dyne, capture_output=True, text=True)
        log_path.write_text(log.stdout + log.stderr, encoding="utf-8")
        if log.returncode != 0 or "PASS (bit-exact)" not in log.stdout:
            raise SystemExit(f"dyne-sim2d failed ({tag}), see {log_path}")
    maps = [read_snapshot_csv(snap / f"shape_step{WARMUP + k + 1:05d}.csv", like) for k in range(nsteps)]
    return maps, log_path.read_text(encoding="utf-8")


def sensor_regions(log):
    return {int(m.group(1)): int(m.group(2)) for m in re.finditer(r"^sensor (\d+): .* -> node (\d+)$", log, re.M)}


def run_case(sc, model, maps, lost, frames_all, sens_poses, rpos, discs, robot_r, params, truth, gx, gy):
    """Measures from the failure step on (robot steps >= FAIL_STEP); `lost` = indices of the failed sensors."""
    keep_after = [i for i in range(len(sens_poses)) if i not in lost]
    tracker = Tracker(params)
    rec = {"shape_err": [], "unobserved": [], "empty": [], "blind": [], "missed": 0, "near": 0, "delays": [], "never": 0}
    entered = {}
    for k, r in enumerate(rpos):
        idx = keep_after if k >= FAIL_STEP else list(range(len(sens_poses)))
        frames = [frames_all[k][i] for i in idx]
        poses = [sens_poses[i] for i in idx]
        m = maps[k]
        tracks = []
        if discs:
            pts, src = readings_to_points(frames, poses, model)
            pts, src = drop_near(pts, src, r, robot_r + 0.05)
            tracks = tracker.step(detect(pts, src, m.free_distance, params), STEP_S)
        if k < FAIL_STEP:
            continue
        dist = np.hypot(gx - r[0], gy - r[1])
        area = (dist <= NEAR_M) & (truth > 0) & ~(dist <= robot_r)
        sel = (dist <= NEAR_M) & (truth > 0) & m.observed & (m.phi < UNSET)
        rec["shape_err"].append(np.abs(m.phi[sel] - truth[sel]))
        rec["unobserved"].append(float(np.mean(~m.observed[area])) if area.any() else 0.0)
        rec["empty"].append(float(np.mean(np.isnan(m.phi[area]))) if area.any() else 0.0)  # an away region
        seen = seen_cells(frames, poses, model, m.step, m.nx, m.ny, m.x0, m.y0)
        rec["blind"].append(float(np.mean(~seen[area])) if area.any() else 0.0)
        for i, t in enumerate(discs):
            c = t[k]
            if np.linalg.norm(c - r) > NEAR_M:
                entered.pop(i, None)
                continue
            rec["near"] += 1
            e = min((np.linalg.norm(tp - c) for tp in tracks), default=np.inf)
            if e > params.gate:
                rec["missed"] += 1
            st = entered.setdefault(i, {"start": k, "done": False})
            if not st["done"] and e <= BOUND_OBST_M:
                rec["delays"].append(k - st["start"])
                st["done"] = True
    rec["never"] = sum(1 for st in entered.values() if not st["done"])
    return rec


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "s2-failure.md"))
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
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    sens_poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
    grid = like.grid_points()
    gx, gy = grid[:, 0].reshape(like.ny, like.nx), grid[:, 1].reshape(like.ny, like.nx)
    truth = sc.static_signed_distance(grid).reshape(like.ny, like.nx)
    names = a.paths.split(",")
    longest = max(len(positions(cfgp["paths"][n], cfgp["speed_m_per_s"], cfgp["step_s"])) for n in names)

    base_maps, base_log = dyne_run("none", [], like, longest)
    region_of = sensor_regions(base_log)
    cases = {"none": (base_maps, set())}
    for reg in REGIONS:
        maps, _ = dyne_run(f"region{reg}", ["--fail", f"{reg}@{WARMUP + FAIL_STEP}"], like, longest)
        cases[reg] = (maps, {s for s, n in region_of.items() if n == reg})

    agg = {c: {"shape_err": [], "unobserved": [], "empty": [], "blind": [], "missed": 0, "near": 0, "delays": [], "never": 0,
               "bytes_b": []} for c in cases}
    for name in names:
        rpos = positions(cfgp["paths"][name], cfgp["speed_m_per_s"], cfgp["step_s"])
        n = len(rpos)
        for c, (maps, _) in cases.items():
            agg[c]["bytes_b"].extend(traffic(maps[:n])[1][FAIL_STEP:])
        for scen in ("static", "discs"):
            for seed in seeds:
                discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed) if scen == "discs" else []
                discs = [np.vstack([t, np.repeat(t[-1:], max(0, n - len(t)), axis=0)]) for t in discs]
                rng = np.random.default_rng(10_000 + seed)  # as S2
                frames_all = []
                for k, r in enumerate(rpos):
                    circles = [(t[k][0], t[k][1], 0.2) for t in discs] + [(r[0], r[1], cfgp["robot_radius_m"])]
                    frames_all.append(read_many(sc.with_circles(circles), model, sens_poses, rng))
                for c, (maps, lost) in cases.items():
                    rec = run_case(sc, model, maps[:n], lost, frames_all, sens_poses, rpos, discs,
                                   cfgp["robot_radius_m"], params, truth, gx, gy)
                    g = agg[c]
                    for key, v in rec.items():
                        if isinstance(v, list):
                            g[key].extend(v)
                        else:
                            g[key] += v
            print(f"{name} {scen}: done")

    def row(c):
        g = agg[c]
        se = np.concatenate(g["shape_err"])
        return {"shape_p95": pct(se, 95), "unobs": float(np.mean(g["unobserved"])), "empty": float(np.mean(g["empty"])), "blind": float(np.mean(g["blind"])),
                "missed": g["missed"] / g["near"] if g["near"] else float("nan"),
                "delay": max(g["delays"]) if g["delays"] else None, "never": g["never"],
                "bytes": float(np.median(g["bytes_b"]))}

    rows = {c: row(c) for c in cases}
    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Set-up S2: behaviour when a device fails or the link to the robot is lost\n",
         f"Generated by `scripts/run_s2_failure.py` with dyne `{dyne}`, seeds {seeds[0]}–{seeds[-1]}, paths "
         f"{', '.join(names)}; CI regenerates it and fails if it differs. Written by an AI assistant (Claude Code). "
         "Definition fixed before running: design record, section \"Devices failing in S2\" (issue #74).\n",
         "**What a \"device failure\" is here.** Dyne's simulator assigns each sensor to the region of the split that "
         "contains it, and the nine devices do not fall one per region of the 3 × 3 split. So a failure is a **region "
         "failing together with the sensors inside it**, not one device: some regions hold no sensors (only "
         "computation is lost) and one holds three devices' sensors. Each region fails in turn at robot step "
         f"{FAIL_STEP} (Dyne's step {WARMUP + FAIL_STEP} after {WARMUP} warm-up steps), with Dyne's default failure "
         "detection; its neighbours then close the shared faces and the region is left out of the map: Dyne leaves it "
         "empty (phi NaN, w = 0), which phot reads as not observed, so solid by Dyne's export rule; the empty share "
         "is a column of its own. Shape error is scored only at observed points, so it excludes the empty region. "
         "All values are "
         f"from robot step {FAIL_STEP} to the end of each path, over the static and discs scenarios.\n",
         "Device k is the device of sensors 6k to 6k + 5 in the tutorial's scene (`room6.txt`).\n",
         "| Failed region | Devices whose sensors it took (sensors) | Shape error P95 within 1 m (m) | Unobserved share "
         "within 1 m, mean | Of which in the empty failed region, mean | Blind share within 1 m, mean | Missed share of disc-steps within 1 m | Delay to "
         "within 10 cm, max (steps) | Discs never within 10 cm | Map bytes per step, rule (b), median |",
         "|---|---|---|---|---|---|---|---|---|---|"]

    def fmt(c, label, devs):
        v = rows[c]
        dl = "—" if v["delay"] is None else str(v["delay"])
        return (f"| {label} | {devs} | {v['shape_p95']:.4f} | {v['unobs']:.3f} | {v['empty']:.3f} | {v['blind']:.3f} | "
                f"{v['missed']:.3f} | {dl} | {v['never']} | {v['bytes']:,.0f} |")

    L.append(fmt("none", "none (no failure)", "—"))
    for reg in REGIONS:
        lost = sorted(cases[reg][1])
        devs = sorted({s // SENSORS_PER_DEVICE for s in lost})
        desc = (", ".join(f"device {d}" for d in devs) + f" ({len(lost)})") if lost else "none: computation only"
        L.append(fmt(reg, str(reg), desc))
    L.append("")
    with_s = [r for r in REGIONS if cases[r][1]]
    without = [r for r in REGIONS if not cases[r][1]]
    L.append("Over the regions (worst = the largest value of each column, over the regions; median over the "
             "regions), separately for regions with sensors and regions with none:\n")
    L.append("| Regions | Count | Shape error P95: median / worst (m) | Unobserved share: median / worst | Blind share: "
             "median / worst | Missed share: median / worst |")
    L.append("|---|---|---|---|---|---|")
    for label, group in (("with sensors", with_s), ("with no sensors (computation only)", without)):
        if not group:
            continue

        def mw(key):
            v = [rows[r][key] for r in group]
            return f"{np.median(v):.4f} / {max(v):.4f}" if key == "shape_p95" else f"{np.median(v):.3f} / {max(v):.3f}"
        L.append(f"| {label} | {len(group)} | {mw('shape_p95')} | {mw('unobs')} | {mw('blind')} | {mw('missed')} |")
    L.append("")
    L.append("**Link to the robot lost (derived by construction, not simulated):** from the step the link is lost, "
             "the robot in S2 receives nothing new. It keeps its last map, so its shape error stays that of the map "
             "at the loss (the moved box is not seen); it has no tracks, so every disc-step within 1 m counts as "
             "missed (missed share 1.0) and no disc is ever within 10 cm. Its blind share is not defined, as it has "
             "no sensors of its own in S2.\n")
    L.append("Limits: devices coming back (rejoin) are not in this measure; the failure is a region of Dyne's "
             "split, not a named device (assigning regions to named devices is a later dyne feature); one failure "
             "step; Dyne's default detection only.")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
