"""Set-up S2: devices coming back after a failure (rejoin), for phot's obstacle estimator and blind share (issue #101).

Written by an AI assistant (Claude Code). Definition fixed before running: design record, section "Devices coming back
in S2". Usage: python scripts/run_s2_rejoin.py [--out docs/results/s2-rejoin.md]. Needs scripts/dyne_room.sh to have
run; reuses the Dyne runs of scripts/run_s2_failure.py (cached under target/s2-failure).

- The shape map's rejoin is not covered: at the dyne pin, dyne-sim2d refuses --rejoin/--return for the shape solver.
- A region with sensors fails at robot step 60 (Dyne's run of run_s2_failure.py); its sensors give nothing to phot's
  estimator from step 60 and give readings again from step 120. One tracker runs through the whole path.
- Case (i): the failed run's maps throughout. Case (ii), a bound: from step 120 the maps of the run with no failure.
- Discs scenario, paths P1-P3 pooled per seed, seeds 0-9, the devices' frames as in S2 (seed 10 000 + seed).
- Windows: before (robot steps 0-59), outage (60-119), after (120 to the end). Within 1 m of the robot: missed share of
  disc-steps, longest delay to within 10 cm, mean blind share. For the delay, a disc already within 1 m when a window
  starts counts as entering at that step.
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

from crossover_tracks import rng as fmt_range, verdict  # noqa: E402
from run_s2 import BOUND_OBST_M, NEAR_M, WARMUP, seen_cells  # noqa: E402
from run_s2_failure import FAIL_STEP, dyne_run, sensor_regions  # noqa: E402

from phot.dynemap import DyneMap  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many  # noqa: E402

REJOIN_STEP = 120  # robot step at which the failed region's sensors come back (design record)
WINDOWS = (("before", 0, FAIL_STEP), ("outage", FAIL_STEP, REJOIN_STEP), ("after", REJOIN_STEP, 10**9))
HYP_J2_REGIONS = (1, 4)


def window_of(k):
    return next(w for w, a, b in WINDOWS if a <= k < b)


def run_case(maps_at, lost, frames_all, sens_poses, rpos, discs, robot_r, params, model, blind=True):
    """Per window: missed, near, delays and blind shares. maps_at(k) gives the shape map the estimator uses at step k."""
    keep = [i for i in range(len(sens_poses)) if i not in lost]
    tracker = Tracker(params)
    rec = {w: {"missed": 0, "near": 0, "delays": [], "blind": []} for w, _, _ in WINDOWS}
    entered, cur = {}, None
    for k, r in enumerate(rpos):
        w = window_of(k)
        if w != cur:
            entered, cur = {}, w
        idx = keep if FAIL_STEP <= k < REJOIN_STEP else list(range(len(sens_poses)))
        frames = [frames_all[k][i] for i in idx]
        poses = [sens_poses[i] for i in idx]
        m = maps_at(k)
        pts, src = readings_to_points(frames, poses, model)
        pts, src = drop_near(pts, src, r, robot_r + 0.05)
        tracks = tracker.step(detect(pts, src, m.free_distance, params), STEP_S)
        g = rec[w]
        if blind:
            gx, gy, truth = model_grid
            dist = np.hypot(gx - r[0], gy - r[1])
            area = (dist <= NEAR_M) & (truth > 0) & ~(dist <= robot_r)
            seen = seen_cells(frames, poses, model, m.step, m.nx, m.ny, m.x0, m.y0)
            g["blind"].append(float(np.mean(~seen[area])) if area.any() else 0.0)
        for i, t in enumerate(discs):
            c = t[k]
            if np.linalg.norm(c - r) > NEAR_M:
                entered.pop(i, None)
                continue
            g["near"] += 1
            e = min((np.linalg.norm(tp - c) for tp in tracks), default=np.inf)
            if e > params.gate:
                g["missed"] += 1
            st = entered.setdefault(i, {"start": k, "done": False})
            if not st["done"] and e <= BOUND_OBST_M:
                g["delays"].append(k - st["start"])
                st["done"] = True
    return rec


model_grid = None  # (gx, gy, truth), set in main


def main() -> int:
    global model_grid
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "s2-rejoin.md"))
    a = ap.parse_args()
    seeds = list(range(10))
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    sc = load_scene(ROOT / cfgp["room"])
    model = SensorModel()
    params = ObstacleParams()
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    sens_poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
    grid = like.grid_points()
    model_grid = (grid[:, 0].reshape(like.ny, like.nx), grid[:, 1].reshape(like.ny, like.nx),
                  sc.static_signed_distance(grid).reshape(like.ny, like.nx))
    names = list(cfgp["paths"])
    longest = max(len(positions(cfgp["paths"][n], cfgp["speed_m_per_s"], cfgp["step_s"])) for n in names)
    base_maps, base_log = dyne_run("none", [], like, longest)
    region_of = sensor_regions(base_log)
    regions = sorted({n for n in region_of.values()})
    failed = {reg: (dyne_run(f"region{reg}", ["--fail", f"{reg}@{WARMUP + FAIL_STEP}"], like, longest)[0],
                    {s for s, n in region_of.items() if n == reg}) for reg in regions}

    # per (case, region) -> per seed -> window -> pooled record
    res = {}

    def add(key, seed, rec):
        slot = res.setdefault(key, {}).setdefault(seed, {w: {"missed": 0, "near": 0, "delays": [], "blind": []}
                                                         for w, _, _ in WINDOWS})
        for w in rec:
            for f in ("missed", "near"):
                slot[w][f] += rec[w][f]
            slot[w]["delays"] += rec[w]["delays"]
            slot[w]["blind"] += rec[w]["blind"]

    for name in names:
        rpos = positions(cfgp["paths"][name], cfgp["speed_m_per_s"], cfgp["step_s"])
        n = len(rpos)
        for seed in seeds:
            discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed)
            discs = [np.vstack([t, np.repeat(t[-1:], max(0, n - len(t)), axis=0)]) for t in discs]
            rng = np.random.default_rng(10_000 + seed)  # as S2
            frames_all = []
            for k, r in enumerate(rpos):
                circles = [(t[k][0], t[k][1], 0.2) for t in discs] + [(r[0], r[1], cfgp["robot_radius_m"])]
                frames_all.append(read_many(sc.with_circles(circles), model, sens_poses, rng))
            common = (frames_all, sens_poses, rpos, discs, cfgp["robot_radius_m"], params, model)
            add(("none", None), seed, run_case(lambda k: base_maps[k], set(), *common))
            for reg, (maps, lost) in failed.items():
                ri = run_case(lambda k, m=maps: m[k], lost, *common)
                add(("i", reg), seed, ri)
                rii = run_case(lambda k, m=maps: base_maps[k] if k >= REJOIN_STEP else m[k], lost, *common,
                               blind=False)
                for w in rii:
                    rii[w]["blind"] = ri[w]["blind"]  # the blind share counts rays only: the same as case (i)
                add(("ii", reg), seed, rii)
        print(f"{name}: done", flush=True)

    def vals(key, w, f):
        out = []
        for s in seeds:
            g = res[key][s][w]
            if f == "missed":
                out.append(g["missed"] / g["near"] if g["near"] else None)
            elif f == "delay":
                out.append(max(g["delays"]) if g["delays"] else None)
            else:
                out.append(float(np.mean(g["blind"])) if g["blind"] else None)
        return out

    def devices(reg):
        sens = sorted(s for s, nn in region_of.items() if nn == reg)
        return ", ".join(f"device {d}" for d in sorted({s // 6 for s in sens}))

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Set-up S2: devices coming back after a failure (rejoin)\n",
         f"Generated by `scripts/run_s2_rejoin.py` with dyne `{dyne}`, seeds 0–9, paths P1–P3 pooled per seed, discs "
         "scenario; CI regenerates it and fails if it differs. Written by an AI assistant (Claude Code). Definition and "
         "hypotheses fixed before running: design record, section \"Devices coming back in S2\" (issue #101).\n",
         "**Not covered: the shape map's rejoin.** At the dyne pin, `dyne-sim2d` refuses `--rejoin`/`--return` for the "
         "shape solver (the work is requested in biot, where the shape solver now lives, as biot#4), so only phot's own "
         "obstacle estimator and blind share are measured. A region with its sensors "
         f"fails at robot step {FAIL_STEP} (as in `s2-failure.md`) and its sensors come back at step {REJOIN_STEP}. "
         "Case (i): the estimator reads the map as Dyne leaves it (the failed region stays empty, read as solid). "
         "Case (ii), a bound: from the rejoin step the map of the run with no failure, as if the shape map came back "
         "at once. Ranges are min–max over the 10 seeds (number with a value); \"vs none\" is gal's rule against the "
         "run with no failure in the same window.\n",
         "| Failed region | Devices | Case | Window | Missed share | vs none | Longest delay (steps), max over seeds "
         "| Blind share, mean |",
         "|---|---|---|---|---|---|---|---|"]
    for w, _, _ in WINDOWS:
        dl = [x for x in vals(("none", None), w, "delay") if x is not None]
        L.append(f"| none | — | — | {w} | {fmt_range(vals(('none', None), w, 'missed'))} | — | "
                 f"{max(dl) if dl else '—'} | {fmt_range(vals(('none', None), w, 'blind'))} |")
    for reg in regions:
        for case in ("i", "ii"):
            for w, _, _ in WINDOWS:
                if case == "ii" and w != "after":
                    continue  # the same as case (i) before the rejoin step
                m = vals((case, reg), w, "missed")
                dl = [x for x in vals((case, reg), w, "delay") if x is not None]
                L.append(f"| {reg} | {devices(reg)} | ({case}) | {w} | {fmt_range(m)} | "
                         f"{verdict(m, vals(('none', None), w, 'missed'))} | {max(dl) if dl else '—'} | "
                         f"{fmt_range(vals((case, reg), w, 'blind'))} |")
    L += ["", "Case (ii) is shown only after the rejoin step; before it, it is case (i).\n",
          "## Hypotheses\n",
          "J1 (bound): in case (ii), the missed share after rejoin does not differ from the no-failure run's (holds if "
          "gal's rule shows no difference; gal's rule cannot show equality). J2 (at the pin): in case (i), for regions "
          "1 and 4, the missed share after rejoin is higher than the no-failure run's and differs. Check: the blind "
          "share after rejoin returns to the no-failure value by construction.\n",
          "| Part | Region | Rule's reading | Outcome |", "|---|---|---|---|"]
    ref = vals(("none", None), "after", "missed")
    for reg in regions:
        v = verdict(vals(("ii", reg), "after", "missed"), ref)
        L.append(f"| J1 | {reg} | {v} | {'holds' if v == 'no difference shown' else 'fails'} |")
    for reg in HYP_J2_REGIONS:
        v = verdict(vals(("i", reg), "after", "missed"), ref)
        out = "holds" if v == "higher" else ("not shown" if v == "no difference shown" else "fails")
        L.append(f"| J2 | {reg} | {v} | {out} |")
    blind_ok = all(vals(("i", reg), "after", "blind") == vals(("none", None), "after", "blind") for reg in regions)
    L.append("")
    L.append(f"Check (blind share after rejoin equal to the no-failure run's, per seed, every region): "
             f"**{'equal' if blind_ok else 'not equal'}**.")
    def pooled_share(key, w):
        m = sum(res[key][s][w]["missed"] for s in seeds)
        nn = sum(res[key][s][w]["near"] for s in seeds)
        return f"{m / nn:.3f} ({m}/{nn})" if nn else "—"

    def seeds_hit(key, w):
        return sum(1 for s in seeds if res[key][s][w]["missed"] > 0)

    L += ["", "## Reading (not a hypothesis)\n",
          "Per seed, gal's rule shows no difference anywhere: in many seeds no disc comes near the failed region in a "
          "window, so those seeds miss nothing in every case and the ranges overlap at 0. Pooled over the 10 seeds "
          "(missed disc-steps / disc-steps within 1 m), and the number of seeds with any missed disc-step, are "
          "descriptive only, not a difference under gal's rule:\n",
          "| Failed region | Outage, (i) | After rejoin, (i) map as Dyne leaves it | After rejoin, (ii) map restored "
          "(bound) | Seeds with a miss after rejoin, (i) / (ii) |",
          "|---|---|---|---|---|",
          f"| none | {pooled_share(('none', None), 'outage')} | {pooled_share(('none', None), 'after')} | — | "
          f"{seeds_hit(('none', None), 'after')} |"]
    for reg in regions:
        L.append(f"| {reg} | {pooled_share(('i', reg), 'outage')} | {pooled_share(('i', reg), 'after')} | "
                 f"{pooled_share(('ii', reg), 'after')} | {seeds_hit(('i', reg), 'after')} / "
                 f"{seeds_hit(('ii', reg), 'after')} |")
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
