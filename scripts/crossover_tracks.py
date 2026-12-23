"""Raw-or-summary study, obstacle tracks (discs scenario) for (a), (b) and (b'), along the zones axis (issue #85).

Written by an AI assistant (Claude Code). Design record: docs/design/2026-12-19-raw-or-summary-crossover.md. Uses the
maps that scripts/run_crossover.py made (target/crossover); run that first.

- Frames: the 54 devices' sensors with C zones each (the zones axis), drawn once per seed with S2's generator
  (10_000 + seed), the robot disc and the moving discs in the scene, as in S2.
- (a) the central machine runs phot's estimator on all readings against its own map.
- (b) each device runs the estimator on its own six sensors' readings against the split map (the devices' regions
  together); (b') against its own map of the whole room. The central machine merges the devices' tracks: a track within
  0.3 m of an already merged one is averaged into it (in device order), otherwise kept (Q1, the S3-ii rule).
- Measures as in the first comparison, within 1 m of the robot along its path: obstacle error (95th percentile per
  seed), missed share, longest delay; summary bytes of the tracks (20 B each).
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from run_crossover import device_scenes, dyne_run  # noqa: E402
from run_s2 import BOUND_OBST_M, NEAR_M  # noqa: E402

from phot.crossover import TRACK_B, ZONE_POINTS, SweepPoint, simulated  # noqa: E402
from phot.dynemap import DyneMap  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many  # noqa: E402

MERGE_M = 0.3
SENSORS_PER_DEVICE = 6


def merge(track_lists):
    """Merged tracks: each track within MERGE_M of a merged one is averaged into it, in device order."""
    merged, counts = [], []
    for tracks in track_lists:
        for t in tracks:
            for i, m in enumerate(merged):
                if np.linalg.norm(t - m) <= MERGE_M:
                    merged[i] = (m * counts[i] + t) / (counts[i] + 1)
                    counts[i] += 1
                    break
            else:
                merged.append(np.asarray(t, dtype=np.float64).copy())
                counts.append(1)
    return merged


def score(tracks_per_step, discs, rpos, params):
    """Obstacle error P95, missed share, longest delay and discs never within 10 cm, within 1 m of the robot."""
    err, missed, near, delays = [], 0, 0, []
    entered = {}
    for k, r in enumerate(rpos):
        tracks = tracks_per_step[k]
        for i, t in enumerate(discs):
            c = t[k]
            if np.linalg.norm(c - r) > NEAR_M:
                entered.pop(i, None)
                continue
            near += 1
            e = min((np.linalg.norm(tp - c) for tp in tracks), default=np.inf)
            if e <= params.gate:
                err.append(e)
            else:
                missed += 1
            st = entered.setdefault(i, {"start": k, "done": False})
            if not st["done"] and e <= BOUND_OBST_M:
                delays.append(k - st["start"])
                st["done"] = True
    never = sum(1 for st in entered.values() if not st["done"])
    return {"p95": float(np.percentile(err, 95)) if err else None, "missed": missed / near if near else None,
            "delay": max(delays) if delays else None, "never": never}


def run_point(cols, sc, cfgp, cfgo, like, seeds, params, maps):
    """Per-seed scores and mean track bytes per step for (a), (b), (b') at one zone count."""
    model = SensorModel(zones=cols)
    sens_poses = [(s.x, s.y, s.yaw) for s in sc.sensors]
    groups = [list(range(d * SENSORS_PER_DEVICE, (d + 1) * SENSORS_PER_DEVICE))
              for d in range(len(sens_poses) // SENSORS_PER_DEVICE)]
    out = {"a": [], "b": [], "bp": []}
    tbytes = {"b": [], "bp": []}
    for name, poly in cfgp["paths"].items():
        rpos = positions(poly, cfgp["speed_m_per_s"], cfgp["step_s"])
        n = len(rpos)
        for seed in seeds:
            discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed)
            discs = [np.vstack([t, np.repeat(t[-1:], max(0, n - len(t)), axis=0)]) for t in discs]
            rng = np.random.default_rng(10_000 + seed)
            tr_a = Tracker(params)
            tr_b = [Tracker(params) for _ in groups]
            tr_p = [Tracker(params) for _ in groups]
            hist = {"a": [], "b": [], "bp": []}
            for k, r in enumerate(rpos):
                circles = [(t[k][0], t[k][1], 0.2) for t in discs] + [(r[0], r[1], cfgp["robot_radius_m"])]
                frames = read_many(sc.with_circles(circles), model, sens_poses, rng)
                pts, src = readings_to_points(frames, sens_poses, model)
                pts, src = drop_near(pts, src, r, cfgp["robot_radius_m"] + 0.05)
                hist["a"].append(tr_a.step(detect(pts, src, maps["a"][k].free_distance, params), STEP_S))
                lb, lp = [], []
                for d, g in enumerate(groups):
                    f = [frames[i] for i in g]
                    po = [sens_poses[i] for i in g]
                    p, s = readings_to_points(f, po, model)
                    p, s = drop_near(p, s, r, cfgp["robot_radius_m"] + 0.05)
                    lb.append(tr_b[d].step(detect(p, s, maps["b"][k].free_distance, params), STEP_S))
                    lp.append(tr_p[d].step(detect(p, s, maps["bp"][d][k].free_distance, params), STEP_S))
                tbytes["b"].append(TRACK_B * sum(len(t) for t in lb))
                tbytes["bp"].append(TRACK_B * sum(len(t) for t in lp))
                hist["b"].append(merge(lb))
                hist["bp"].append(merge(lp))
            for key in out:
                out[key].append({"path": name, "seed": seed, **score(hist[key], discs, rpos, params)})
    return out, {k: float(np.mean(v)) for k, v in tbytes.items()}


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    sc = load_scene(ROOT / cfgp["room"])
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    params = ObstacleParams()
    seeds = list(range(10))
    nsteps = max(len(positions(p, cfgp["speed_m_per_s"], cfgp["step_s"])) for p in cfgp["paths"].values())
    scenes = device_scenes((ROOT / cfgp["room"]).read_text(encoding="utf-8"))
    result = []
    for zr, zc in ZONE_POINTS:
        if not simulated(SweepPoint(zr, zc, SENSORS_PER_DEVICE, 15.0)):
            continue
        maps = {"a": dyne_run(f"central-z{zc}", zc, 1, 1, 1, like, nsteps)[0],
                "b": dyne_run(f"split-z{zc}", zc, 3, 3, 11, like, nsteps)[0],
                "bp": [dyne_run(f"own-z{zc}-d{i}", zc, 1, 1, 1, like, nsteps, scene_text=t)[0]
                       for i, (_, t) in enumerate(scenes)]}
        per_seed, tb = run_point(zc, sc, cfgp, cfgo, like, seeds, params, maps)
        result.append(((zr, zc), per_seed, tb))
        print(f"{zr} x {zc}: done", flush=True)
    import json
    (ROOT / "target" / "crossover").mkdir(parents=True, exist_ok=True)
    (ROOT / "target" / "crossover" / "tracks.json").write_text(
        json.dumps([{"z": list(z), "per_seed": ps, "track_bytes": t} for z, ps, t in result], indent=1),
        encoding="utf-8")
    return result


def verdict(a, b):
    """gal's rule: 'lower'/'higher' (a against b) only with at least 5 seeds each and ranges that do not overlap."""
    a = [v for v in a if v is not None]
    b = [v for v in b if v is not None]
    if len(a) < 5 or len(b) < 5:
        return "too few seeds"
    if max(a) < min(b):
        return "lower"
    if min(a) > max(b):
        return "higher"
    return "no difference shown"


def rng(v):
    v = [x for x in v if x is not None]
    return f"{min(v):.3f}–{max(v):.3f} ({len(v)})" if v else "—"


def write(result, out):
    import subprocess
    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Raw data to a central machine or summaries from the devices: obstacle tracks (discs scenario)\n",
         f"Generated by `scripts/crossover_tracks.py` with dyne `{dyne}`, seeds 0–9, paths P1–P3; CI regenerates it "
         "and fails if it differs. Written by an AI assistant (Claude Code). Design record: "
         "`docs/design/2026-12-19-raw-or-summary-crossover.md` (issue #85); maps from `scripts/run_crossover.py`.\n",
         "(a) the central machine runs phot's estimator on all 54 sensors' readings; (b) and (b′) each device runs it on "
         "its own six sensors' readings (against the split map, or its own map of the whole room) and sends its "
         "tracks (20 B each), which the central machine merges (a track within 0.3 m of a merged one is averaged into "
         "it). Same frames for all three (S2's noise draws). Per seed and path, within 1 m of the robot: the 95th "
         "percentile of the obstacle error and the share of disc-steps missed. Ranges are min–max over the 10 seeds "
         "(number of seeds with a value); a verdict is gal's rule (at least 5 seeds each, ranges that do not overlap).\n",
         "| Zones | Path | P95 error (m): (a) | (b) | (b′) | (b) vs (a) | (b′) vs (a) | Missed share: (a) | (b) | (b′) "
         "| (b) vs (a) | (b′) vs (a) |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for (zr, zc), per_seed, _ in result:
        for name in sorted({r["path"] for r in per_seed["a"]}):
            v = {k: [r for r in rows if r["path"] == name] for k, rows in per_seed.items()}
            P = {k: [r["p95"] for r in rows] for k, rows in v.items()}
            M = {k: [r["missed"] for r in rows] for k, rows in v.items()}
            L.append(f"| {zr} × {zc} | {name} | {rng(P['a'])} | {rng(P['b'])} | {rng(P['bp'])} | "
                     f"{verdict(P['b'], P['a'])} | {verdict(P['bp'], P['a'])} | {rng(M['a'])} | {rng(M['b'])} | "
                     f"{rng(M['bp'])} | {verdict(M['b'], M['a'])} | {verdict(M['bp'], M['a'])} |")
    L.append("")
    L.append("Track bytes per step, all nine devices (mean; added to the map summaries of `crossover.md`): "
             + "; ".join(f"{zr} × {zc}: (b) {tb['b']:,.0f} B, (b′) {tb['bp']:,.0f} B" for (zr, zc), _, tb in result)
             + ". (a) sends no tracks (the centre computes them).")
    Path(out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))


if __name__ == "__main__":
    write(main(), ROOT / "docs" / "results" / "crossover-tracks.md")
