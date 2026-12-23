"""Raw-or-summary study, the sensors-per-device axis at 8 x 8 zones and 15 Hz, for (a), (b) and (b') (issue #85).

Written by an AI assistant (Claude Code). Design record: docs/design/2026-12-19-raw-or-summary-crossover.md.

Points: 1 sensor per device (each device keeps its first sensor, at yaw 0 in the tutorial's scene) and 6 (the tutorial,
as on the zones axis); 12 per device is counted only (108 sensors exceed Dyne's limit of 64; deviation of 2026-12-22).
For each simulated point Dyne's shape solver runs as on the zones axis, on scenes holding only the kept sensors; then
phot's estimator in the discs scenario (seeds 0-9, paths P1-P3) as in crossover_tracks.py. Bytes, computation, map
accuracy and obstacle tracks.
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from crossover_tracks import merge, rng, score, verdict  # noqa: E402
from run_crossover import (assemble, device_scenes, dyne_run, region_masks, shape_p95,  # noqa: E402
                           summary_per_device, voronoi_masks)

from phot.crossover import DEVICES, TRACK_B, SweepPoint, raw_bytes_per_device, simulated  # noqa: E402
from phot.dynemap import DyneMap  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles  # noqa: E402
from phot.scene import parse_scene  # noqa: E402
from phot.sensors import SensorModel, read_many  # noqa: E402

ZONES = (8, 8)
SENSOR_POINTS = (1, 6, 12)


def mean(v):
    v = list(v)
    return math.fsum(float(x) for x in v) / len(v)


def keep_sensors(room_text, per_device):
    """The room's scene text with only the first `per_device` sensors of each device (grouped by position)."""
    out, seen = [], {}
    for ln in room_text.rstrip("\n").split("\n"):
        if ln.lstrip().startswith("sensor "):
            f = ln.split()
            pos = (float(f[2]), float(f[3]))
            seen[pos] = seen.get(pos, 0) + 1
            if seen[pos] > per_device:
                continue
        out.append(ln)
    return "\n".join(out) + "\n"


def run(per_device, cfgp, cfgo, like, truth, grid_xy, paths, nsteps, seeds, params):
    zr, zc = ZONES
    text = keep_sensors((ROOT / cfgp["room"]).read_text(encoding="utf-8"), per_device)
    sc = parse_scene(text)
    tag = f"s{per_device}-z{zc}"
    ma, fa, _, _ = dyne_run(f"sens-central-{tag}", zc, 1, 1, 1, like, nsteps, scene_text=text)
    mb, fb, fbb, txb = dyne_run(f"sens-split-{tag}", zc, 3, 3, 11, like, nsteps, scene_text=text)
    scenes = device_scenes(text)
    own = voronoi_masks(like, [pos for pos, _ in scenes])
    per_dev, fdev = [], []
    for i, (_, t) in enumerate(scenes):
        m, f, _, _ = dyne_run(f"sens-own-{tag}-d{i}", zc, 1, 1, 1, like, nsteps, scene_text=t)
        per_dev.append(m)
        fdev.append(mean(f))
    sb = [sum(s) for s in summary_per_device(mb, region_masks(like, 3, 3))]
    sp = [sum(summary_per_device(per_dev[i], [own[i]])[k][0] for i in range(len(own))) for k in range(nsteps)]
    rec = {"a_fuel": mean(fa), "b_fuel_big": mean(fbb), "bp_fuel_big": max(fdev),
           "b_bytes": mean(sb[k] + txb[k] for k in range(1, nsteps)), "bp_bytes": mean(sp[1:]),
           "a_shape": shape_p95(ma, truth, grid_xy, paths), "b_shape": shape_p95(mb, truth, grid_xy, paths),
           "bp_shape": shape_p95(assemble(per_dev, own, like), truth, grid_xy, paths)}

    # obstacle tracks, discs scenario
    model = SensorModel(zones=zc)
    sens = [(s.x, s.y, s.yaw) for s in sc.sensors]
    groups = [[i for i, s in enumerate(sc.sensors) if (s.x, s.y) == pos] for pos, _ in scenes]
    out = {"a": [], "b": [], "bp": []}
    tb = []
    for name, poly in cfgp["paths"].items():
        rpos = positions(poly, cfgp["speed_m_per_s"], cfgp["step_s"])
        n = len(rpos)
        for seed in seeds:
            discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed)
            discs = [np.vstack([t, np.repeat(t[-1:], max(0, n - len(t)), axis=0)]) for t in discs]
            rg = np.random.default_rng(10_000 + seed)
            tr_a, tr_b, tr_p = Tracker(params), [Tracker(params) for _ in groups], [Tracker(params) for _ in groups]
            hist = {"a": [], "b": [], "bp": []}
            for k, r in enumerate(rpos):
                circles = [(t[k][0], t[k][1], 0.2) for t in discs] + [(r[0], r[1], cfgp["robot_radius_m"])]
                frames = read_many(sc.with_circles(circles), model, sens, rg)
                pts, src = readings_to_points(frames, sens, model)
                pts, src = drop_near(pts, src, r, cfgp["robot_radius_m"] + 0.05)
                hist["a"].append(tr_a.step(detect(pts, src, ma[k].free_distance, params), STEP_S))
                lb, lp = [], []
                for d, g in enumerate(groups):
                    p, s = readings_to_points([frames[i] for i in g], [sens[i] for i in g], model)
                    p, s = drop_near(p, s, r, cfgp["robot_radius_m"] + 0.05)
                    lb.append(tr_b[d].step(detect(p, s, mb[k].free_distance, params), STEP_S))
                    lp.append(tr_p[d].step(detect(p, s, per_dev[d][k].free_distance, params), STEP_S))
                tb.append(TRACK_B * sum(len(t) for t in lp))
                hist["b"].append(merge(lb))
                hist["bp"].append(merge(lp))
            for key in out:
                out[key].append({"path": name, "seed": seed, **score(hist[key], discs, rpos, params)})
    rec["tracks"] = out
    rec["track_bytes"] = mean(tb)
    return rec


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    sc_full = parse_scene((ROOT / cfgp["room"]).read_text(encoding="utf-8"))
    grid = like.grid_points()
    grid_xy = (grid[:, 0].reshape(like.ny, like.nx), grid[:, 1].reshape(like.ny, like.nx))
    truth = sc_full.static_signed_distance(grid).reshape(like.ny, like.nx)
    paths = [positions(p, cfgp["speed_m_per_s"], cfgp["step_s"]) for p in cfgp["paths"].values()]
    nsteps = max(len(p) for p in paths)
    params = ObstacleParams()
    seeds = list(range(10))
    rows = []
    for k in SENSOR_POINTS:
        p = SweepPoint(*ZONES, sensors=k, rate_hz=15.0)
        rec = {"k": k, "raw": DEVICES * raw_bytes_per_device(p, "dyne-wire"),
               "raw_c": DEVICES * raw_bytes_per_device(p, "compact"), "sim": simulated(p)}
        if rec["sim"]:
            rec.update(run(k, cfgp, cfgo, like, truth, grid_xy, paths, nsteps, seeds, params))
        rows.append(rec)
        print(f"{k} sensors per device: done", flush=True)

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    ns = "not simulated (Dyne's limits)"
    L = ["# Raw data to a central machine or summaries from the devices: sensors per device\n",
         f"Generated by `scripts/crossover_sensors.py` with dyne `{dyne}`; CI regenerates it and fails if it differs. "
         "Written by an AI assistant (Claude Code). Design record: `docs/design/2026-12-19-raw-or-summary-crossover.md` "
         "(issue #85). 8 × 8 zones per sensor (simulated as 8 zones in the plane), 15 Hz; 1 sensor per device keeps "
         "each device's first sensor (yaw 0). Bytes per step for all nine devices, mean; (b) as simulated (Dyne's "
         "exchange not multiplied by rows); map from the static room; tracks from the discs scenario, seeds 0–9.\n",
         "| Sensors per device | (a) raw, wire / compact | (b) summaries + exchange | (b′) map summaries + tracks | "
         "Instructions per step: (a) centre / (b) largest device / (b′) largest device | Shape error P95 within 1 m "
         "(m): (a) / (b) / (b′) |",
         "|---|---|---|---|---|---|"]
    for r in rows:
        if r["sim"]:
            L.append(f"| {r['k']} | {r['raw']:,} / {r['raw_c']:,} | {r['b_bytes']:,.0f} | "
                     f"{r['bp_bytes'] + r['track_bytes']:,.0f} | {r['a_fuel']:,.0f} / {r['b_fuel_big']:,.0f} / "
                     f"{r['bp_fuel_big']:,.0f} | {r['a_shape']:.4f} / {r['b_shape']:.4f} / {r['bp_shape']:.4f} |")
        else:
            L.append(f"| {r['k']} | {r['raw']:,} / {r['raw_c']:,} | {ns} | {ns} | {ns} | {ns} |")
    L.append("")
    L.append("Obstacle tracks (discs scenario), per path: 95th-percentile error and missed share, per-seed ranges and "
             "gal's verdict against (a):\n")
    L.append("| Sensors per device | Path | P95 (m): (a) | (b) | (b′) | (b′) vs (a) | Missed: (a) | (b) | (b′) | "
             "(b′) vs (a) |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        if not r["sim"]:
            continue
        for name in sorted({x["path"] for x in r["tracks"]["a"]}):
            v = {k: [x for x in rows_ if x["path"] == name] for k, rows_ in r["tracks"].items()}
            P = {k: [x["p95"] for x in v[k]] for k in v}
            M = {k: [x["missed"] for x in v[k]] for k in v}
            L.append(f"| {r['k']} | {name} | {rng(P['a'])} | {rng(P['b'])} | {rng(P['bp'])} | "
                     f"{verdict(P['bp'], P['a'])} | {rng(M['a'])} | {rng(M['b'])} | {rng(M['bp'])} | "
                     f"{verdict(M['bp'], M['a'])} |")
    out = ROOT / "docs" / "results" / "crossover-sensors.md"
    out.write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
