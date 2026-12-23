"""Raw data to a central machine (a) or summaries from the devices (b): bytes, computation and map accuracy along the
sweep of the design record (issue #85, docs/design/2026-12-19-raw-or-summary-crossover.md).

Written by an AI assistant (Claude Code). First slice: the zones axis at 6 sensors per device and 15 Hz, static room
(the map part). Obstacle tracks (discs scenario) and the sensors axis follow in the same script.
Usage: python scripts/run_crossover.py [--out docs/results/crossover.md] [--csv docs/results/crossover.csv]
Needs scripts/dyne_room.sh to have run.

- (a) The central machine runs Dyne's shape solver on one region from all 54 sensors' frames.
- (b) Each device runs it on its own region of the 3 x 3 split (L = 11, as S2) and sends its region's map changes
  above 5 mm (rule (b) of the first comparison, against the value last sent); the hand-over between regions is
  Dyne's own exchange, counted from its perf log.
- A sensor of R x C zones is simulated as C zones in the plane (2D); its R rows count only in raw bytes (Q2).
- Points beyond Dyne's limits (more than 64 zones per frame, more than 64 sensors) are counted only (deviation of
  2026-12-22).
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from run_s2 import NEAR_M, WARMUP, pct  # noqa: E402
from s2_costs import runs  # noqa: E402

from phot.crossover import (DEVICES, MAP_POINT_B, MSG_HEADER_B, ZONE_POINTS, SweepPoint, frame_bytes,  # noqa: E402
                            per_second, raw_bytes_per_device, simulated)
from phot.dynemap import UNSET, DyneMap, read_snapshot_csv  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scene import load_scene  # noqa: E402

TOL_M = 0.005
SENSORS = 6
RATE = 15.0
ENCODINGS = ("dyne-wire", "compact")


def dyne_run(tag, cols, px, py, delay, like, nsteps, scene_text=None):
    """Dyne's shape solver on the tutorial room with `cols` zones per sensor; maps per step, fuel and tx bytes."""
    out = ROOT / "target" / "crossover" / tag
    snap, perf, log_path = out / "snap", out / "perf.jsonl", out / "log.txt"
    total = WARMUP + nsteps
    scene = "crates/dyne-sim2d/scenes/room6.txt"
    if scene_text is not None:
        out.mkdir(parents=True, exist_ok=True)
        (out / "scene.txt").write_text(scene_text, encoding="utf-8")
        scene = str(out / "scene.txt")
    if not ((snap / f"shape_step{total:05d}.csv").exists() and perf.exists()):
        snap.mkdir(parents=True, exist_ok=True)
        exe = ".exe" if os.name == "nt" else ""
        dyne = ROOT / "third_party" / "dyne"
        cmd = [str(dyne / "target" / "release" / f"dyne-sim2d{exe}"),
               "--wasm", str(dyne / "crates/sdf2d-grid-actor/target/wasm32-unknown-unknown/release/sdf2d_grid_actor.wasm"),
               "--scene", scene, "--steps", str(total), "--px", str(px), "--py", str(py),
               "--delay", str(delay), "--h", "0.025", "--zones", str(cols), "--fov-deg", "60", "--noise-m", "0.002",
               "--snapshot-every", "1", "--snapshot-dir", str(snap), "--perf-log", str(perf)]
        log = subprocess.run(cmd, cwd=dyne, capture_output=True, text=True)
        log_path.write_text(log.stdout + log.stderr, encoding="utf-8")
        if log.returncode != 0 or "PASS (bit-exact)" not in log.stdout:
            raise SystemExit(f"dyne-sim2d failed ({tag}), see {log_path}")
    maps = [read_snapshot_csv(snap / f"shape_step{WARMUP + k + 1:05d}.csv", like) for k in range(nsteps)]
    fuel, tx = {}, {}
    for line in perf.read_text(encoding="utf-8").splitlines():
        r = json.loads(line)
        if "step" not in r or r["step"] < WARMUP:
            continue
        key = (r["step"], r["node"])
        if r["k"] == "step":
            fuel[key] = fuel.get(key, 0) + r["fuel"]
        elif r["k"] == "tx":
            tx[key] = tx.get(key, 0) + r["bytes"]
    nodes = px * py
    steps = range(WARMUP, total)
    fuel_big = [max(fuel.get((s, n), 0) for n in range(nodes)) for s in steps]
    fuel_tot = [sum(fuel.get((s, n), 0) for n in range(nodes)) for s in steps]
    tx_tot = [sum(tx.get((s, n), 0) for n in range(nodes)) for s in steps]
    return maps, fuel_tot, fuel_big, tx_tot


def region_masks(like, px, py):
    """Boolean masks of the grid points of each region of dyne-split's px x py split."""
    xs, ys = runs(like.nx, px), runs(like.ny, py)
    masks = []
    y0 = 0
    for h in ys:
        x0 = 0
        for w in xs:
            m = np.zeros((like.ny, like.nx), dtype=bool)
            m[y0:y0 + h, x0:x0 + w] = True
            masks.append(m)
            x0 += w
        y0 += h
    return masks


def summary_per_device(maps, masks):
    """Rule (b) per region: bytes per step of each device's map changes above 5 mm (first step: all observed)."""
    sent_obs = np.zeros_like(maps[0].observed)
    sent_phi = np.zeros_like(maps[0].phi)
    per_step = []
    for m in maps:
        with np.errstate(invalid="ignore"):
            send = (m.observed != sent_obs) | (m.observed & (np.abs(m.phi - sent_phi) > TOL_M))
        sent_obs = np.where(send, m.observed, sent_obs)
        sent_phi = np.where(send, m.phi, sent_phi)
        per_step.append([MSG_HEADER_B + MAP_POINT_B * int(np.count_nonzero(send & r)) for r in masks])
    return per_step


def shape_p95(maps, truth, grid_xy, paths):
    """95th percentile of |phi - truth| at observed free points within 1 m of the robot along the paths."""
    gx, gy = grid_xy
    errs = []
    for rpos in paths:
        for k, r in enumerate(rpos):
            m = maps[k]
            sel = (np.hypot(gx - r[0], gy - r[1]) <= NEAR_M) & (truth > 0) & m.observed & (m.phi < UNSET)
            errs.append(np.abs(m.phi[sel] - truth[sel]))
    e = np.concatenate(errs)
    return pct(e, 95)


def device_scenes(room_text):
    """b': one scene per device, the room with only that device's sensors (sensor lines grouped by position)."""
    lines = room_text.rstrip("\n").split("\n")
    base = [ln for ln in lines if not ln.lstrip().startswith("sensor ")]
    groups = {}
    for ln in lines:
        if ln.lstrip().startswith("sensor "):
            f = ln.split()
            groups.setdefault((float(f[2]), float(f[3])), []).append(ln)
    return [(pos, "\n".join(base + g) + "\n") for pos, g in groups.items()]


def voronoi_masks(like, positions):
    """b': each device's own area, the grid points nearer to it than to any other device (ties to the lower index)."""
    grid = like.grid_points()
    d = np.stack([np.hypot(grid[:, 0] - x, grid[:, 1] - y) for x, y in positions])
    owner = np.argmin(d, axis=0).reshape(like.ny, like.nx)
    return [owner == i for i in range(len(positions))]


def assemble(maps_per_device, masks, like):
    """b': the central map, each device's own area taken from its own map, step by step."""
    out = []
    for k in range(len(maps_per_device[0])):
        phi = np.full((like.ny, like.nx), np.nan)
        w = np.zeros((like.ny, like.nx))
        for maps, m in zip(maps_per_device, masks):
            phi[m] = maps[k].phi[m]
            w[m] = maps[k].w[m]
        out.append(DyneMap(arrays={"nx": like.nx, "ny": like.ny, "x0": like.x0, "y0": like.y0, "step": like.step,
                                   "phi": phi, "w": w}))
    return out


def mean(v):
    return math.fsum(float(x) for x in v) / len(v)


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "crossover.md"))
    ap.add_argument("--csv", default=str(ROOT / "docs" / "results" / "crossover.csv"))
    a = ap.parse_args()
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    sc = load_scene(ROOT / cfgp["room"])
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    grid = like.grid_points()
    gx, gy = grid[:, 0].reshape(like.ny, like.nx), grid[:, 1].reshape(like.ny, like.nx)
    truth = sc.static_signed_distance(grid).reshape(like.ny, like.nx)
    paths = [positions(p, cfgp["speed_m_per_s"], cfgp["step_s"]) for p in cfgp["paths"].values()]
    nsteps = max(len(p) for p in paths)
    masks = region_masks(like, 3, 3)
    scenes = device_scenes((ROOT / cfgp["room"]).read_text(encoding="utf-8"))
    own = voronoi_masks(like, [pos for pos, _ in scenes])

    rows, csv = [], []
    for zr, zc in ZONE_POINTS:
        p = SweepPoint(rows=zr, cols=zc, sensors=SENSORS, rate_hz=RATE)
        raw = {e: raw_bytes_per_device(p, e) for e in ENCODINGS}
        rec = {"point": p, "raw": raw, "sim": simulated(p)}
        if rec["sim"]:
            ma, fa_tot, _, _ = dyne_run(f"central-z{zc}", zc, 1, 1, 1, like, nsteps)
            mb, fb_tot, fb_big, txb = dyne_run(f"split-z{zc}", zc, 3, 3, 11, like, nsteps)
            summ = summary_per_device(mb, masks)
            rec.update({
                "a_fuel_central": mean(fa_tot),
                "b_fuel_total": mean(fb_tot), "b_fuel_big": mean(fb_big),
                "b_summary_total": mean([sum(s) for s in summ[1:]]),
                "b_summary_big": max(max(s) for s in summ[1:]),
                "b_summary_first": sum(summ[0]),
                "b_exchange": mean(txb),
                "a_shape_p95": shape_p95(ma, truth, (gx, gy), paths),
                "b_shape_p95": shape_p95(mb, truth, (gx, gy), paths),
            })
            rec["b_total"] = rec["b_summary_total"] + rec["b_exchange"]
            # b': each device alone on the whole room from its own sensors, its own area sent
            per_dev, fuel_dev = [], []
            for i, (_, text) in enumerate(scenes):
                mi, fi, _, _ = dyne_run(f"own-z{zc}-d{i}", zc, 1, 1, 1, like, nsteps, scene_text=text)
                per_dev.append(mi)
                fuel_dev.append(mean(fi))
            summ_p = [[summary_per_device(per_dev[i], [own[i]])[k][0] for i in range(len(scenes))]
                      for k in range(nsteps)]
            rec.update({
                "bp_total": mean([sum(sv) for sv in summ_p[1:]]),
                "bp_big": max(max(sv) for sv in summ_p[1:]),
                "bp_fuel_big": max(fuel_dev), "bp_fuel_total": math.fsum(fuel_dev),
                "bp_shape_p95": shape_p95(assemble(per_dev, own, like), truth, (gx, gy), paths),
            })
        rows.append(rec)
        print(f"{zr} x {zc}: done", flush=True)

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    ns = "not simulated (Dyne's limits)"
    L = ["# Raw data to a central machine or summaries from the devices: the zones axis (first slice)\n",
         f"Generated by `scripts/run_crossover.py` with dyne `{dyne}`; CI regenerates it and fails if it differs. "
         "Written by an AI assistant (Claude Code). Design record: `docs/design/2026-12-19-raw-or-summary-crossover.md` "
         "(issue #85). **First slice:** the zones axis at 6 sensors per device and 15 Hz, static room (map only; "
         "obstacle tracks, the sensors axis and the discs and moved-box scenarios follow). Per step after Dyne's "
         f"{WARMUP} warm-up steps, over {nsteps} steps; counted measures are exact, the shape error is measured.\n",
         "**(a) raw to centre:** each of the 9 devices sends its 6 sensors' frames every step; the central machine "
         "runs Dyne's shape solver on one region. **(b) summary:** each device runs it on its own region of the "
         "3 × 3 split (L = 11) and sends its region's map changes above 5 mm; Dyne's hand-over between neighbouring "
         "regions is counted too. A sensor of R × C zones is simulated as C zones in the plane; R counts only in "
         "raw bytes (2D).\n",
         "| Zones (rows × columns) | (a) raw bytes per step, total: Dyne wire / compact | (b) bytes per step, total "
         "(mean): summaries + exchange between devices | (b) the same with the exchange × R ¹ | (b) largest device's summary, max | (a) instructions per "
         "step at the centre (mean) | (b) instructions per step: total / largest device (mean) | Shape error P95 "
         "within 1 m (m): (a) / (b) |",
         "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        p = r["point"]
        ra = " / ".join(f"{DEVICES * r['raw'][e]:,}" for e in ENCODINGS)
        if r["sim"]:
            L.append(f"| {p.rows} × {p.cols} | {ra} | {r['b_total']:,.0f} = {r['b_summary_total']:,.0f} + "
                     f"{r['b_exchange']:,.0f} | {r['b_summary_total'] + p.rows * r['b_exchange']:,.0f} | "
                     f"{r['b_summary_big']:,} | {r['a_fuel_central']:,.0f} | "
                     f"{r['b_fuel_total']:,.0f} / {r['b_fuel_big']:,.0f} | {r['a_shape_p95']:.4f} / "
                     f"{r['b_shape_p95']:.4f} |")
        else:
            L.append(f"| {p.rows} × {p.cols} | {ra} | {ns} | {ns} | {ns} | {ns} | {ns} | {ns} |")
        csv.append([p.rows, p.cols, p.sensors, p.rate_hz, r["raw"]["dyne-wire"], r["raw"]["compact"],
                    f"{r['b_summary_total'] / DEVICES:.1f}" if r["sim"] else "",
                    f"{r['b_exchange'] / DEVICES:.1f}" if r["sim"] else "",
                    f"{r['a_fuel_central']:.0f}" if r["sim"] else "",
                    f"{r['b_fuel_big']:.0f}" if r["sim"] else "",
                    f"{r['a_shape_p95']:.4f}" if r["sim"] else "", f"{r['b_shape_p95']:.4f}" if r["sim"] else "",
                    f"{r['bp_total'] / DEVICES:.1f}" if r["sim"] else "",
                    f"{r['bp_fuel_big']:.0f}" if r["sim"] else "",
                    f"{r['bp_shape_p95']:.4f}" if r["sim"] else ""])
    L.append("")
    L.append("**(b′) devices keep their own rays** (deviation of 2026-12-22): each device runs Dyne's shape solver "
             "alone on one region covering the whole room, from its own six sensors, and sends the map changes "
             "above 5 mm for its own area (its Voronoi cell among the nine devices); nothing is handed over between "
             "devices, so rows count only in raw bytes. Its computation covers the whole room as simulated, which "
             "overstates what a device needs for its own area.\n")
    L.append("| Zones (rows × columns) | (a) raw bytes per step, total: Dyne wire / compact | (b′) bytes per step, "
             "total (mean) | (b′) largest device's summary, max | (b′) instructions per step: total / largest device "
             "(mean) | Shape error P95 within 1 m (m): (a) / (b′) |")
    L.append("|---|---|---|---|---|---|")
    for r in rows:
        p = r["point"]
        ra = " / ".join(f"{DEVICES * r['raw'][e]:,}" for e in ENCODINGS)
        if r["sim"]:
            L.append(f"| {p.rows} × {p.cols} | {ra} | {r['bp_total']:,.0f} | {r['bp_big']:,} | "
                     f"{r['bp_fuel_total']:,.0f} / {r['bp_fuel_big']:,.0f} | {r['a_shape_p95']:.4f} / "
                     f"{r['bp_shape_p95']:.4f} |")
        else:
            L.append(f"| {p.rows} × {p.cols} | {ra} | {ns} | {ns} | {ns} | {ns} |")
    L.append("")
    L.append("¹ In the 2D simulator a sensor's R rows multiply its raw bytes but not Dyne's hand-over of rays between "
             "regions, which is per simulated zone. In a 3D room each row's rays would be handed over too, so the "
             "column with the exchange × R is the consistent reading of the design record's rule that rows count in "
             "bytes; the column before it is as simulated. Computation is not scaled by R in either set-up (it is as "
             "simulated, for C columns), which understates the per-zone part of both.\n")
    L.append("Per second at 5, 15 or 30 Hz: bytes per step × the rate (only 15 Hz is simulated; accuracy at other "
             "rates is not measured). The first step of (b) sends every observed point: "
             + "; ".join(f"{r['point'].rows} × {r['point'].cols}: {r['b_summary_first']:,} B" for r in rows if r["sim"])
             + ".")
    L.append("")
    L.append("The CSV next to this table (`crossover.csv`) is for dyne#503's energy table.")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    head = ("rows,cols,sensors_per_device,rate_hz,R_raw_bytes_per_device_per_step_dyne_wire_B,"
            "R_raw_bytes_per_device_per_step_compact_B,S_summary_bytes_per_device_per_step_mean_B,"
            "exchange_bytes_per_device_per_step_mean_B,k_instructions_per_step_central_a,"
            "k_instructions_per_step_largest_device_b,shape_error_p95_a_m,shape_error_p95_b_m,"
            "S_summary_bytes_per_device_per_step_mean_bprime_B,k_instructions_per_step_largest_device_bprime,"
            "shape_error_p95_bprime_m")
    Path(a.csv).write_text(head + "\n" + "\n".join(",".join(str(x) for x in c) for c in csv) + "\n", encoding="utf-8")
    dump = [{k: (v if k != "point" else [v.rows, v.cols, v.sensors, v.rate_hz]) for k, v in r.items()} for r in rows]
    (ROOT / "target" / "crossover").mkdir(parents=True, exist_ok=True)
    (ROOT / "target" / "crossover" / "zones.json").write_text(json.dumps(dump, indent=1), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
