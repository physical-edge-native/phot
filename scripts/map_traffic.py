"""Map traffic in S1b and S2 counted by one rule: (a) every change, (b) changes above a 5 mm tolerance.

Written by an AI assistant (Claude Code). Rules fixed in the design record before running (section "Map traffic,
counted by one rule", issue #67). Usage: python scripts/map_traffic.py [--out docs/results/map-traffic.md]
Needs scripts/dyne_room.sh to have run.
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

from run_s1 import robot_maps  # noqa: E402
from run_s2 import WARMUP, moved_box_maps  # noqa: E402

from phot.dynemap import DyneMap, read_snapshot_csv  # noqa: E402
from phot.paths import headings, load_paths, positions  # noqa: E402
from phot.scenarios import load_obstacles  # noqa: E402
from phot.sensors import robot_sensor_poses  # noqa: E402

TOL_M = 0.005  # (b): design record, fixed before running
POINT_BYTES = 8  # float32 distance + 4-byte index
HEADER_BYTES = 8


def static_maps(like, nsteps):
    """S2's map along the robot's steps when the devices keep updating it: Dyne's shape solver as in the tutorial
    (8 x 4 regions), the robot's step k = Dyne's step WARMUP + k (snapshot WARMUP + k + 1), as in run_s2."""
    out = ROOT / "target" / "s2-static-steps"
    snap = out / "snap"
    total = WARMUP + nsteps
    if not (snap / f"shape_step{total:05d}.csv").exists():
        snap.mkdir(parents=True, exist_ok=True)
        exe = ".exe" if os.name == "nt" else ""
        dyne = ROOT / "third_party" / "dyne"
        cmd = [str(dyne / "target" / "release" / f"dyne-sim2d{exe}"),
               "--wasm", str(dyne / "crates/sdf2d-grid-actor/target/wasm32-unknown-unknown/release/sdf2d_grid_actor.wasm"),
               "--scene", "crates/dyne-sim2d/scenes/room6.txt", "--steps", str(total), "--px", "8", "--py", "4",
               "--h", "0.025", "--zones", "64", "--fov-deg", "60", "--noise-m", "0.002", "--snapshot-every", "1",
               "--snapshot-dir", str(snap)]
        log = subprocess.run(cmd, cwd=dyne, capture_output=True, text=True)
        (out / "log.txt").write_text(log.stdout + log.stderr, encoding="utf-8")
        if log.returncode != 0 or "PASS (bit-exact)" not in log.stdout:
            raise SystemExit(f"dyne-sim2d failed on the static room, see {out / 'log.txt'}")
    return [read_snapshot_csv(snap / f"shape_step{WARMUP + k + 1:05d}.csv", like) for k in range(nsteps)]


def traffic(maps):
    """Bytes per step under (a) every change and (b) the 5 mm dead band; step 0 sends every observed point."""
    a, b = [], []
    prev = None
    sent_obs = np.zeros_like(maps[0].observed)
    sent_phi = np.zeros_like(maps[0].phi)
    for m in maps:
        if prev is None:
            na = int(m.observed.sum())
        else:
            na = int(np.count_nonzero((prev.observed != m.observed) | (m.observed & (prev.phi != m.phi))))
        send = (m.observed != sent_obs) | (m.observed & (np.abs(m.phi - sent_phi) > TOL_M))
        sent_obs = np.where(send, m.observed, sent_obs)
        sent_phi = np.where(send, m.phi, sent_phi)
        a.append(HEADER_BYTES + POINT_BYTES * na)
        b.append(HEADER_BYTES + POINT_BYTES * int(send.sum()))
        prev = m
    return a, b


def fmt(v):
    rest = v[1:]
    return f"{v[0]:,} | {int(np.median(rest)):,} / {max(rest):,}"


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "map-traffic.md"))
    a = ap.parse_args()
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    room_text = (ROOT / cfgp["room"]).read_text(encoding="utf-8")
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    paths = {}
    for name, poly in cfgp["paths"].items():
        poly = np.asarray(poly, dtype=np.float64)
        rpos = positions(poly, cfgp["speed_m_per_s"], cfgp["step_s"])
        paths[name] = (rpos, headings(poly, rpos))
    longest = max(len(p[0]) for p in paths.values())
    s2_static = static_maps(like, longest)
    s2_box = moved_box_maps(room_text, cfgo, like, longest)

    rows = []
    for name, (rpos, rhd) in paths.items():
        n = len(rpos)
        rows.append((name, "S2", "devices keep updating", "static, discs", traffic(s2_static[:n])))
        rows.append((name, "S2", "devices keep updating", "moved box", traffic(s2_box[:n])))
        poses = [robot_sensor_poses(p[0], p[1], h) for p, h in zip(rpos, rhd)]
        for start, passes in (("A cold start", 1), ("B second pass", 2)):
            for scen, box in (("static, discs", None), ("moved box", cfgo["moved_box"])):
                res = robot_maps(room_text, poses, like, passes, box, f"{name}-{'box' if box else 'static'}")
                maps = res[0] if isinstance(res, tuple) else res
                rows.append((name, "S1b", start, scen, traffic(maps)))
        print(f"{name}: done")

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# Map traffic in S1b and S2, counted by one rule\n",
         f"Generated by `scripts/map_traffic.py` with dyne `{dyne}`; CI regenerates it and fails if it differs. "
         "Written by an AI assistant (Claude Code). Issue #67; rules fixed in the design record before running "
         "(section \"Map traffic, counted by one rule\"), by the coordinator's decision on issue #62. The maps do "
         "not depend on the seed.\n",
         "Map bytes only: obstacle tracks (8 + 20 bytes each) and S1b's frames going up (6,336 bytes per step) "
         "come on top, as in the first tables. In S2 the map goes from the devices to the robot; in S1b from the "
         "cloud to the robot. Each step: an 8-byte header and 8 bytes (float32 distance, 4-byte index) per point "
         "sent; the first step sends every observed point. (a) every point whose observed flag or distance changed "
         "since the previous step; (b) every point whose observed flag changed or whose distance differs by more "
         "than 5 mm from the value the robot last got.\n",
         "**The first tables count by different rules, and are kept as they are:** `s2-first-table.md` counts S2's "
         "map once before the run (49,411 bytes) and nothing per step, as the map is fixed there; "
         "`s1-first-table.md` counts S1b's map by rule (a). H2 compares only (a) with (a) or (b) with (b), from "
         "this table.\n",
         "| Path | Set-up | Map source | Scenario | (a) first step | (a) per later step, median / max | "
         "(b) first step | (b) per later step, median / max |",
         "|---|---|---|---|---|---|---|---|"]
    for name, setup, src, scen, (ta, tb) in rows:
        L.append(f"| {name} | {setup} | {src} | {scen} | {fmt(ta)} | {fmt(tb)} |")
    L.append("")
    L.append("Bytes per step. S2's map here is Dyne's shape solver as in the tutorial (8 × 4 regions, after 40 "
             "warm-up steps) kept running along the path, so it differs slightly from the fixed map scored in "
             "`s2-first-table.md` for the static and discs scenarios; the moved-box map is the one scored there.")
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
