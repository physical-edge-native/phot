"""Set-up S2: computation per device and bytes between devices for Dyne's shape and heat solvers.

Runs dyne-sim2d at the pinned dyne commit with --perf-log, for the splits decided on issue #52, and writes
docs/results/s2-costs.md. Computation is reported in gal's form (total / central part / largest device): measured as
wasmi fuel (instructions of each node's dyne_step, dyne#376), and from dyne-split's cost model where it has one
(10 operations per grid point for the heat solver; none for the shape solver). Written by an AI assistant
(Claude Code). Usage: python scripts/s2_costs.py
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DYNE = ROOT / "third_party" / "dyne"
OUT = ROOT / "target" / "s2-costs"
EXE = ".exe" if os.name == "nt" else ""
SCENE = "crates/dyne-sim2d/scenes/room6.txt"
READINGS = "crates/dyne-sim2d/scenes/room6_temp.csv"
SHAPE_WASM = "crates/sdf2d-grid-actor/target/wasm32-unknown-unknown/release/sdf2d_grid_actor.wasm"
HEAT_WASM = "crates/heat2d-actor/target/wasm32-unknown-unknown/release/heat2d_actor.wasm"
HEAT_OPS_PER_POINT = 10.0  # dyne-split's model (crates/dyne-split/tests/dyne_cases.rs, dyne-split-compare)

RUNS = [
    # (label, solver, px, py, extra args)
    ("shape, 3 x 3, L = 11 (same field as the S2 table)", "shape", 3, 3, ["--delay", "11"]),
    ("shape, 8 x 4, L = 11 (the tutorial's split)", "shape", 8, 4, []),
    ("shape, 3 x 3, default L = 5 (a different field)", "shape", 3, 3, []),
    ("heat, 3 x 3", "heat", 3, 3, []),
    ("heat, 8 x 4 (the tutorial's split)", "heat", 8, 4, []),
]


def runs(n, p):
    """dyne-split's split of n points into p runs (crates/dyne-split/src/build.rs, runs)."""
    base, extra = divmod(n, p)
    return [base + (1 if i < extra else 0) for i in range(p)]


def run(label, solver, px, py, extra):
    OUT.mkdir(parents=True, exist_ok=True)
    tag = re.sub(r"[^a-z0-9]+", "-", label.lower()).strip("-")
    perf = OUT / f"{tag}.jsonl"
    sim = str(DYNE / "target" / "release" / f"dyne-sim2d{EXE}")
    if solver == "shape":
        cmd = [sim, "--wasm", SHAPE_WASM, "--scene", SCENE, "--steps", "40", "--px", str(px), "--py", str(py),
               "--h", "0.025", "--zones", "64", "--fov-deg", "60", "--noise-m", "0.002"]
    else:
        cmd = [sim, "--wasm", HEAT_WASM, "--scene", SCENE, "--h", "0.1", "--px", str(px), "--py", str(py),
               "--alpha", "1", "--dt", "0.002", "--outer-bc", "zero_grad", "--init-value", "20", "--temp-sensors",
               READINGS, "--nudge-gamma", "0.8", "--steps", "2000"]
    cmd += extra + ["--perf-log", str(perf)]
    p = subprocess.run(cmd, cwd=DYNE, capture_output=True, text=True)
    if p.returncode != 0 or "PASS (bit-exact)" not in p.stdout:
        raise SystemExit(f"{label}: dyne-sim2d failed\n{p.stdout}\n{p.stderr}")
    head = p.stdout.splitlines()[0]
    grid = re.search(r"grid (\d+)x(\d+)", head)
    nx, ny = int(grid.group(1)), int(grid.group(2))
    pages = re.search(r"wasm memory (\d+) pages", head)
    crc = re.search(r"^crc32: split (?:phi )?([0-9a-f]{8})", p.stdout, re.M)
    fuel_step, tx = {}, {}
    steps = set()
    for line in perf.read_text(encoding="utf-8").splitlines():
        r = json.loads(line)
        if r["k"] == "step":
            fuel_step[(r["step"], r["node"])] = r["fuel"]
            steps.add(r["step"])
        elif r["k"] == "tx":
            tx[(r["step"], r["node"])] = tx.get((r["step"], r["node"]), 0) + r["bytes"]
    nodes = px * py
    S = sorted(steps)
    tot = [sum(fuel_step.get((s, n), 0) for n in range(nodes)) for s in S]
    big = [max(fuel_step.get((s, n), 0) for n in range(nodes)) for s in S]
    btot = [sum(tx.get((s, n), 0) for n in range(nodes)) for s in S]
    bbig = [max(tx.get((s, n), 0) for n in range(nodes)) for s in S]
    model = None
    if solver == "heat":
        cells = [a * b for a in runs(nx, px) for b in runs(ny, py)]
        model = (HEAT_OPS_PER_POINT * nx * ny, HEAT_OPS_PER_POINT * max(cells))
    mean = lambda v: sum(v) / len(v)
    return {"label": label, "steps": len(S), "nodes": nodes, "crc": crc.group(1) if crc else "?",
            "fuel_total": mean(tot), "fuel_big": mean(big), "fuel_big_max": max(big),
            "bytes_total": mean(btot), "bytes_big": max(bbig), "pages": int(pages.group(1)) if pages else None,
            "model": model, "grid": (nx, ny)}


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    dyne = subprocess.run(["git", "-C", str(DYNE), "rev-parse", "--short", "HEAD"], capture_output=True,
                          text=True).stdout.strip()
    rows = [run(*r) for r in RUNS]
    import hashlib

    rustc = subprocess.run(["rustc", "--version"], capture_output=True, text=True).stdout.split(" (")[0].strip()
    sums = {name: hashlib.sha256((DYNE / path).read_bytes()).hexdigest()[:16]
            for name, path in (("shape", SHAPE_WASM), ("heat", HEAT_WASM))}
    print(f"{rustc}; SHA-256 (first 16 hex digits): shape {sums['shape']}, heat {sums['heat']}", file=sys.stderr)
    L = ["# Set-up S2: computation per device and bytes between devices (Dyne's solvers)\n",
         f"Generated by `scripts/s2_costs.py` with dyne `{dyne}`; CI regenerates it and fails if it differs. Written by "
         "an AI assistant (Claude Code). In S2 the devices in the space run Dyne's solvers; the robot runs none of them, "
         "so the central part is 0 in every row. Per step, averaged over the run's steps; \"largest device\" is the "
         "device with the most instructions in that step (gal's definition, found by measurement). Measured: "
         "instructions of each node's step (wasmi fuel, dyne#376; one unit per basic WebAssembly instruction, more for "
         "calls, memory and copies). Model: dyne-split's 10 operations per grid point for the heat solver; dyne-split "
         "has no model for the shape solver. phot's obstacle estimator is counted in `s2-estimator-costs.md` (#60).\n",
         f"Instruction counts depend on the compiled WebAssembly, so on the compiler: built with {rustc} (pinned in "
         "CI). The same counts came out on Linux, macOS and Windows, although the component files differ "
         "byte for byte between machines (they embed build paths), so their checksums are printed by this "
         "script and not kept here.\n",
         "| Solver and split | Devices | Grid | Steps | Field CRC-32 | Instructions per step: total / central / largest device "
         "(mean; largest device max) | Model operations per step: total / largest device | Bytes between devices per "
         "step: total (mean) / most from one device (max) | WebAssembly memory per device |",
         "|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        model = (f"{r['model'][0]:,.0f} / {r['model'][1]:,.0f}" if r["model"] else "no model")
        mem = f"{r['pages']} pages ({r['pages'] * 64} KiB)" if r["pages"] else "—"
        L.append(f"| {r['label']} | {r['nodes']} | {r['grid'][0]} x {r['grid'][1]} | {r['steps']} | `{r['crc']}` | "
                 f"{r['fuel_total']:,.0f} / 0 / {r['fuel_big']:,.0f} ({r['fuel_big_max']:,}) | {model} | "
                 f"{r['bytes_total']:,.0f} / {r['bytes_big']:,} | {mem} |")
    L.append("")
    L.append("The heat rows use the tutorial's settings (2000 steps to settle); the shape rows its 40 steps. The "
             "shape solver's result depends on the hand-over delay L (default px + py − 1), not on the split: "
             "3 x 3 with L = 11 gives the same field as 8 x 4 (issue #52).")
    out = ROOT / "docs" / "results" / "s2-costs.md"
    out.write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
