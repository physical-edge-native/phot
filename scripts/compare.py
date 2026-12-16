"""The first comparison, like with like, under gal's rule: verdicts for H1-H6 from per-seed statistics.

Written by an AI assistant (Claude Code). Issue #72. Reads target/perseed/{s1,s2,s3}.json (written by run_s1.py,
run_s2.py, run_s3.py), the map traffic (map_traffic.py's functions), the robot's shape-solver instructions (run_s1's
perf logs) and the memory column of docs/results/s2-costs.md. Writes docs/results/comparison.md.

"Differ" (design record, pass conditions, as gal defines): each side has at least 5 seeds and their per-seed ranges
(minimum to maximum) do not overlap; otherwise "no difference shown". A hypothesis passes when its direction holds
under "differ" in every scenario where it applies, fails when the opposite holds under "differ" in any, and is
otherwise "no difference shown".

The committed comparison.md is the one CI produces (Linux, macOS and Windows agree). On some other machines a few
blind-share ranges differ in the 4th significant digit: a ray's end can fall exactly on a cell boundary, and the C
maths library's sine and cosine, chosen at run time for the processor, can differ in the last bit. No verdict depends
on it.
"""

from __future__ import annotations

import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from map_traffic import static_maps, traffic  # noqa: E402
from run_s1 import FRAME_BYTES, LAGS, robot_maps  # noqa: E402
from run_s2 import moved_box_maps  # noqa: E402

from phot.dynemap import DyneMap  # noqa: E402
from phot.paths import headings, load_paths, positions  # noqa: E402
from phot.scenarios import load_obstacles  # noqa: E402
from phot.sensors import robot_sensor_poses  # noqa: E402

UP_BYTES = 6 * FRAME_BYTES  # S1b: the robot's six frames per step
ESP32_USABLE_KIB = 4096  # dyne docs/2026-11-13-firmware-nodes.md: the ESP32 can use 4 MB of the 8 MB PSRAM


def load(name):
    return json.loads((ROOT / "target" / "perseed" / f"{name}.json").read_text(encoding="utf-8"))


def series(rows, key, **match):
    """Per-seed values of `key` for the rows matching every item of `match`, in seed order."""
    sel = sorted((r for r in rows if all(r.get(k) == v for k, v in match.items())), key=lambda r: r["seed"])
    return [r[key] for r in sel]


def cmp(a, b):
    """'lower', 'higher' (a relative to b, under "differ"), 'no difference shown', or 'too few seeds'."""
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
    if not v:
        return "—"
    fmt = (lambda x: f"{x:,.0f}") if max(abs(x) for x in v) >= 100 else (lambda x: f"{x:.4g}")
    return f"{fmt(min(v))}–{fmt(max(v))} ({len(v)})"


def overall(verdicts, want):
    opposite = {"lower": "higher", "higher": "lower"}[want]
    if any(v == opposite for v in verdicts):
        return "**fails**"
    if verdicts and all(v == want for v in verdicts):
        return "**passes**"
    return "**no difference shown**"


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    s1, s2, s3 = load("s1"), load("s2"), load("s3")
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    room_text = (ROOT / cfgp["room"]).read_text(encoding="utf-8")
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    paths = list(cfgp["paths"])
    scens = ("static", "discs", "moved_box")
    seeds = sorted({r["seed"] for r in s2})
    starts = ("A cold start", "B second pass")

    # map traffic per step (mean over the path; seed-independent) and the robot's shape-solver instructions
    longest = max(len(positions(p, cfgp["speed_m_per_s"], cfgp["step_s"])) for p in cfgp["paths"].values())
    upd, box = static_maps(like, longest), moved_box_maps(room_text, cfgo, like, longest)
    s2_map, s1_fuel = {}, {}
    for name in paths:
        poly = np.asarray(cfgp["paths"][name], dtype=np.float64)
        rpos = positions(poly, cfgp["speed_m_per_s"], cfgp["step_s"])
        n = len(rpos)
        for scen in scens:
            ta, tb = traffic(box[:n] if scen == "moved_box" else upd[:n])
            s2_map[(name, scen)] = (math.fsum(ta) / len(ta), math.fsum(tb) / len(tb))
        poses = [robot_sensor_poses(p[0], p[1], h) for p, h in zip(rpos, headings(poly, rpos))]
        for start, passes in zip(starts, (1, 2)):
            for scen in scens:
                bx = cfgo["moved_box"] if scen == "moved_box" else None
                _, fuel, _ = robot_maps(room_text, poses, like, passes, bx, f"{name}-{'box' if bx else 'static'}")
                s1_fuel[(name, start, scen)] = math.fsum(fuel) / len(fuel)

    L = ["# The first comparison, like with like (verdicts under gal's rule)\n",
         f"Generated by `scripts/compare.py` from the per-seed statistics of `run_s1.py`, `run_s2.py` and "
         f"`run_s3.py` (seeds {seeds[0]}–{seeds[-1]}); CI regenerates it and fails if it differs. Written by an AI "
         "assistant (Claude Code). Issue #72. The prose record is `2026-12-16-first-comparison-results.md`.\n",
         "**Rule** (design record, pass conditions): two set-ups *differ* on a measure only when each has at least 5 "
         "seeds and their per-seed ranges (minimum–maximum) do not overlap; otherwise *no difference shown*. A "
         "hypothesis passes when its direction holds under \"differ\" in every scenario where it applies, fails when "
         "the opposite holds in any, and is otherwise *no difference shown*. Ranges are shown as min–max (number of "
         "seeds with a value). The per-seed statistic of each measure is the tables' statistic computed per seed "
         "(chosen after the aggregate tables were seen; stated here). Static measures (map bytes, the shape "
         "solver's instructions) do not depend on the seed: their range is one value.\n"]

    # H1
    L.append("## H1 — the robot's computation per step is lower in S3 than in S1a\n")
    L.append("Central part = the robot. The two parts have different units and are judged separately: Dyne's shape "
             "solver (instructions per step; the robot runs none in S3) and phot's estimator (operations per step).\n")
    L.append("| Path | Scenario | S1a start | Shape solver: S1a / S3 | Verdict | Estimator: S1a | S3-i | Verdict | "
             "S3-ii | Verdict |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    v_shape, v_est = [], []
    for name in paths:
        for scen in scens:
            for start in starts:
                fa = [s1_fuel[(name, start, scen)]] * len(seeds)
                vs = cmp([0.0] * len(seeds), fa)
                v_shape.append(vs)
                e1 = series(s1, "ops_mean", setup="S1a", path=name, scenario=scen, start=start)
                ei = series(s3, "ops_mean", setup="S3-i", path=name, scenario=scen, d=0)
                eii = series(s3, "ops_mean", setup="S3-ii", path=name, scenario=scen, d=0)
                vi, vii = cmp(ei, e1), cmp(eii, e1)
                v_est += [vi, vii]
                L.append(f"| {name} | {scen} | {start} | {fa[0]:,.0f} / 0 | {vs} | {rng(e1)} | {rng(ei)} | {vi} | "
                         f"{rng(eii)} | {vii} |")
    L.append("")
    L.append(f"Shape solver part: {overall(v_shape, 'lower')}. Estimator part: {overall(v_est, 'lower')}. "
             "What S3 costs instead is in H2 (data) and in the S3 table (delay d).\n")

    # H2
    L.append("## H2 — the data sent per step to the robot in S2 is lower than the data sent up from the robot in S1b\n")
    L.append(f"S1b sends its six frames up, {UP_BYTES:,} bytes per step, in every case. S2 sends the map, counted by "
             "rule (a) every change or (b) changes above 5 mm (`map-traffic.md`), plus its tracks (20 bytes each, "
             "per seed). Only (a) with (a) and (b) with (b) are compared; the first tables' rows (S2's map counted "
             "once) are not used here.\n")
    L.append("| Path | Scenario | S2, rule (a) | Verdict (a) | S2, rule (b) | Verdict (b) |")
    L.append("|---|---|---|---|---|---|")
    v_a, v_b = [], []
    for name in paths:
        for scen in scens:
            tr = [b - 8 for b in series(s2, "bytes_mean", setup="S2", path=name, scenario=scen)]
            ma, mb = s2_map[(name, scen)]
            ba, bb = [ma + t for t in tr], [mb + t for t in tr]
            va, vb = cmp(ba, [UP_BYTES] * len(seeds)), cmp(bb, [UP_BYTES] * len(seeds))
            v_a.append(va)
            v_b.append(vb)
            L.append(f"| {name} | {scen} | {rng(ba)} | {va} | {rng(bb)} | {vb} |")
    L.append("")
    L.append(f"Rule (a): {overall(v_a, 'lower')}. Rule (b): {overall(v_b, 'lower')}.\n")

    # H3
    L.append("## H3 — the blind spots near the robot are fewer in S3 than in both S1 and S2\n")
    L.append("Per-seed mean blind share within 1 m along the path. S3's blind share is the same for S3-i and S3-ii. "
             "At d = 0 S3 is compared with S1a and S2; at d = 2, 3, 9, 12 with S1b at the same d.\n")
    L.append("| Path | Scenario | d | S3 | S1 (cold start) | Verdict | S1 (second pass) | Verdict | S2 (d = 0 only) | "
             "Verdict |")
    L.append("|---|---|---|---|---|---|---|---|---|---|")
    v3 = []
    for name in paths:
        for scen in scens:
            for d in (0,) + LAGS:
                b3 = series(s3, "blind_mean", setup="S3-i", path=name, scenario=scen, d=d)
                su = "S1a" if d == 0 else "S1b"
                ba = series(s1, "blind_mean", setup=su, path=name, scenario=scen, start=starts[0], d=d)
                bb = series(s1, "blind_mean", setup=su, path=name, scenario=scen, start=starts[1], d=d)
                va, vb = cmp(b3, ba), cmp(b3, bb)
                v3 += [va, vb]
                c2 = "—"
                if d == 0:
                    b2 = series(s2, "blind_mean", setup="S2", path=name, scenario=scen)
                    v2 = cmp(b3, b2)
                    v3.append(v2)
                    c2 = f"{rng(b2)} | {v2}"
                else:
                    c2 = "— | —"
                L.append(f"| {name} | {scen} | {d} | {rng(b3)} | {rng(ba)} | {va} | {rng(bb)} | {vb} | {c2} |")
    L.append("")
    L.append(f"H3: {overall(v3, 'lower')}.\n")

    # H4
    L.append("## H4 — for moving discs near the robot, the delay in steps is longer in S2 than in S1a\n")
    L.append("Per-seed maximum delay (steps from a disc coming within 1 m to an estimate within 10 cm); discs "
             "scenario only. A seed with no such disc, or none that came within 10 cm, has no value.\n")
    L.append("| Path | S2 | S1a (cold start) | Verdict | S1a (second pass) | Verdict |")
    L.append("|---|---|---|---|---|---|")
    v4 = []
    for name in paths:
        d2 = series(s2, "delay_max", setup="S2", path=name, scenario="discs")
        da = series(s1, "delay_max", setup="S1a", path=name, scenario="discs", start=starts[0])
        db = series(s1, "delay_max", setup="S1a", path=name, scenario="discs", start=starts[1])
        va, vb = cmp(d2, da), cmp(d2, db)
        v4 += [va, vb]
        L.append(f"| {name} | {rng(d2)} | {rng(da)} | {va} | {rng(db)} | {vb} |")
    L.append("")
    L.append(f"H4: {overall(v4, 'higher')}.\n")

    # H5
    L.append("## H5 — in S2 and S3 the largest edge device's memory fits the ESP32 board\n")
    mem = {}
    for line in (ROOT / "docs" / "results" / "s2-costs.md").read_text(encoding="utf-8").splitlines():
        m = re.match(r"\| (shape|heat)[^|]*\|.*\| (\d+) pages \((\d+) KiB\) \|$", line)
        if m:
            mem[m.group(1)] = max(mem.get(m.group(1), 0), int(m.group(3)))
    L.append(f"Usable memory: {ESP32_USABLE_KIB:,} KiB, from Dyne's firmware record (`docs/2026-11-13-firmware-nodes.md` "
             "in the pinned dyne: the ESP32 can use 4 MB of the ESP32-DevKitC-VE's 8 MB PSRAM, and a component whose "
             "linear memory is at most 4 MB is expected to fit). Memory per device: the WebAssembly component's "
             "linear memory (`s2-costs.md`), the same for every split.\n")
    L.append("| Part on the largest edge device | Memory | Fits 4,096 KiB |")
    L.append("|---|---|---|")
    for k, label in (("shape", "Dyne's shape solver"), ("heat", "Dyne's heat solver")):
        L.append(f"| {label} | {mem[k]:,} KiB | {'yes' if mem[k] < ESP32_USABLE_KIB else 'no'} |")
    L.append("")
    h5 = "**passes**" if all(v < ESP32_USABLE_KIB for v in mem.values()) else "**fails**"
    L.append(f"H5: {h5} (on the shape solver's memory). phot's obstacle estimator on the gathering device is not "
             "a WebAssembly component yet; its working memory is in `s2-estimator-costs.md`.\n")

    # H6
    L.append("## H6 — at the same sensors, S3's accuracy of obstacle positions near the robot is not worse than S1a's\n")
    L.append("Discs scenario, d = 0. Per-seed 95th-percentile obstacle error and missed share. \"Not worse\": H6 "
             "fails when S3 is worse under \"differ\" in any case, passes when S3 is better under \"differ\" in every "
             "case, and is otherwise *no difference shown* (which does not contradict \"not worse\").\n")
    L.append("| Path | Variant | S1a start | P95 error: S3 | S1a | Verdict | Missed share: S3 | S1a | Verdict |")
    L.append("|---|---|---|---|---|---|---|---|---|")
    v6 = []
    for name in paths:
        for v in ("S3-i", "S3-ii"):
            for start in starts:
                p3 = series(s3, "obst_p95", setup=v, path=name, scenario="discs", d=0)
                p1 = series(s1, "obst_p95", setup="S1a", path=name, scenario="discs", start=start)
                m3 = series(s3, "missed", setup=v, path=name, scenario="discs", d=0)
                m1 = series(s1, "missed", setup="S1a", path=name, scenario="discs", start=start)
                vp, vm = cmp(p3, p1), cmp(m3, m1)
                v6 += [vp, vm]
                L.append(f"| {name} | {v} | {start} | {rng(p3)} | {rng(p1)} | {vp} | {rng(m3)} | {rng(m1)} | {vm} |")
    L.append("")
    L.append(f"H6: {overall(v6, 'lower')}.\n")

    out = ROOT / "docs" / "results" / "comparison.md"
    out.write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
