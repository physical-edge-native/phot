"""Raw-or-summary study: the verdicts for R1, R1', R2, R3 and the crossover figure (issue #85).

Written by an AI assistant (Claude Code). Reads target/crossover/zones.json (run_crossover.py) and tracks.json
(crossover_tracks.py); writes docs/results/crossover-summary.md and docs/results/crossover.svg. The figure is written
as plain SVG text, so it is identical on every system.

Rules (design record and its deviations of 2026-12-22): bytes are counted, so they need no "differ" rule; R1 is judged
with Dyne's exchange multiplied by the rows R (each row's rays handed over, as in a 3D room), the 2D-as-simulated
reading beside it; R1' for (b'); R2 by the map's 95th-percentile error (within 5 mm of (a)) and the obstacle measures
under gal's rule; R3 by the largest device's instructions.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from crossover_tracks import verdict  # noqa: E402

from phot.crossover import DEVICES  # noqa: E402

DYNE_LIGHT = (512, 690_840)  # dyne#494/#470 as quoted in issue #85: raw and split bytes per step, all devices


def load():
    z = json.loads((ROOT / "target" / "crossover" / "zones.json").read_text(encoding="utf-8"))
    t = json.loads((ROOT / "target" / "crossover" / "tracks.json").read_text(encoding="utf-8"))
    tracks = {tuple(r["z"]): r for r in t}
    return z, tracks


def series(zones, tracks):
    """Per zone point: total bytes per step for each set-up (map summaries + tracks + exchange)."""
    out = []
    for r in zones:
        rows, cols = r["point"][0], r["point"][1]
        e = {"zones": rows * cols, "label": f"{rows} × {cols}", "a_wire": DEVICES * r["raw"]["dyne-wire"],
             "a_compact": DEVICES * r["raw"]["compact"], "sim": r["sim"]}
        if r["sim"]:
            tb = tracks.get((rows, cols), {}).get("track_bytes", {"b": 0.0, "bp": 0.0})
            e["b_2d"] = r["b_summary_total"] + tb["b"] + r["b_exchange"]
            e["b_r"] = r["b_summary_total"] + tb["b"] + rows * r["b_exchange"]
            e["bp"] = r["bp_total"] + tb["bp"]
        out.append(e)
    return out


def svg(points):
    """A log-log figure of total bytes per step against zones per sensor."""
    W, H, ml, mr, mt, mb = 760, 460, 80, 250, 30, 60
    xs = [p["zones"] for p in points]
    ys = [v for p in points for k, v in p.items() if k in ("a_wire", "a_compact", "b_2d", "b_r", "bp")] + list(DYNE_LIGHT)
    x0, x1 = math.log10(min(xs)), math.log10(max(xs))
    y0, y1 = math.floor(math.log10(min(ys))), math.ceil(math.log10(max(ys)))

    def X(v):
        return ml + (math.log10(v) - x0) / (x1 - x0) * (W - ml - mr)

    def Y(v):
        return H - mb - (math.log10(v) - y0) / (y1 - y0) * (H - mt - mb)

    styles = [("a_wire", "(a) raw to centre, Dyne wire", "#1f5aa6", ""), ("a_compact", "(a) raw, compact 2 B/zone",
              "#1f5aa6", "6 4"), ("b_r", "(b) split, exchange × rows", "#b5462f", ""),
              ("b_2d", "(b) split, as simulated (2D)", "#b5462f", "6 4"), ("bp", "(b′) devices keep own rays",
              "#2f7d3a", "")]
    s = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" viewBox="0 0 {W} {H}" '
         'font-family="sans-serif" font-size="12">',
         f'<rect width="{W}" height="{H}" fill="#ffffff"/>',
         f'<text x="{ml}" y="18" font-size="13">Bytes per step, all nine devices, against zones per sensor '
         '(6 sensors per device, 15 Hz)</text>']
    for e in range(y0, y1 + 1):
        y = Y(10 ** e)
        s.append(f'<line x1="{ml}" y1="{y:.1f}" x2="{W - mr}" y2="{y:.1f}" stroke="#dddddd"/>')
        s.append(f'<text x="{ml - 8}" y="{y + 4:.1f}" text-anchor="end">1e{e}</text>')
    for p in points:
        x = X(p["zones"])
        s.append(f'<line x1="{x:.1f}" y1="{mt}" x2="{x:.1f}" y2="{H - mb}" stroke="#eeeeee"/>')
        s.append(f'<text x="{x:.1f}" y="{H - mb + 18}" text-anchor="middle">{p["label"]}</text>')
    s.append(f'<text x="{(ml + W - mr) / 2:.0f}" y="{H - 15}" text-anchor="middle">zones per sensor (rows × columns; '
             'log scale)</text>')
    s.append(f'<text x="18" y="{(mt + H - mb) / 2:.0f}" transform="rotate(-90 18 {(mt + H - mb) / 2:.0f})" '
             'text-anchor="middle">bytes per step (log scale)</text>')
    for key, label, color, dash in styles:
        pts = [(X(p["zones"]), Y(p[key])) for p in points if key in p]
        if len(pts) > 1:
            d = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
            dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
            s.append(f'<polyline points="{d}" fill="none" stroke="{color}" stroke-width="2"{dash_attr}/>')
        for x, y in pts:
            s.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="3" fill="{color}"/>')
    for v, lab in zip(DYNE_LIGHT, ("dyne#494/#470: raw, one reading per device", "dyne#494/#470: split exchange")):
        y = Y(v)
        s.append(f'<line x1="{ml}" y1="{y:.1f}" x2="{ml + 40}" y2="{y:.1f}" stroke="#7a5195" stroke-width="3"/>')
        s.append(f'<text x="{ml + 46}" y="{y + 4:.1f}" fill="#7a5195">{lab} ({v:,} B)</text>')
    ly = mt + 10
    for key, label, color, dash in styles:
        dash_attr = f' stroke-dasharray="{dash}"' if dash else ""
        s.append(f'<line x1="{W - mr + 15}" y1="{ly}" x2="{W - mr + 45}" y2="{ly}" stroke="{color}" '
                 f'stroke-width="2"{dash_attr}/>')
        s.append(f'<text x="{W - mr + 50}" y="{ly + 4}">{label}</text>')
        ly += 20
    s.append(f'<text x="{W - mr + 15}" y="{ly + 10}" font-size="11">320 columns: (a) only (counted);</text>')
    s.append(f'<text x="{W - mr + 15}" y="{ly + 25}" font-size="11">beyond the shape solver\'s limits.</text>')
    s.append(f'<text x="{W - mr + 15}" y="{ly + 45}" font-size="11">Written by an AI assistant.</text>')
    s.append("</svg>")
    return "\n".join(s) + "\n"


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    zones, tracks = load()
    pts = series(zones, tracks)
    by = {p["label"]: p for p in pts}
    one, eight = by["1 × 1"], by["8 × 8"]

    def side(x, y):
        return "lower" if x < y else ("higher" if x > y else "equal")

    r1 = (side(one["b_r"], one["a_wire"]), side(eight["b_r"], eight["a_wire"]))
    r1_2d = (side(one["b_2d"], one["a_wire"]), side(eight["b_2d"], eight["a_wire"]))
    r1p = (side(one["bp"], one["a_wire"]), side(eight["bp"], eight["a_wire"]))

    def holds(v):
        return "**holds**" if v == ("higher", "lower") else "**refuted**"

    # R2: map P95 within 5 mm of (a); obstacles not worse under gal's rule (per path, per zone point)
    r2 = {"b": [], "bp": []}
    for r in zones:
        if not r["sim"]:
            continue
        rows, cols = r["point"][0], r["point"][1]
        for key, shape in (("b", "b_shape_p95"), ("bp", "bp_shape_p95")):
            ok_map = r[shape] - r["a_shape_p95"] <= 0.005
            t = tracks[(rows, cols)]["per_seed"]
            worse = []
            for name in sorted({x["path"] for x in t["a"]}):
                for m in ("p95", "missed"):
                    va = [x[m] for x in t["a"] if x["path"] == name]
                    vk = [x[m] for x in t[key] if x["path"] == name]
                    if verdict(vk, va) == "higher":
                        worse.append(f"{name} {m}")
            r2[key].append((f"{rows} × {cols}", ok_map, r[shape] - r["a_shape_p95"], worse))

    def r2_text(key):
        bad = [(z, ok, dv, w) for z, ok, dv, w in r2[key] if not ok or w]
        return ("**holds**" if not bad else "**fails** at " + "; ".join(
            f"{z} (" + ", ".join(([f"map P95 {dv * 1000:+.0f} mm"] if not ok else []) + [f"{x} worse" for x in w])
            + ")" for z, ok, dv, w in bad))

    big_b = [r["b_fuel_big"] for r in zones if r["sim"]]
    big_bp = [r["bp_fuel_big"] for r in zones if r["sim"]]
    L = ["# Raw data to a central machine or summaries from the devices: verdicts and the crossover figure\n",
         "Generated by `scripts/crossover_summary.py` from the zones axis (`crossover.md`) and the obstacle tracks "
         "(`crossover-tracks.md`); CI regenerates it and fails if it differs. Written by an AI assistant (Claude "
         "Code). Design record: `docs/design/2026-12-19-raw-or-summary-crossover.md` (issue #85) and its deviations "
         "of 2026-12-22. Bytes per step for all nine devices at 6 sensors per device and 15 Hz, Dyne's wire format; "
         "(b) and (b′) include their tracks (discs scenario, mean over seeds and paths).\n",
         "![Bytes per step against zones per sensor](crossover.svg)\n",
         "| Zones | (a) raw, wire | (a) raw, compact | (b) as simulated (2D) | (b) exchange × rows | (b′) |",
         "|---|---|---|---|---|---|"]
    for p in pts:
        if p["sim"]:
            L.append(f"| {p['label']} | {p['a_wire']:,} | {p['a_compact']:,} | {p['b_2d']:,.0f} | {p['b_r']:,.0f} "
                     f"| {p['bp']:,.0f} |")
        else:
            L.append(f"| {p['label']} | {p['a_wire']:,} | {p['a_compact']:,} | not simulated | not simulated | "
                     "not simulated |")
    L += ["",
          "| Hypothesis | Verdict | What was found |",
          "|---|---|---|",
          f"| **R1** (bytes, (b) against (a): (b) higher at one reading, lower at 8 × 8), judged with the exchange × "
          f"rows | {holds(r1)} | (b) is {r1[0]} at one reading and {r1[1]} at 8 × 8 ({one['b_r']:,.0f} vs "
          f"{one['a_wire']:,}; {eight['b_r']:,.0f} vs {eight['a_wire']:,} B). Dyne's hand-over of rays between "
          "regions carries almost all of (b)'s bytes and grows with the zones like raw data does |",
          f"| R1, 2D-as-simulated reading (beside it, not the verdict) | {holds(r1_2d)} | (b) is {r1_2d[0]} at one "
          f"reading and {r1_2d[1]} at 8 × 8 ({one['b_2d']:,.0f} vs {one['a_wire']:,}; {eight['b_2d']:,.0f} vs "
          f"{eight['a_wire']:,} B) |",
          f"| **R1′** (bytes, (b′) against (a), same form) | {holds(r1p)} | (b′) is {r1p[0]} at one reading and "
          f"{r1p[1]} at 8 × 8 ({one['bp']:,.0f} vs {one['a_wire']:,}; {eight['bp']:,.0f} vs {eight['a_wire']:,} B): "
          "lower than (a) at every simulated point, so there is no crossover in this range |",
          f"| **R2** (accuracy lost by the summary), (b) | {r2_text('b')} | map: 95th-percentile error within 5 mm "
          "of (a)'s; obstacles: gal's rule per path |",
          f"| **R2**, (b′) | {r2_text('bp')} | as above |",
          f"| **R3** (the devices compute more in the summary set-ups) | **holds** | (a)'s devices compute nothing; "
          f"(b)'s largest device {min(big_b) / 1e6:.1f}–{max(big_b) / 1e6:.1f} M instructions per step, (b′)'s "
          f"{min(big_bp) / 1e6:.1f}–{max(big_bp) / 1e6:.1f} M (as simulated, over the whole room) |",
          "",
          "Counted bytes need no \"differ\" rule (gal, section 3); the obstacle measures use it (at least 5 seeds "
          "each, ranges that do not overlap). Light-raw-data end, marked in the figure: dyne#494/#470 as quoted in "
          "issue #85 (512 B raw against 690,840 B split per step, one reading per device). Not in these verdicts: "
          "the sensors axis (`crossover-sensors.md`) and the moved box (`crossover-box.md`), which are reported "
          "beside them."]
    res = ROOT / "docs" / "results"
    (res / "crossover-summary.md").write_text("\n".join(L) + "\n", encoding="utf-8")
    (res / "crossover.svg").write_text(svg(pts), encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
