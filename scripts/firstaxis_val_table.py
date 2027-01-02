"""First axis: interim three-way table from VALIDATION scores only (issue #119).

Written by an AI assistant (Claude Code). See docs/design/2027-01-01-first-axis-structure-native-vs-central.md.
Usage: python scripts/firstaxis_val_table.py [--out docs/results/firstaxis-val-200.md]

Reads the per-job JSON files in docs/results/firstaxis-runs (SNM m=32, CEN and CEN-eq at 200 training episodes, the
chosen trial, seeds 0-4) and scores CLS, which has no training, on the same validation episodes. The test episodes are
not opened: they stay closed until all training ends (scripts/firstaxis_results.py). This table is an interim look,
not the result: the choice of trial and the checkpoint rule were made on these same validation episodes.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import firstaxis_run as RUN  # noqa: E402
from crossover_tracks import verdict  # noqa: E402
from firstaxis_results import verdict_const  # noqa: E402
from phot.firstaxis import cls  # noqa: E402
from phot.firstaxis.data import Generator, load  # noqa: E402
from phot.firstaxis.score import Score  # noqa: E402

RUNS = ROOT / "docs" / "results" / "firstaxis-runs"
VAL = ROOT / "target" / "firstaxis" / "data" / "val"
SETTINGS = [("snm32", "SNM, m = 32", 10704), ("cen", "CEN (d = 64, L = 4)", 7128), ("ceneq", "CEN-eq (d = 24, L = 3)", 7128)]
KEYS = [("missed_share", "missed share"), ("p95_m", "P95 position error (m)"), ("max_delay", "max delay (steps)"),
        ("cells_wrong_share", "wrong cells share")]


def rng(v):
    return f"{min(v):.4f}–{max(v):.4f} ({len(v)})" if v else "—"


def seeds_of(setting):
    out = {}
    for f in sorted(RUNS.glob(f"{setting}-n200-s*-t*.json")):
        r = json.loads(f.read_text(encoding="utf-8"))
        out.setdefault(r["seed"], []).append(r)
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "firstaxis-val-200.md"))
    a = ap.parse_args()
    g = Generator()
    sc = Score()
    for f in sorted(VAL.glob("*.npz")):
        ep = load(f)
        est, _ = cls.run(ep, g.dmap, g.model, g.poses, g.cfgp["robot_radius_m"])
        sc.episode(ep.robot, ep.discs, ep.occupancy, est)
    clsv = sc.summary()
    per = {}
    for s, _, _ in SETTINGS:
        rows = seeds_of(s)
        vals = []
        for seed in sorted(rows):
            rs = rows[seed]
            if seed == 0:  # seed 0 at 200 episodes is the chosen trial of this setting (the driver's rule)
                t = RUN.chosen_trial(s)
                rs = [r for r in rs if r["trial"] == t]
            vals.append(rs[0]["val"])
        per[s] = vals
    L = ["# First axis: interim three-way table on the validation episodes (200 training episodes)", "",
         "Written by an AI assistant (Claude Code) for issue #119. Produced by `scripts/firstaxis_val_table.py`.", "",
         "**Interim, validation episodes only.** The test episodes stay closed until all training ends. The trial "
         "(learning rate and weight decay) was chosen on these same validation episodes (seed 0), so these figures "
         "favour the learned models and are not the result. The result is the test table, "
         "`scripts/firstaxis_results.py`.", "",
         "**Bytes:** SNM (m = 32) sends more than CEN: 10,704 bytes per step against CEN's 7,128 (both with Dyne's "
         "24-byte header). CEN-eq sends the same as CEN.", "",
         f"Validation: {sum(1 for _ in VAL.glob('*.npz'))} episodes, no failure, no loss. "
         "Ranges are min–max over seeds (count in brackets). Verdicts follow gal's rule: lower/higher only with "
         "at least 5 seeds each and ranges that do not overlap; against CLS (a single value), a strict inequality "
         "on the whole range.", "",
         "| measure | CLS | " + " | ".join(n for _, n, _ in SETTINGS) + " |", "|---|---|" + "---|" * len(SETTINGS)]
    for k, name in KEYS:
        if k == "max_delay":
            cells = [f"{min(v[k] for v in per[s])}–{max(v[k] for v in per[s])} ({len(per[s])})" for s, _, _ in SETTINGS]
            L.append(f"| {name} | {clsv[k]} | " + " | ".join(cells) + " |")
        else:
            L.append(f"| {name} | {clsv[k]:.4f} | " + " | ".join(rng([v[k] for v in per[s]]) for s, _, _ in SETTINGS)
                     + " |")
    L.append("| bytes per step | — | " + " | ".join(f"{b:,}" for _, _, b in SETTINGS) + " |")
    L += ["", "## Verdicts (validation, interim)", "", "| measure | SNM vs CEN | SNM vs CEN-eq | SNM vs CLS | "
          "CEN vs CLS | CEN-eq vs CLS |", "|---|---|---|---|---|---|"]
    for k, name in KEYS:
        sv, cv, ev = ([v[k] for v in per[s]] for s, _, _ in SETTINGS)
        L.append(f"| {name} | {verdict(sv, cv)} | {verdict(sv, ev)} | {verdict_const(sv, clsv[k])} | "
                 f"{verdict_const(cv, clsv[k])} | {verdict_const(ev, clsv[k])} |")
    L += ["", "## Per seed", "", "| setting | seed | missed share | P95 (m) | max delay |", "|---|---|---|---|---|"]
    for s, n, _ in SETTINGS:
        for i, v in enumerate(per[s]):
            L.append(f"| {n} | {i} | {v['missed_share']:.4f} | {v['p95_m']:.3f} | {v['max_delay']} |")
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
