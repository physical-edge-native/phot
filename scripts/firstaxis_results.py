"""First axis: evaluate the trained models on the test episodes, once, and write the results (issue #119).

Written by an AI assistant (Claude Code). Design record: docs/design/2027-01-01-first-axis-structure-native-vs-central.md.
Usage: python scripts/firstaxis_results.py [--out docs/results/firstaxis-results.md]
Needs scripts/firstaxis_run.py to have finished (checkpoints in target/firstaxis/ckpt, one JSON per job in
docs/results/firstaxis-runs) and scripts/firstaxis_cls.py (docs/results/firstaxis-cls.json). This is the only script
that opens the test episodes for SNM and CEN. Per-seed values go to docs/results/firstaxis-results.json.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

import numpy as np  # noqa: E402
import torch  # noqa: E402

import firstaxis_run as RUN  # noqa: E402
from crossover_tracks import rng, verdict  # noqa: E402
from phot.firstaxis import evaluate as E  # noqa: E402
from phot.firstaxis import models as M  # noqa: E402
from phot.firstaxis import ops as O  # noqa: E402
from phot.firstaxis import traffic as T  # noqa: E402
from phot.firstaxis.conditions import FAIL_STEP, alive_mask  # noqa: E402
from phot.firstaxis.devices import device_positions  # noqa: E402
from phot.firstaxis.score import Score  # noqa: E402
from phot.firstaxis.variants import change_rule  # noqa: E402
from phot.scene import load_scene  # noqa: E402

BYTES_NOTE = "SNM sends more bytes per step than CEN (10,704 against 7,128 at m = 32; section 5 of the record)."
WIFI_ROUND_MS = (17.5, 19.7)


def verdict_const(a, c):
    """A learned setting's per-seed values against a single value (CLS): a strict inequality on the whole range."""
    a = [v for v in a if v is not None]
    if len(a) < 5:
        return "too few seeds"
    if max(a) < c:
        return "lower"
    if min(a) > c:
        return "higher"
    return "no difference shown"


def score_run(est, ep, fail):
    s = Score()
    if fail:
        s.episode(ep.robot[FAIL_STEP:], ep.discs[:, FAIL_STEP:], ep.occupancy[FAIL_STEP:], est[FAIL_STEP:])
    else:
        s.episode(ep.robot, ep.discs, ep.occupancy, est)
    return s


def evaluate(setting, n, seed, tests, ctx, conditions):
    trial = RUN.chosen_trial(setting)
    name = RUN.job_name(setting, n, seed, trial)
    model = RUN.make_model(setting)
    model.load_state_dict(torch.load(RUN.CKPT / f"{name}.pt"))
    model.eval()
    cfg = RUN.SETTINGS[setting]
    kind = cfg.get("input")
    out = {}
    for cond in conditions:
        sc, cols, traffic, own = Score(), [], [], []
        for i_ep, ep in enumerate(tests[kind]):
            alive = alive_mask(len(ep.robot), int(cond[4:])) if cond.startswith("fail") else None
            loss = cond == "loss"
            own += own_bytes(setting, model, tests[None][i_ep], alive)
            if cfg["arch"] == "snm":
                est, c, t = E.run_snm(model, ep, ctx, alive=alive, loss=loss)
            else:
                changed = change_rule(tests[None][i_ep].readings)[1] if kind == "change" else None
                est, c, t = E.run_cen(model, ep, ctx, alive=alive, loss=loss, changed=changed)
            s = score_run(est, ep, cond.startswith("fail"))
            for k in ("errors", "delays"):
                getattr(sc, k).extend(getattr(s, k))
            for k in ("missed", "near", "never", "cells_wrong", "cells"):
                setattr(sc, k, getattr(sc, k) + getattr(s, k))
            cols += c
            traffic += t
        out[cond] = {**sc.summary(), "ops_total": float(np.mean([x["total"] for x in cols])),
                     "ops_central": float(np.mean([x["central"] for x in cols])),
                     "ops_largest_edge": float(np.mean([x["largest_edge"] for x in cols])),
                     "bytes_divided": float(np.mean(traffic)), "bytes_own": float(np.mean(own))}
    return out


def own_bytes(setting, model, ep_raw, alive):
    """Per step, the bytes the record's rule counts that never leave the gathering device (coordinator, 2027-01-02):
    its own raw message for CEN and CLS, its own summary up and correction down for SNM. 0 once it has failed."""
    Tn = len(ep_raw.robot)
    up = np.ones(Tn, dtype=bool) if alive is None else alive[:, E.GATHERER]
    cfg = RUN.SETTINGS[setting]
    if cfg["arch"] == "snm":
        per = np.full(Tn, 2 * T.HEADER + T.FLOAT * (model.s + model.c))
    elif cfg.get("input") == "change":
        per = T.HEADER + 6 + 3 * change_rule(ep_raw.readings)[1][:, E.GATHERER]
    elif cfg.get("input") == "zones16":
        per = np.full(Tn, T.raw_message(6, 16))
    else:
        per = np.full(Tn, T.raw_message(6, 64))
    return list(np.where(up, per, 0).astype(float))


def own_note(res, settings, cls_own):
    """Footnote: the byte figures without what never leaves the gathering device, and any statement of 'fewer bytes'
    that depends on the choice."""
    def pair(s):
        r = [res[f"{s}-n200-s{k}"]["nominal"] for k in RUN.SEEDS]
        d = float(np.mean([x["bytes_divided"] for x in r]))
        return d, d - float(np.mean([x["bytes_own"] for x in r]))
    fig = {s: pair(s) for s in settings}
    parts = [f"{s} {a:,.0f} → {b:,.0f}" for s, (a, b) in fig.items()]
    L = ["", "Note on bytes (coordinator, 2027-01-02). The figures above follow the design record's rule, fixed before "
         "training: they count the gathering device's own raw message (CEN, CLS) and its own summary and correction "
         "(SNM, 176 bytes) as if sent. Without the bytes that never leave the gathering device, by the same rule for "
         "every setting, divided bytes per step become: " + "; ".join(parts) +
         f"; CLS {cls_own[0]:,.0f} → {cls_own[1]:,.0f}. Gathered: 7,128 → 6,336 bytes plus the output."]
    flips = []
    base = "cen"
    for s, (a, b) in fig.items():
        if s == base:
            continue
        ca, cb = fig[base]
        if (a < ca) != (b < cb) or (a > ca) != (b > cb):
            flips.append(f"{s} sends {'fewer' if a < ca else 'more'} bytes than CEN by the record's rule "
                         f"({a:,.0f} against {ca:,.0f}) but {'fewer' if b < cb else 'more'} without the gathering "
                         f"device's own bytes ({b:,.0f} against {cb:,.0f})")
    L.append("Statements that depend on this choice: " + ("; ".join(flips) + "." if flips else
             "none (every setting compares with CEN the same way under both counts).") + "\n")
    return L


def memory(setting):
    cfg = RUN.SETTINGS[setting]
    model = RUN.make_model(setting)
    feat = model.sensor[0].in_features if cfg["arch"] == "snm" else model.embed.in_features
    params = sum(p.numel() for p in model.parameters())
    if cfg["arch"] == "snm":
        pg = sum(p.numel() for p in model.glob.parameters())
        small = params - pg
        # the largest device: most cells of the robot's grid (up to all 625 in one region) and most neighbours (5)
        dev = O.snm_memory(feat, model.h, model.m, model.s, model.c, small, pg, M.CELLS, 5, False)
        gat = O.snm_memory(feat, model.h, model.m, model.s, model.c, small, pg, M.CELLS, 5, True)
        return {"unique_params": small + pg, "deployed_params": 9 * small + pg, "largest_edge_bytes": dev,
                "central_bytes": gat}
    return {"unique_params": params, "deployed_params": params, "largest_edge_bytes": 0,
            "central_bytes": O.cen_memory(feat, model.d, model.heads, model.ff, params, 54, M.CELLS)}


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "firstaxis-results.md"))
    a = ap.parse_args()
    torch.set_num_threads(RUN.TR.THREADS)
    sc = load_scene(ROOT / "third_party" / "dyne" / "crates" / "dyne-sim2d" / "scenes" / "room6.txt")
    pos = device_positions(sc)
    ctx = E.Context(sc, pos, [(s.x, s.y, s.yaw) for s in sc.sensors])
    tests = {k: RUN.episodes("test", None, k) for k in (None, "change", "zones16")}
    main3 = ["snm32", "cen", "ceneq"]
    conds_full = ["nominal", "loss"] + [f"fail{k}" for k in range(9)]
    res = {}
    for setting in RUN.SETTINGS:
        for n in RUN.SIZES:
            for seed in RUN.SEEDS:
                conds = conds_full if (setting in main3 and n == 200) else ["nominal"]
                res[f"{setting}-n{n}-s{seed}"] = evaluate(setting, n, seed, tests, ctx, conds)
                print(setting, n, seed, res[f"{setting}-n{n}-s{seed}"]["nominal"]["missed_share"], flush=True)
    cls = json.loads((ROOT / "docs" / "results" / "firstaxis-cls.json").read_text(encoding="utf-8"))
    mem = {s: memory(s) for s in RUN.SETTINGS}
    Path(a.out).with_suffix(".json").write_text(json.dumps({"runs": res, "memory": mem}, indent=1, sort_keys=True)
                                                + "\n", encoding="utf-8")

    def vals(setting, n, cond, key):
        return [res[f"{setting}-n{n}-s{s}"][cond][key] for s in RUN.SEEDS]

    def fmt(v):
        return rng([None if x != x else x for x in v])

    L = ["# First axis: results — Structure-Native Model, central transformer and classical method\n",
         "Generated by `scripts/firstaxis_results.py` with dyne `3e4dfb0`. Written by an AI assistant (Claude Code). "
         "Design record: `docs/design/2027-01-01-first-axis-structure-native-vs-central.md` (issue #119). 30 test "
         "episodes (seeds 0–9 on P1–P3), opened once, after all training. Ranges are min–max over the 5 training seeds "
         "(number of values). gal's rule: \"lower\"/\"higher\" only with at least 5 seeds each and ranges that do not "
         "overlap; otherwise \"no difference shown\", which is not evidence of sameness. CLS has no training seed: one "
         "value, judged by a strict inequality. " + BYTES_NOTE + "\n"]
    # main table
    L += ["## The three architectures at the equal-data point (200 episodes, no loss, no failure)\n",
          "| Architecture | Missed share | Error P95 (m) | Longest delay (steps) | Wrong cells (secondary) | Operations per "
          "step: total / central / largest edge device (millions) | Memory: central / largest edge device (kB) | "
          "Parameters: unique / deployed | Divided bytes per step | Network delay per step (Wi-Fi, measured round; "
          "ESP-NOW, estimated) |", "|---|---|---|---|---|---|---|---|---|---|"]
    delay = {"snm32": "70–79 ms; 164–217 ms", "cen": "17.5–19.7 ms; 66 ms", "ceneq": "17.5–19.7 ms; 66 ms"}
    label = {"snm32": "SNM (m = 32)", "cen": "CEN (d = 64, L = 4)", "ceneq": "CEN-eq (d = 24, L = 3)"}
    for s in main3:
        r = [res[f"{s}-n200-s{k}"]["nominal"] for k in RUN.SEEDS]
        L.append(f"| {label[s]} | {fmt([x['missed_share'] for x in r])} | {fmt([x['p95_m'] for x in r])} | "
                 f"{fmt([x['max_delay'] for x in r])} | {fmt([x['cells_wrong_share'] for x in r])} | "
                 f"{r[0]['ops_total'] / 1e6:.2f} / {r[0]['ops_central'] / 1e6:.2f} / {r[0]['ops_largest_edge'] / 1e6:.2f} | "
                 f"{mem[s]['central_bytes'] / 1e3:.0f} / {mem[s]['largest_edge_bytes'] / 1e3:.0f} | "
                 f"{mem[s]['unique_params']:,} / {mem[s]['deployed_params']:,} | {np.mean([x['bytes_divided'] for x in r]):,.0f} "
                 f"| {delay[s]} |")
    c = cls["nominal"]
    L.append(f"| CLS | {c['missed_share']:.3f} | {c['p95_m']:.3f} | {c['max_delay']} | {c['cells_wrong_share']:.4f} | "
             f"{c['ops_mean'] / 1e6:.2f} / {c['ops_mean'] / 1e6:.2f} / 0 | — | — | {7128 + c['output_bytes_mean']:,.0f} | "
             "17.5–19.7 ms; 66 ms |")
    L += ["", "Operations and bytes are means over the test steps; they do not depend on the training seed. Gathered "
          "traffic (the same computation on one device, computed): 7,128 bytes plus the output, for every architecture."]
    cls_pair = (7128 + c["output_bytes_mean"], 7128 - T.raw_message(6, 64) + c["output_bytes_mean"])
    L += own_note(res, main3, cls_pair)
    # hypotheses
    snm_p, cen_p, eq_p = (vals(s, 200, "nominal", "p95_m") for s in main3)
    snm_m, cen_m, eq_m = (vals(s, 200, "nominal", "missed_share") for s in main3)
    cen_n = {n: (vals("cen", n, "nominal", "p95_m"), vals("cen", n, "nominal", "missed_share")) for n in (25, 50)}

    def outcome(v, want):
        return "holds" if v == want else ("fails" if v in ("lower", "higher") else "not shown")

    L += ["## Hypotheses\n", "| Part | Comparison | Rule's reading | Outcome |", "|---|---|---|---|"]
    v = verdict(cen_p, snm_p)
    L.append(f"| N1 | CEN's P95 against SNM's, equal data | CEN {v} | {outcome(v, 'lower')} |")
    for n in (25, 50):
        v = verdict(cen_n[n][0], snm_p)
        L.append(f"| N1 | CEN at {n} episodes against SNM at 200 (the equal-computation point lies between CEN's 25 and "
                 f"50) | CEN {v} | {outcome(v, 'lower')} |")
    v = verdict(eq_p, snm_p)
    L.append(f"| N1 | CEN-eq's P95 against SNM's | CEN-eq {v} | {outcome(v, 'lower')} |")
    for nm, other in (("CEN", cen_m), ("CEN-eq", eq_m)):
        v = verdict(snm_m, other)
        L.append(f"| N2 | SNM's missed share against {nm}'s | {v} | "
                 f"{'holds (weak: no difference shown is not sameness)' if v == 'no difference shown' else 'fails'} |")
    for nm, s in (("CEN", "cen"), ("CEN-eq", "ceneq")):
        a_ops = res["snm32-n200-s0"]["nominal"]["ops_largest_edge"]
        b_ops = res[f"{s}-n200-s0"]["nominal"]["ops_central"]
        ok = a_ops < b_ops and mem["snm32"]["central_bytes"] < mem[s]["central_bytes"]
        L.append(f"| N3 | SNM's largest device against {nm}'s gathering device: operations "
                 f"{max(a_ops, res['snm32-n200-s0']['nominal']['ops_central']) / 1e6:.2f} M against {b_ops / 1e6:.2f} M, "
                 f"memory {mem['snm32']['central_bytes'] / 1e3:.0f} kB against {mem[s]['central_bytes'] / 1e3:.0f} kB | "
                 f"strict inequality | {'holds' if ok else 'fails'} |")
    sb = res["snm32-n200-s0"]["nominal"]["bytes_divided"]
    cb = res["cen-n200-s0"]["nominal"]["bytes_divided"]
    L.append(f"| N4 | SNM's divided bytes against CEN's: {sb:,.0f} against {cb:,.0f} | strict inequality | "
             f"{'holds' if sb > cb else 'fails'} (predicted before training) |")
    g = f"fail{E.GATHERER}"
    sg = vals("snm32", 200, g, "missed_share")
    for nm, s in (("CEN", "cen"), ("CEN-eq", "ceneq")):
        v = verdict(sg, vals(s, 200, g, "missed_share"))
        L.append(f"| N5 | With the gathering device failed, SNM's missed share against {nm}'s | SNM {v} | "
                 f"{outcome(v, 'lower')} |")
    v = verdict_const(sg, cls[g]["missed_share"])
    L.append(f"| N5 | … against CLS's ({cls[g]['missed_share']:.3f}) | SNM {v} | {outcome(v, 'lower')} |")
    # loss and failure table
    L += ["", "## Message loss and device failure (200 episodes; failure rows scored from the failure step on)\n",
          "| Condition | SNM missed | CEN missed | CEN-eq missed | CLS missed | SNM P95 | CEN P95 | CEN-eq P95 | CLS P95 |",
          "|---|---|---|---|---|---|---|---|---|"]
    for cond in conds_full:
        row = [cond if cond in ("nominal", "loss") else f"device {cond[4:]} fails" + (" (gathering)" if cond == g else "")]
        row += [fmt(vals(s, 200, cond, "missed_share")) for s in main3] + [f"{cls[cond]['missed_share']:.3f}"]
        row += [fmt(vals(s, 200, cond, "p95_m")) for s in main3]
        row += ["—" if cls[cond]["p95_m"] != cls[cond]["p95_m"] else f"{cls[cond]['p95_m']:.3f}"]
        L.append("| " + " | ".join(row) + " |")
    L.append("\nN6 (loss): the rise from the nominal row to the loss row is reported, with no prediction. " + BYTES_NOTE)
    # learning curves
    L += ["", "## Learning curves (test, no loss, no failure)\n",
          "| Setting | 25 episodes | 50 | 100 | 200 |", "|---|---|---|---|---|"]
    for s in RUN.SETTINGS:
        L.append(f"| {s}: missed share | " + " | ".join(fmt(vals(s, n, "nominal", "missed_share")) for n in (25, 50, 100, 200)) + " |")
        L.append(f"| {s}: P95 (m) | " + " | ".join(fmt(vals(s, n, "nominal", "p95_m")) for n in (25, 50, 100, 200)) + " |")
    # trade-off
    L += ["", "## Sending less: accuracy against bytes (200 episodes)\n",
          "| Setting | Divided bytes per step | Missed share | Error P95 (m) |", "|---|---|---|---|"]
    for s in ("snm32", "snm16", "snm8", "cen", "cenchg", "cen16"):
        r = [res[f"{s}-n200-s{k}"]["nominal"] for k in RUN.SEEDS]
        L.append(f"| {s} | {np.mean([x['bytes_divided'] for x in r]):,.0f} | {fmt([x['missed_share'] for x in r])} | "
                 f"{fmt([x['p95_m'] for x in r])} |")
    L += own_note(res, ("snm32", "snm16", "snm8", "cen", "cenchg", "cen16"), cls_pair)
    # limits: flat learning curves?
    flat = []
    for f in sorted(RUN.RUNS.glob("*-n200-*.json")):
        r = json.loads(f.read_text(encoding="utf-8"))
        h = r["loss_by_epoch"]
        if len(h) >= 10 and (h[-6] - h[-1]) / max(h[-6], 1e-9) > 0.02:
            flat.append(r["job"])
    L += ["", "## Limits\n",
          f"- Training loss still falling by more than 2 % over the last 5 of 30 passes: {len(flat)} of the runs at 200 "
          "episodes" + (f" ({', '.join(flat)})" if flat else "") + ". No run was given more passes.",
          "- One room, 2D, simulation only; the robot's position is known; one size per setting.",
          "- The link models for the delay are stated, not measured for these models.", ""]
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
