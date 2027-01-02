"""First axis: the full training runs, in the coordinator's order, resumable (issue #119).

Written by an AI assistant (Claude Code). Design record: docs/design/2027-01-01-first-axis-structure-native-vs-central.md.
Usage: python scripts/firstaxis_run.py [--only JOB] [--dry-run]
Needs scripts/firstaxis_data.py (target/firstaxis/data). Each job writes docs/results/firstaxis-runs/<job>.json (small:
validation scores, losses, time) and keeps its weights in target/firstaxis/ckpt/<job>.pt (not committed). A job whose
JSON exists is skipped, so the script can be started again after a stop. The test episodes are not opened here.

Fixed before the first result (2027-01-01):
- Trials, the same four for every setting: learning rate 1e-3 or 3e-4, weight decay 0 or 1e-4; 30 passes each, at 200
  episodes, training seed 0. The choice: lowest missed share on the 40 validation episodes, then lower 95th-percentile
  error. The checkpoint is always the one after the 30th pass (no early stopping). The trial with the chosen values is
  the seed-0 run at 200 episodes (the same deterministic run, not repeated).
- Order: trials of SNM m=32, CEN and CEN-eq; those three at 200 episodes for seeds 1-4; then 25, 50 and 100 episodes for
  seeds 0-4; then the other settings (SNM m=16 and m=8, CEN with the change rule, CEN with 16 zones) in the same order.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import numpy as np  # noqa: E402
import torch  # noqa: E402

from phot.firstaxis import models as M  # noqa: E402
from phot.firstaxis import train as TR  # noqa: E402
from phot.firstaxis.data import load  # noqa: E402
from phot.firstaxis.devices import device_positions, split  # noqa: E402
from phot.firstaxis.score import Score  # noqa: E402
from phot.firstaxis.variants import change_rule, min_valid_groups  # noqa: E402
from phot.scene import load_scene  # noqa: E402

DATA = ROOT / "target" / "firstaxis" / "data"
CKPT = ROOT / "target" / "firstaxis" / "ckpt"
RUNS = ROOT / "docs" / "results" / "firstaxis-runs"
EPOCHS = 30
TRIALS = [(1e-3, 0.0), (1e-3, 1e-4), (3e-4, 0.0), (3e-4, 1e-4)]
SEEDS = [0, 1, 2, 3, 4]
SIZES = [200, 25, 50, 100]

SETTINGS = {
    "snm32": {"arch": "snm", "kw": {"m": 32}},
    "cen": {"arch": "cen", "kw": {"d": 64, "layers": 4, "heads": 4, "ff": 128}},
    "ceneq": {"arch": "cen", "kw": {"d": 24, "layers": 3, "heads": 4, "ff": 48}},
    "snm16": {"arch": "snm", "kw": {"m": 16}},
    "snm8": {"arch": "snm", "kw": {"m": 8}},
    "cenchg": {"arch": "cen", "kw": {"d": 64, "layers": 4, "heads": 4, "ff": 128}, "input": "change"},
    "cen16": {"arch": "cen", "kw": {"d": 64, "layers": 4, "heads": 4, "ff": 128}, "input": "zones16"},
}
FIRST = ["snm32", "cen", "ceneq"]
REST = ["snm16", "snm8", "cenchg", "cen16"]


def transform(ep, kind):
    if kind == "change":
        ep.readings, _ = change_rule(ep.readings)
    elif kind == "zones16":
        ep.readings = min_valid_groups(ep.readings)
        ep.expected = min_valid_groups(ep.expected)
    return ep


def episodes(split_name, n=None, kind=None):
    files = sorted((DATA / split_name).glob("*.npz"))
    files = files if n is None else files[:n]
    return [transform(load(f), kind) for f in files]


def make_model(setting):
    cfg = SETTINGS[setting]
    zones = 16 if cfg.get("input") == "zones16" else 64
    feat = M.feat_size(zones)
    return (M.SNM(feat=feat, **cfg["kw"]) if cfg["arch"] == "snm" else M.CEN(feat=feat, **cfg["kw"]))


def job_name(setting, n, seed, trial):
    return f"{setting}-n{n:03d}-s{seed}-t{trial}"


def chosen_trial(setting):
    scores = []
    for t in range(len(TRIALS)):
        f = RUNS / f"{job_name(setting, 200, 0, t)}.json"
        if not f.exists():
            return None
        r = json.loads(f.read_text(encoding="utf-8"))["val"]
        p95 = r["p95_m"] if r["p95_m"] == r["p95_m"] else 1e9
        scores.append((r["missed_share"], p95, t))
    return min(scores)[2]


def plan():
    jobs = []
    for group in (FIRST, REST):
        for s in group:
            jobs += [("trial", s, 200, 0, t) for t in range(len(TRIALS))]
        for s_ in SEEDS[1:]:
            for s in group:
                jobs.append(("seed", s, 200, s_, None))
        for n in SIZES[1:]:
            for s_ in SEEDS:
                for s in group:
                    jobs.append(("seed", s, n, s_, None))
    return jobs


def run_job(kind, setting, n, seed, trial, ctx, log):
    if trial is None:
        trial = chosen_trial(setting)
        if trial is None:
            raise SystemExit(f"{setting}: trials not finished")
    name = job_name(setting, n, seed, trial)
    out = RUNS / f"{name}.json"
    if out.exists():
        return False
    cfg = SETTINGS[setting]
    lr, wd = TRIALS[trial]
    tr = episodes("train", n, cfg.get("input"))
    st = TR.gather_steps_from(tr)
    TR.set_deterministic(seed)
    model = make_model(setting)
    params = sum(p.numel() for p in model.parameters())
    hist, secs, seen = TR.train(cfg["arch"], model, st, ctx["poses"], ctx["split"], ctx["pos"], seed=seed,
                                epochs=EPOCHS, lr=lr, weight_decay=wd, log=log)
    CKPT.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), CKPT / f"{name}.pt")
    sc = Score()
    for ep in ctx["val"][cfg.get("input")]:
        sc.episode(ep.robot, ep.discs, ep.occupancy,
                   TR.predict_episode(model, cfg["arch"], ep, ctx["poses"], ctx["split"], ctx["pos"]))
    rec = {"job": name, "setting": setting, "arch": cfg["arch"], "kw": cfg["kw"], "input": cfg.get("input", "raw"),
           "episodes": n, "seed": seed, "trial": trial, "lr": lr, "weight_decay": wd, "epochs": EPOCHS,
           "parameters": params, "steps_seen": seen, "train_seconds": round(secs, 1),
           "loss_by_epoch": [round(v, 5) for v in hist], "val": sc.summary(), "torch": torch.__version__,
           "threads": TR.THREADS}
    RUNS.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(rec, indent=1, sort_keys=True) + "\n", encoding="utf-8")
    log(f"done {name}: val {rec['val']}, {secs:.0f} s")
    return True


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    jobs = plan()
    if a.dry_run:
        for j in jobs:
            print(j)
        print(len(jobs), "jobs")
        return 0
    sc = load_scene(ROOT / "third_party" / "dyne" / "crates" / "dyne-sim2d" / "scenes" / "room6.txt")
    pos = device_positions(sc)
    ctx = {"poses": [(s.x, s.y, s.yaw) for s in sc.sensors], "pos": pos, "split": split(pos, sc.room),
           "val": {k: episodes("val", None, k) for k in (None, "change", "zones16")}}
    logf = RUNS / "log.txt"
    RUNS.mkdir(parents=True, exist_ok=True)

    def log(msg):
        line = f"{time.strftime('%Y-%m-%dT%H:%M:%S', time.gmtime())}Z {msg}"
        print(line, flush=True)
        with logf.open("a", encoding="utf-8") as f:
            f.write(line + "\n")

    for j in jobs:
        run_job(*j, ctx, log)
    log("all jobs done")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
