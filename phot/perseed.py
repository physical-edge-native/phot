"""Per-seed statistics of a run, for comparisons under gal's rule ("differ" = per-seed ranges that do not overlap).

Each statistic is the one the tables report, computed over one seed's run: P95 obstacle error, missed share, max delay,
discs never within 10 cm, mean blind share, mean bytes and mean operations per step. Written by an AI assistant
(Claude Code).
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np


def stats(rec: dict, ops_key: str | None = None, bytes_key: str | None = None) -> dict:
    out = {
        "obst_p95": float(np.percentile(rec["obst_err"], 95)) if rec["obst_err"] else None,
        "missed": rec["missed"] / rec["near_disc_steps"] if rec["near_disc_steps"] else None,
        "delay_max": max(rec["delays"]) if rec["delays"] else None,
        "never": rec["never"],
        "blind_mean": float(np.mean(rec["blind"])),
    }
    if bytes_key:
        out["bytes_mean"] = float(np.mean(rec[bytes_key]))
    if ops_key:
        vals = [v[0] if isinstance(v, tuple) else v for v in rec[ops_key]]
        out["ops_mean"] = float(np.mean(vals))
    return out


def dump(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(rows, indent=1, sort_keys=True), encoding="utf-8")
