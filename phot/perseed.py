"""Per-seed statistics of a run, for comparisons under gal's rule ("differ" = per-seed ranges that do not overlap).

Each statistic is the one the tables report, computed over one seed's run: P95 obstacle error, missed share, max delay,
discs never within 10 cm, mean blind share, mean bytes and mean operations per step. Means use math.fsum (exactly
rounded), so they do not depend on the order in which a machine's NumPy adds; NumPy's vectorised sums differ in the
last bits between processors, which changed a rounded digit of the comparison table. Written by an AI assistant
(Claude Code).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np


def _mean(values) -> float:
    values = [float(v) for v in values]
    return math.fsum(values) / len(values)


def stats(rec: dict, ops_key: str | None = None, bytes_key: str | None = None) -> dict:
    out = {
        "obst_p95": float(np.percentile(rec["obst_err"], 95)) if rec["obst_err"] else None,
        "missed": rec["missed"] / rec["near_disc_steps"] if rec["near_disc_steps"] else None,
        "delay_max": max(rec["delays"]) if rec["delays"] else None,
        "never": rec["never"],
        "blind_mean": _mean(rec["blind"]),
    }
    if bytes_key:
        out["bytes_mean"] = _mean(rec[bytes_key])
    if ops_key:
        vals = [v[0] if isinstance(v, tuple) else v for v in rec[ops_key]]
        out["ops_mean"] = _mean(vals)
    return out


def dump(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(rows, indent=1, sort_keys=True), encoding="utf-8")
