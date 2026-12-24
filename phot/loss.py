"""Message-loss draws for the links to the robot (issues #95 and #98). Written by an AI assistant (Claude Code).

`two_state_lost` draws a two-state (Gilbert-Elliott, simplest form) chain: in the good state every message arrives,
in the bad state every message is lost; good -> bad with probability q, bad -> good with probability r, once per step.
Mean burst length 1/r, average loss p = q / (q + r). The first state is drawn from the stationary distribution.
"""

from __future__ import annotations

import numpy as np


def two_state_lost(rng: np.random.Generator, n: int, p: float, burst: float) -> np.ndarray:
    """Boolean array of n steps, True = lost. p: average loss; burst: mean burst length in steps (>= 1)."""
    if p <= 0.0:
        return np.zeros(n, dtype=bool)
    r = 1.0 / burst
    q = p * r / (1.0 - p)
    if not (0.0 < q <= 1.0 and 0.0 < r <= 1.0):
        raise ValueError(f"no chain for p={p}, burst={burst}")
    u = rng.random(n + 1)
    lost = np.empty(n, dtype=bool)
    bad = bool(u[0] < p)
    for k in range(n):
        lost[k] = bad
        bad = bool(u[k + 1] >= r) if bad else bool(u[k + 1] < q)
    return lost


def burst_stats(lost: np.ndarray) -> tuple[float, float | None]:
    """Achieved loss share and mean length of runs of consecutive losses (None if nothing was lost)."""
    lost = np.asarray(lost, dtype=bool)
    if not lost.any():
        return 0.0, None
    starts = int(lost[0]) + int(np.count_nonzero(lost[1:] & ~lost[:-1]))
    return float(lost.mean()), float(np.count_nonzero(lost)) / starts


def pooled_burst_stats(arrays) -> tuple[float, float | None]:
    """Like burst_stats over several separate arrays, counting runs within each array so that a run at the end of one
    and a run at the start of the next stay two runs (issue #105)."""
    arrays = [np.asarray(a, dtype=bool) for a in arrays]
    lost = sum(int(np.count_nonzero(a)) for a in arrays)
    total = sum(a.size for a in arrays)
    if lost == 0:
        return 0.0, None
    starts = sum(int(a[0]) + int(np.count_nonzero(a[1:] & ~a[:-1])) for a in arrays if a.size)
    return lost / total, lost / starts


def fixed_lost(rng: np.random.Generator, n: int, k: int, burst: float) -> np.ndarray:
    """Boolean array of n steps with exactly k lost (True), in bursts of geometric length with mean `burst` (the last
    cut so the total is k), placed at random distinct gaps among the n - k delivered steps so no two bursts touch
    (issue #105)."""
    if k <= 0:
        return np.zeros(n, dtype=bool)
    lengths = []
    while sum(lengths) < k:
        lengths.append(int(rng.geometric(1.0 / burst)))
    lengths[-1] -= sum(lengths) - k
    gaps = n - k + 1
    if len(lengths) > gaps:
        raise ValueError(f"{len(lengths)} bursts do not fit in {gaps} gaps")
    slots = np.sort(rng.choice(gaps, size=len(lengths), replace=False))
    lost = np.zeros(n, dtype=bool)
    before = 0  # lost steps placed so far
    for slot, ln in zip(slots, lengths):
        start = int(slot) + before  # slot = number of delivered steps before this burst
        lost[start:start + ln] = True
        before += ln
    return lost
