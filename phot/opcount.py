"""Operation counts of phot's moving-obstacle estimator: counters inside the code, and closed-form formulas.

One operation is one floating-point add, subtract, multiply, divide, negation, comparison (including min, max and
the clipping and rounding of a grid index), square root, sine or cosine, each counted as 1. This is a stated
convention, not a cycle count: a sine costs more than an add on any processor. Integer bookkeeping (labels, track
hit and miss counters, list handling) and memory reads are not counted. A 2 x 2 linear solve counts as 11 (Cramer's
rule: determinant 3, two numerators 3 each, two divisions).

The counters add, at each line of the estimator, the operations that line performs on the arrays it actually has.
The formulas give the same counts from the sizes of the step alone (zones, valid readings, candidates, cluster
sizes, fit iterations, tracks and detections). A test checks that the two agree exactly, so a change to the
estimator that is not reflected in the formulas fails.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass, field

STAGES = ("points", "free", "clusters", "fit", "track")
SOLVE2 = 11


@dataclass
class Ops:
    """Per-stage operation counters for one step, and the sizes the formulas need."""

    count: dict = field(default_factory=lambda: dict.fromkeys(STAGES, 0))
    per_unit: dict = field(default_factory=dict)  # stage "points": operations per sensor (frame index)
    zones: int = 0
    valid: int = 0  # readings that became points
    near_robot_checked: int = 0  # points checked against the robot's own position
    map_checked: int = 0  # points checked against the shape map
    candidates: int = 0  # points in free space, clustered
    starts: list = field(default_factory=list)  # (cluster size, start moved away from the sensors)
    fits: list = field(default_factory=list)  # (points, iterations run, stopped early at the determinant test)
    tracks_before: int = 0
    associations: list = field(default_factory=list)  # (unused detections when the track looked, matched)

    def add(self, stage: str, n, unit=None) -> None:
        n = int(n)
        self.count[stage] += n
        if unit is not None:
            self.per_unit[unit] = self.per_unit.get(unit, 0) + n

    def total(self) -> int:
        return sum(self.count.values())


def fit_iteration(m: int, stopped: bool) -> int:
    """One Gauss-Newton iteration on m points (see obstacles.fit_circle)."""
    common = 2 * m + 2 * m + m + m + m + m + 4 * m + 4 * (2 * m - 1) + 3 + 2  # up to the determinant check
    if stopped:
        return common
    return common + 2 * (2 * m - 1) + SOLVE2 + 2


def formula(o: Ops) -> dict:
    """Closed-form operation counts per stage from the sizes recorded in `o`."""
    fit = sum(2 * m + 2 * m + 2 + 4 + 1 + (6 if moved else 0) for m, moved in o.starts)
    for m, iters, stopped in o.fits:
        fit += sum(fit_iteration(m, stopped and i == iters - 1) for i in range(iters))
    return {
        "points": o.zones + 7 * o.valid,
        "free": 7 * o.near_robot_checked + 11 * o.map_checked,
        "clusters": 6 * o.candidates ** 2,
        "fit": fit,
        "track": 4 * o.tracks_before + sum(7 * f + 11 * int(hit) for f, hit in o.associations),
    }
