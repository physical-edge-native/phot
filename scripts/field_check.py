"""Field estimate of set-up S2 against the ground truth, over the room's free floor.

S2's field estimate is Dyne's heat model nudged to the tutorial's 12 thermometers (run by scripts/dyne_room.sh at the
pinned dyne commit). Reports the absolute error at every spawn point of the room: median, 95th percentile, maximum,
and the share within the usable bound of 1.0 C (design record, decision M2). The errors are reported as they are.
Written by an AI assistant (Claude Code).

Usage: python scripts/field_check.py [DYNE_ROOM_DIR]   (default target/dyne-room)
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from phot.field import abs_error, read_dyne_field, truth_field  # noqa: E402
from phot.room import load_spawn_points  # noqa: E402

BOUND_C = 1.0


def main() -> int:
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "target" / "dyne-room"
    scene = ROOT / "third_party/dyne/crates/dyne-sim2d/scenes/room6.txt"
    est = read_dyne_field(out / "tutorial" / "temperature.vti")
    tru = truth_field(scene)
    pts = load_spawn_points(out / "tutorial" / "room_mujoco_spawn.json")
    err = abs_error(est, tru, pts)
    within = float(np.mean(err <= BOUND_C))
    print(f"S2 field (12 thermometers, Dyne's heat model at the pin) against the tutorial's ground truth, "
          f"{len(pts)} free-floor points: median {np.median(err):.3f} C, P95 {np.percentile(err, 95):.3f} C, "
          f"max {err.max():.3f} C; within {BOUND_C} C: {100 * within:.1f} %")
    print("field-check DONE (a measurement, not a pass condition)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
