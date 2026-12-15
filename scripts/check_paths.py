"""Check the robot's fixed paths: clearance from walls and furniture, and from every device, at every 5 mm.

Written by an AI assistant (Claude Code). Usage: python scripts/check_paths.py [scenarios/paths.json]
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from phot.collision import path_samples  # noqa: E402
from phot.paths import load_paths, positions  # noqa: E402
from phot.scene import load_scene  # noqa: E402


def main() -> int:
    cfg = load_paths(sys.argv[1] if len(sys.argv) > 1 else ROOT / "scenarios" / "paths.json")
    sc = load_scene(ROOT / cfg["room"])
    ok = True
    for name, poly in cfg["paths"].items():
        pts = np.vstack([path_samples(poly[i], poly[i + 1], 0.005) for i in range(len(poly) - 1)])
        wall = float(sc.static_signed_distance(pts).min())
        dev = float(np.sqrt(np.sum((pts[:, None, :] - cfg["devices"][None]) ** 2, axis=2)).min())
        steps = len(positions(poly, cfg["speed_m_per_s"], cfg["step_s"]))
        length = float(np.sum(np.sqrt(np.sum(np.diff(poly, axis=0) ** 2, axis=1))))
        good = wall >= cfg["clearance_walls_m"] - 1e-9 and dev >= cfg["clearance_devices_m"] - 1e-9
        ok &= good
        print(f"{name}: {length:.2f} m, {steps} steps; clearance to walls and furniture {wall:.3f} m "
              f"(need {cfg['clearance_walls_m']}), to devices {dev:.3f} m (need {cfg['clearance_devices_m']}) "
              f"{'OK' if good else 'FAIL'}")
    print("paths PASS" if ok else "paths FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
