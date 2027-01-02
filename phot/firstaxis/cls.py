"""CLS: phot's obstacle estimator on all devices' readings, on the gathering device (design record, section 3.3).

The same steps as set-up S2 (`scripts/run_s2.py`): points from the readings, the robot's own disc dropped (its
position is known), candidates where Dyne's map says free, clusters, circle fits, tracking. The only difference is the
input format: the readings arrive as the sensor's 16-bit millimetres (0 = no target), the same input SNM and CEN get.
Parameters are those fixed before the first comparison (`ObstacleParams()`).

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np

from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points
from phot.opcount import Ops, formula
from phot.scenarios import STEP_S

ROBOT_MARGIN = 0.05  # as run_s2.py: points within robot radius + 5 cm are the robot itself


def frames_from_mm(readings_mm: np.ndarray) -> list[np.ndarray]:
    r = readings_mm.astype(np.float64) / 1000.0
    r[readings_mm == 0] = np.nan
    return list(r)


GATHERING_DEVICE = 5  # the device nearest the room's centre (1.8, 1.35); a level-0 choice (S2 named none)


def run(ep, dmap, model, poses, robot_radius: float, params: ObstacleParams | None = None, alive=None,
        delivered=None, gatherer: int = GATHERING_DEVICE):
    """Per step: the reported track centres (k, 2) and the operation count.

    `alive` (T, devices) bool: a failed device's sensors give nothing; if the gathering device has failed, nothing
    is computed and nothing is reported (no take-over). `delivered` (T, devices) bool: a device's message to the
    gathering device is lost where False, and the gathering device keeps that device's last frames received (none
    before the first). None = all alive, all delivered."""
    params = ObstacleParams() if params is None else params
    tracker = Tracker(params)
    est, ops_per_step = [], []
    last = [np.full(model.zones, np.nan) for _ in poses]
    for k in range(len(ep.robot)):
        if alive is not None and not alive[k, gatherer]:
            est.append(np.zeros((0, 2)))
            ops_per_step.append(0)
            continue
        frames = frames_from_mm(ep.readings[k])
        if delivered is not None:
            for i in range(len(poses)):
                dev = i // 6
                if dev != gatherer and not delivered[k, dev]:
                    frames[i] = last[i]
                else:
                    last[i] = frames[i]
        use_poses = poses
        if alive is not None:
            keep = [i for i in range(len(poses)) if alive[k, i // 6]]
            frames = [frames[i] for i in keep]
            use_poses = [poses[i] for i in keep]
        ops = Ops()
        pts, src = readings_to_points(frames, use_poses, model, ops)
        pts, src = drop_near(pts, src, ep.robot[k], robot_radius + ROBOT_MARGIN, ops)
        det = detect(pts, src, dmap.free_distance, params, ops)
        tracks = tracker.step(det, STEP_S, ops)
        if formula(ops) != ops.count:
            raise SystemExit(f"operation counters and formulas disagree at step {k}")
        ops_per_step.append(ops.total())
        est.append(np.array([t[:2] for t in tracks]).reshape(-1, 2) if tracks else np.zeros((0, 2)))
    return est, ops_per_step
