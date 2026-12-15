"""Multi-zone range sensors, as modelled in Dyne's simulator, fixed in the space or carried by the robot.

A sensor has `zones` zones spread over a field of view `fov`; zone c points at the sensor's yaw plus Dyne's
`zone_angle_offset(c, zones, fov) = fov * ((zones - 1) / 2 - c) / zones` (dyne-wire). A zone returns the Euclidean
distance to the first surface plus Gaussian noise (floored at 1 mm), or "no target" (NaN here) beyond `max_range`.
The noise uses NumPy's generator; it is not bit-identical to Dyne's own frames.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from phot.scene import Scene


@dataclass(frozen=True)
class SensorModel:
    zones: int = 64
    fov: float = np.radians(60.0)
    max_range: float = 4.0
    noise_m: float = 0.002


def zone_offsets(model: SensorModel) -> np.ndarray:
    c = np.arange(model.zones, dtype=np.float64)
    return model.fov * (((model.zones - 1) * 0.5) - c) / model.zones


def read(scene: Scene, model: SensorModel, x: float, y: float, yaw: float, rng: np.random.Generator | None):
    """One frame of one sensor at (x, y) facing `yaw`: distances (zones,), NaN where there is no target.

    With rng None the readings are exact (no noise). Two normal draws are always consumed per zone, hit or not,
    so that the noise of later zones does not depend on earlier hits (as in Dyne).
    """
    out = np.full(model.zones, np.nan)
    noise = rng.standard_normal(model.zones) if rng is not None else np.zeros(model.zones)
    for c, off in enumerate(zone_offsets(model)):
        th = yaw + off
        t = scene.raycast(x, y, np.cos(th), np.sin(th))
        if t is not None and t <= model.max_range:
            out[c] = max(t + model.noise_m * noise[c], 1e-3)
    return out


def read_many(scene: Scene, model: SensorModel, poses, rng: np.random.Generator | None) -> list[np.ndarray]:
    """Frames of several sensors at once (list of (zones,) arrays). Same values as calling `read` for each pose in
    order with the same generator: the noise is drawn as one (sensors, zones) block, row by row."""
    poses = list(poses)
    offs = zone_offsets(model)
    th = np.array([[yaw + o for o in offs] for (_, _, yaw) in poses]).ravel()
    org = np.repeat(np.array([(x, y) for (x, y, _) in poses], dtype=np.float64), model.zones, axis=0)
    t = scene.raycast_many(org, np.column_stack([np.cos(th), np.sin(th)]))
    noise = (rng.standard_normal(len(poses) * model.zones) if rng is not None else np.zeros(len(t)))
    hit = ~np.isnan(t) & (t <= model.max_range)
    out = np.where(hit, np.maximum(t + model.noise_m * noise, 1e-3), np.nan)
    return [out[i * model.zones:(i + 1) * model.zones] for i in range(len(poses))]


def robot_sensor_poses(x: float, y: float, heading: float, count: int = 6):
    """Sensors carried by the robot: `count` sensors at its centre, evenly spaced in yaw from its heading."""
    return [(x, y, heading + 2.0 * np.pi * k / count) for k in range(count)]
