"""Episodes for the first-axis comparison (design record, section 2): the same readings, map and labels for all three.

An episode is one robot path (P1, P2 or P3) in the discs scenario with one seed:
- `readings`: (T, 54, 64) uint16, millimetres, 0 = no target: each sensor's frame in the sensor's own 16-bit format;
- `expected`: (54, 64) uint16, the distance each zone would read in the room without discs, cast on the static map that
  CLS uses (Dyne's map of the room, `target/dyne-room/tutorial/shape.vti`); 0 = no surface within range;
- `robot`: (T, 2) the robot's positions (known to every architecture);
- `discs`: (D, T, 2) the discs' centres;
- `occupancy`: (T, 21, 21) bool, the cells of a 0.1 m grid centred on the robot (1.0 m each way) that lie inside a disc.

Seeds 0-9 are the first comparison's test episodes, with its disc counts and noise (generator 10 000 + seed) so that CLS
can be checked against `s2-first-table.md`. Training and validation seeds (1000 and up) use the same generator; their
disc count alternates 1, 2 (even seed 1, odd seed 2), the same proportion as the test seeds; their path is
P1, P2, P3 in turn (seed mod 3). A seed for which the disc generator finds no valid waypoint (it gives up after 10 000
tries) is skipped: training takes the first 200 seeds of 1000-1999 that work, validation the first 40 of 2000-2099.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np

from phot.paths import load_paths, positions
from phot.scenarios import disc_trajectories, load_obstacles
from phot.scene import load_scene
from phot.sensors import SensorModel, read_many, zone_offsets

ROOT = Path(__file__).resolve().parent.parent.parent
PATHS = ("P1", "P2", "P3")
OCC_HALF = 10  # cells each way: 21 x 21 cells of 0.1 m, centred on the robot
OCC_STEP = 0.1
MAX_ADVANCE = 0.1  # metres: the longest step of the sphere tracing
TEST_SEEDS = tuple(range(10))
TRAIN_POOL = range(1000, 2000)  # training: the first N_TRAIN seeds of the pool whose discs can be placed
VAL_POOL = range(2000, 2100)  # validation: the first N_VAL of this pool
N_TRAIN = 200
N_VAL = 40


@dataclass
class Episode:
    seed: int
    path: str
    readings: np.ndarray
    expected: np.ndarray
    robot: np.ndarray
    discs: np.ndarray
    occupancy: np.ndarray


def to_mm(frame: np.ndarray) -> np.ndarray:
    """Metres (NaN = no target) to the sensor's 16-bit millimetres (0 = no target)."""
    mm = np.where(np.isnan(frame), 0.0, np.rint(frame * 1000.0))
    return np.clip(mm, 0, 65535).astype(np.uint16)


def expected_distances(dmap, poses, model: SensorModel, tol: float | None = None) -> np.ndarray:
    """(sensors, zones) uint16 mm: sphere tracing along each zone's ray on Dyne's map (unobserved = solid, as the map's
    export rule), up to the sensor's range; 0 where nothing is hit within range. A step is at most MAX_ADVANCE, since
    the map marks points far from any surface as unset (1e30)."""
    tol = dmap.step * 0.5 if tol is None else tol
    offs = zone_offsets(model)
    out = np.zeros((len(poses), model.zones), dtype=np.uint16)
    for i, (x, y, yaw) in enumerate(poses):
        th = yaw + offs
        dx, dy = np.cos(th), np.sin(th)
        t = np.full(model.zones, tol)
        hit = np.zeros(model.zones, dtype=bool)
        live = np.ones(model.zones, dtype=bool)
        for _ in range(4000):
            if not live.any():
                break
            p = np.column_stack([x + t[live] * dx[live], y + t[live] * dy[live]])
            d = dmap.free_distance(p)
            idx = np.flatnonzero(live)
            h = d <= tol
            hit[idx[h]] = True
            live[idx[h]] = False
            adv = idx[~h]
            t[adv] += np.clip(d[~h], tol, MAX_ADVANCE)  # phi is 1e30 (unset) far from surfaces: never jump past it
            gone = t > model.max_range
            live &= ~gone
        out[i] = np.where(hit & (t <= model.max_range), np.rint(t * 1000.0), 0).astype(np.uint16)
    return out


def _disc_count(seed: int, cfgo: dict) -> int:
    by = cfgo["discs"]["count_by_seed"]
    return int(by[str(seed)]) if str(seed) in by else (1 if seed % 2 == 0 else 2)


def occupancy(robot: np.ndarray, discs: np.ndarray, radius: float) -> np.ndarray:
    """(T, 21, 21): cells of the robot-centred grid whose centre lies inside a disc."""
    off = OCC_STEP * np.arange(-OCC_HALF, OCC_HALF + 1)
    T = len(robot)
    cx = robot[:, 0][:, None, None] + off[None, None, :]
    cy = robot[:, 1][:, None, None] + off[None, :, None]
    occ = np.zeros((T, len(off), len(off)), dtype=bool)
    for d in discs:
        occ |= (cx - d[:, 0][:, None, None]) ** 2 + (cy - d[:, 1][:, None, None]) ** 2 <= radius ** 2
    return occ


class Generator:
    """Builds episodes from the room, paths and obstacle configs of the first comparison."""

    def __init__(self, dmap=None):
        self.cfgp = load_paths(ROOT / "scenarios" / "paths.json")
        self.cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
        self.scene = load_scene(ROOT / self.cfgp["room"])
        self.model = SensorModel()
        self.poses = [(s.x, s.y, s.yaw) for s in self.scene.sensors]
        if dmap is None:
            from phot.dynemap import DyneMap

            dmap = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
        self.dmap = dmap
        self.expected = expected_distances(dmap, self.poses, self.model)

    def path_for(self, seed: int) -> str:
        return PATHS[seed % 3]

    def episode(self, seed: int, path: str | None = None) -> Episode:
        path = self.path_for(seed) if path is None else path
        cfgo = dict(self.cfgo)
        cfgo["discs"] = dict(cfgo["discs"])
        cfgo["discs"]["count_by_seed"] = {str(seed): _disc_count(seed, self.cfgo)}
        robot = positions(self.cfgp["paths"][path], self.cfgp["speed_m_per_s"], self.cfgp["step_s"])
        T = len(robot)
        tr = disc_trajectories(self.scene, self.cfgp["devices"], cfgo, seed)
        discs = np.array([np.vstack([t, np.repeat(t[-1:], max(0, T - len(t)), axis=0)])[:T] for t in tr])
        radius = float(self.cfgo["discs"]["radius_m"])
        rng = np.random.default_rng(10_000 + seed)  # as run_s2.py
        rr = float(self.cfgp["robot_radius_m"])
        readings = np.zeros((T, len(self.poses), self.model.zones), dtype=np.uint16)
        for k in range(T):
            circles = [(d[k][0], d[k][1], radius) for d in discs] + [(robot[k][0], robot[k][1], rr)]
            frames = read_many(self.scene.with_circles(circles), self.model, self.poses, rng)
            readings[k] = np.stack([to_mm(f) for f in frames])
        return Episode(seed, path, readings, self.expected.copy(), robot, discs, occupancy(robot, discs, radius))


def save(ep: Episode, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, seed=ep.seed, path=ep.path, readings=ep.readings, expected=ep.expected,
                        robot=ep.robot, discs=ep.discs, occupancy=ep.occupancy)


def load(path: Path) -> Episode:
    z = np.load(path)
    return Episode(int(z["seed"]), str(z["path"]), z["readings"], z["expected"], z["robot"], z["discs"],
                   z["occupancy"])
