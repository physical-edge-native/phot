"""First comparison: message loss on the links to the robot (gal's robustness measure R), issue #95.

Written by an AI assistant (Claude Code). Definition fixed before running: design record
docs/design/2026-12-12-first-comparison-perception.md, section "Message loss on the links to the robot", with the
coordinator's additions on #95. Usage: python scripts/loss_sweep.py [--out docs/results/loss-sweep.md]
Needs scripts/dyne_room.sh to have run (and builds the robot's maps as run_s1.py does, if they are not cached).

- Discs scenario, paths P1-P3, seeds 0-9; the robot's frames and the devices' frames as in S1 and S2 (paired).
- Each message (one per link per step) is lost when a uniform draw u < p; the draws come from one generator per seed
  (30 000 + seed), one per step and link, so a message lost at p is also lost at any larger p, and every set-up sees
  the same draws.
- S1a: the robot computes on itself (no link; the reference at every p). S1b: frames go up (a lost frame is a step
  the cloud's estimator does not see; the cloud uses its map of the last step that arrived) and the estimate comes
  down. S2: the devices' tracks come down. S3-i: the robot tracks with its own sensors against the devices' map, which
  was sent before the run (the room is static here), so no estimate crosses the link during the run. S3-ii: the
  devices' tracks come down; the robot adds its own short-range tracks.
- On a loss the robot keeps the last estimate it received (no prediction). Delay d steps: the robot has the estimate of
  step k - d when it arrives.
- Per seed, pooled over the three paths, within 1 m of the robot: missed share of disc-steps, 95th-percentile obstacle
  error, longest delay to within 10 cm.
"""

from __future__ import annotations

import argparse
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from crossover_tracks import rng as fmt_range, verdict  # noqa: E402
from run_s1 import robot_maps  # noqa: E402
from run_s2 import BOUND_OBST_M, NEAR_M  # noqa: E402
from run_s3 import KEEP_FROM_ROBOT_M, SHORT_RANGE_M  # noqa: E402

from phot.dynemap import DyneMap  # noqa: E402
from phot.obstacles import ObstacleParams, Tracker, detect, drop_near, readings_to_points  # noqa: E402
from phot.paths import headings, load_paths, positions  # noqa: E402
from phot.scenarios import STEP_S, disc_trajectories, load_obstacles  # noqa: E402
from phot.scene import load_scene  # noqa: E402
from phot.sensors import SensorModel, read_many, robot_sensor_poses  # noqa: E402

PS = (0.0, 0.1, 0.2, 0.3)
DS = (0, 2)
SETUPS = ("S1a", "S1b", "S2", "S3-i", "S3-ii")


def held(outputs, delivered, d):
    """What the robot has at each step: the estimate of step k - d if it arrived, else the last one that did."""
    have, last = [], []
    for k in range(len(outputs)):
        j = k - d
        if j >= 0 and delivered[j]:
            last = outputs[j]
        have.append(last)
    return have


def run_seed(name, rpos, rhd, rmaps, dmap, sc, model, seed, cfgp, cfgo, params, links=None):
    """Per set-up, d and p: the tracks the robot has at every step, and the discs.

    links: None for independent loss at PS (keys (set-up, d, p)); or a function of n giving a list of
    (tag, p, up delivered, down delivered), keys (set-up, d, p, tag) (the bursty sweep, issue #98)."""
    n = len(rpos)
    discs = disc_trajectories(sc, cfgp["devices"], cfgo, seed)
    discs = [np.vstack([t, np.repeat(t[-1:], max(0, n - len(t)), axis=0)]) for t in discs]
    dev_rng, rob_rng = np.random.default_rng(10_000 + seed), np.random.default_rng(10_000 + seed)
    loss = np.random.default_rng(30_000 + seed)
    u_up, u_down = loss.random(n), loss.random(n)
    sens = [(s.x, s.y, s.yaw) for s in sc.sensors]
    rob_pts, dev_tracks, s1a, s3i, s3ii_own = [], [], [], [], []
    tr = {k: Tracker(params) for k in ("dev", "s1a", "s3i", "s3ii")}
    for k, r in enumerate(rpos):
        circles = [(t[k][0], t[k][1], 0.2) for t in discs]
        dev_frames = read_many(sc.with_circles(circles + [(r[0], r[1], cfgp["robot_radius_m"])]), model, sens, dev_rng)
        rposes = robot_sensor_poses(r[0], r[1], rhd[k])
        rob_frames = read_many(sc.with_circles(circles), model, rposes, rob_rng)
        pts, src = readings_to_points(rob_frames, rposes, model)
        rob_pts.append((pts, src))
        s1a.append(tr["s1a"].step(detect(pts, src, rmaps[k].free_distance, params), STEP_S))
        s3i.append(tr["s3i"].step(detect(pts, src, dmap.free_distance, params), STEP_S))
        near = np.linalg.norm(pts - r, axis=1) <= SHORT_RANGE_M
        s3ii_own.append(tr["s3ii"].step(detect(pts[near], src[near], dmap.free_distance, params), STEP_S))
        dp, ds = readings_to_points(dev_frames, sens, model)
        dp, ds = drop_near(dp, ds, r, cfgp["robot_radius_m"] + 0.05)
        dev_tracks.append(tr["dev"].step(detect(dp, ds, dmap.free_distance, params), STEP_S))

    out = {}
    cases = ([(None, p, u_up >= p, u_down >= p) for p in PS] if links is None  # True = delivered
             else links(n))
    for tag, p, up, down in cases:
        key = (lambda s, d: (s, d, p)) if tag is None else (lambda s, d: (s, d, p, tag))
        # S1b: the cloud's estimator sees only the frames that arrived, with its map of the last arrived step
        cloud, trc, last_map = [], Tracker(params), rmaps[0]
        for k in range(n):
            if up[k]:
                last_map = rmaps[k]
                pts, src = rob_pts[k]
                cloud.append(trc.step(detect(pts, src, last_map.free_distance, params), STEP_S))
            else:
                cloud.append(trc.step(np.zeros((0, 2)), STEP_S))
        for d in DS:
            out[key("S1a", d)] = s1a
            out[key("S1b", d)] = held(cloud, down, d)
            out[key("S2", d)] = held(dev_tracks, down, d)
            out[key("S3-i", d)] = s3i
            got = held(dev_tracks, down, d)
            out[key("S3-ii", d)] = [own + [t for t in g if all(np.linalg.norm(t - o) > KEEP_FROM_ROBOT_M for o in own)]
                                    for own, g in zip(s3ii_own, got)]
    return out, discs


def pooled(tracks_runs, params):
    """Per seed, pooled over paths: missed share, error P95 and longest delay within 1 m of the robot."""
    err, missed, near, delays = [], 0, 0, []
    for tracks, discs, rpos in tracks_runs:
        entered = {}
        for k, r in enumerate(rpos):
            for i, t in enumerate(discs):
                c = t[k]
                if np.linalg.norm(c - r) > NEAR_M:
                    entered.pop(i, None)
                    continue
                near += 1
                e = min((np.linalg.norm(tp - c) for tp in tracks[k]), default=np.inf)
                if e <= params.gate:
                    err.append(e)
                else:
                    missed += 1
                st = entered.setdefault(i, {"start": k, "done": False})
                if not st["done"] and e <= BOUND_OBST_M:
                    delays.append(k - st["start"])
                    st["done"] = True
    return {"missed": missed / near if near else None, "p95": float(np.percentile(err, 95)) if err else None,
            "delay": max(delays) if delays else None}


def main() -> int:
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "docs" / "results" / "loss-sweep.md"))
    a = ap.parse_args()
    cfgp = load_paths(ROOT / "scenarios" / "paths.json")
    cfgo = load_obstacles(ROOT / "scenarios" / "obstacles.json")
    sc = load_scene(ROOT / cfgp["room"])
    room_text = (ROOT / cfgp["room"]).read_text(encoding="utf-8")
    model = SensorModel()
    params = ObstacleParams()
    like = DyneMap(ROOT / "target" / "dyne-room" / "tutorial" / "shape.vti")
    seeds = list(range(10))
    per_seed = {}  # (setup, d, p) -> list over seeds of pooled scores
    runs = {s: {} for s in seeds}
    for name, poly in cfgp["paths"].items():
        poly = np.asarray(poly, dtype=np.float64)
        rpos = positions(poly, cfgp["speed_m_per_s"], cfgp["step_s"])
        rhd = headings(poly, rpos)
        poses = [robot_sensor_poses(p[0], p[1], h) for p, h in zip(rpos, rhd)]
        rmaps = robot_maps(room_text, poses, like, 1, None, f"{name}-static")[0]  # S1's cold start
        for seed in seeds:
            out, discs = run_seed(name, rpos, rhd, rmaps, like, sc, model, seed, cfgp, cfgo, params)
            for key, tracks in out.items():
                runs[seed].setdefault(key, []).append((tracks, discs, rpos))
        print(f"{name}: done", flush=True)
    for seed in seeds:
        for key, tr in runs[seed].items():
            per_seed.setdefault(key, []).append(pooled(tr, params))

    dyne = subprocess.run(["git", "-C", "third_party/dyne", "rev-parse", "--short", "HEAD"], cwd=ROOT,
                          capture_output=True, text=True).stdout.strip()
    L = ["# First comparison: message loss on the links to the robot\n",
         f"Generated by `scripts/loss_sweep.py` with dyne `{dyne}`, seeds 0–9, paths P1–P3 pooled per seed; CI "
         "regenerates it and fails if it differs. Written by an AI assistant (Claude Code). Definition fixed before "
         "running: design record, section \"Message loss on the links to the robot\" (issue #95). Discs scenario; "
         "each message lost independently with probability p (real links are assumed to lose in bursts, with no checked source yet: a limit). S1a has no link "
         "and is the reference at every p; S3-i receives only the map, sent before the run, so loss does not reach "
         "it during the run. Ranges are min–max over the 10 seeds (number with a value).\n",
         "| Set-up | d (steps) | p | Missed share | vs p = 0 | Error P95 (m) | vs p = 0 | Longest delay (steps) |",
         "|---|---|---|---|---|---|---|---|"]
    for s in SETUPS:
        for d in DS:
            base = per_seed[(s, d, 0.0)]
            for p in PS:
                v = per_seed[(s, d, p)]
                m = [x["missed"] for x in v]
                e = [x["p95"] for x in v]
                dl = [x["delay"] for x in v if x["delay"] is not None]
                vm = "—" if p == 0 else verdict(m, [x["missed"] for x in base])
                ve = "—" if p == 0 else verdict(e, [x["p95"] for x in base])
                L.append(f"| {s} | {d} | {int(round(p * 100))} % | {fmt_range(m)} | {vm} | {fmt_range(e)} | {ve} | "
                         f"{max(dl) if dl else '—'} |")
    L.append("")
    L.append("**Hypothesis L1** (the missed share grows with p in every set-up, and least in S3-i, which must be lower "
             "than each other set-up's and differ from each under gal's rule at p = 30 %):\n")
    L.append("| d | Set-up | Missed share at 30 % | S3-i vs it |")
    L.append("|---|---|---|---|")
    verdicts = []
    for d in DS:
        s3 = [x["missed"] for x in per_seed[("S3-i", d, 0.3)]]
        for s in SETUPS:
            if s == "S3-i":
                continue
            m = [x["missed"] for x in per_seed[(s, d, 0.3)]]
            v = verdict(s3, m)
            verdicts.append(v)
            L.append(f"| {d} | {s} | {fmt_range(m)} | {v} |")
    grows = all(verdict([x["missed"] for x in per_seed[(s, d, 0.3)]], [x["missed"] for x in per_seed[(s, d, 0.0)]])
                == "higher" for s in ("S1b", "S2", "S3-ii") for d in DS)
    least = ("holds" if all(v == "lower" for v in verdicts)
             else ("fails" if any(v == "higher" for v in verdicts) else "not shown"))
    L.append("")
    L.append(f"L1, first part (missed share higher at 30 % than at 0 %, under gal's rule, in every set-up that receives an "
             "estimate over the link: S1b, S2, S3-ii): "
             f"**{'holds' if grows else 'fails'}** (S1a and S3-i have no estimate on the link during the run, so their "
             "missed share cannot change with p). L1, second part (least in S3-i): "
             f"**{least}**.")
    Path(a.out).write_text("\n".join(L) + "\n", encoding="utf-8")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
