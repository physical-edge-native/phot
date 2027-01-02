"""Scoring shared by the three architectures (design record, section 4): the same rules for every obstacle list.

Per step, an architecture gives a list of obstacle centres. For each disc within NEAR_M of the robot:
- missed when no reported centre is within GATE of it;
- otherwise its error is the distance to the nearest reported centre;
- delay: steps from the disc coming within NEAR_M to the first step with an estimate within BOUND of it.
Free space (secondary): the 21 x 21 robot-centred cells, occupied where a reported obstacle of radius R_DISC covers the
cell's centre, against the label; the share of wrong cells.

The same definitions as the first comparison (`scripts/run_s2.py`): gate 0.5 m, 1.0 m, 10 cm.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np

from phot.firstaxis.data import OCC_HALF, OCC_STEP

NEAR_M = 1.0
GATE = 0.5
BOUND = 0.10
R_DISC = 0.2


def occupancy_from(centres: np.ndarray, robot: np.ndarray) -> np.ndarray:
    off = OCC_STEP * np.arange(-OCC_HALF, OCC_HALF + 1)
    cx = robot[0] + off[None, :]
    cy = robot[1] + off[:, None]
    occ = np.zeros((len(off), len(off)), dtype=bool)
    for c in np.asarray(centres).reshape(-1, 2):
        occ |= (cx - c[0]) ** 2 + (cy - c[1]) ** 2 <= R_DISC ** 2
    return occ


class Score:
    def __init__(self):
        self.errors: list[float] = []
        self.missed = 0
        self.near = 0
        self.delays: list[int] = []
        self.never = 0
        self.cells_wrong = 0
        self.cells = 0

    def episode(self, robot: np.ndarray, discs: np.ndarray, occupancy: np.ndarray, estimates) -> None:
        """estimates: one (k, 2) array of centres per step."""
        entered = {}
        for k, r in enumerate(robot):
            est = np.asarray(estimates[k]).reshape(-1, 2)
            for i, d in enumerate(discs):
                c = d[k]
                if np.linalg.norm(c - r) > NEAR_M:
                    entered.pop(i, None)
                    continue
                self.near += 1
                e = float(np.min(np.linalg.norm(est - c, axis=1))) if len(est) else np.inf
                if e <= GATE:
                    self.errors.append(e)
                else:
                    self.missed += 1
                st = entered.setdefault(i, {"start": k, "done": False})
                if not st["done"] and e <= BOUND:
                    self.delays.append(k - st["start"])
                    st["done"] = True
            wrong = occupancy_from(est, r) != occupancy[k]
            self.cells_wrong += int(wrong.sum())
            self.cells += wrong.size
        self.never += sum(1 for st in entered.values() if not st["done"])

    def summary(self) -> dict:
        return {
            "missed_share": self.missed / self.near if self.near else 0.0,
            "p95_m": float(np.percentile(self.errors, 95)) if self.errors else float("nan"),
            "max_delay": max(self.delays) if self.delays else None,
            "never": self.never,
            "near_steps": self.near,
            "cells_wrong_share": self.cells_wrong / self.cells if self.cells else 0.0,
        }
