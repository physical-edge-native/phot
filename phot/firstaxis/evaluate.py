"""Evaluation of trained SNM and CEN under the record's conditions (design record, sections 3.1, 4 and 5).

- Nominal, message loss (each message independently, the receiver keeps the last value), and a device failing at
  FAIL_STEP with no take-over. For SNM the split and the neighbours are recomputed from the devices that remain, from
  the step of the failure on (condition 3), and without the gathering device the small models run without corrections.
  For CEN a failed device's sensors are masked out; without the gathering device nothing is computed.
- Per step: the obstacle list, gal's operation columns, and the divided traffic (with the output as each architecture
  really sends it: SNM one message per device that reports, CEN one message).

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np
import torch

from phot.firstaxis import models as M
from phot.firstaxis import ops as O
from phot.firstaxis import traffic as T
from phot.firstaxis import train as TR
from phot.firstaxis.conditions import message_draws
from phot.firstaxis.devices import split as make_split

GATHERER = 5


class Context:
    def __init__(self, scene, positions, poses):
        self.scene, self.pos, self.poses = scene, positions, poses
        self._splits = {}

    def split(self, alive: tuple[int, ...]):
        if alive not in self._splits:
            self._splits[alive] = make_split(self.pos, self.scene.room, alive=alive)
        return self._splits[alive]


def _dir(edges):
    return TR.directed(edges)


@torch.no_grad()
def run_snm(model, ep, ctx: Context, alive=None, loss=False):
    """Per step: obstacle centres, operation columns, traffic (divided) in bytes."""
    st = TR.gather_steps_from([ep])
    D = 9
    Tn = len(ep.robot)
    alive = np.ones((Tn, D), dtype=bool) if alive is None else alive
    draws = message_draws(ep.seed, ep.path, Tn, model.rounds + 2) if loss else None
    dp = torch.tensor(ctx.pos, dtype=torch.float32)
    last = {}
    est, cols, traffic = [], [], []
    for k in range(Tn):
        al = tuple(int(i) for i in np.flatnonzero(alive[k]))
        sp = ctx.split(al)
        edges = _dir(sp.edges)
        idx = np.array([k])
        x = torch.from_numpy(TR.batch_features(st, idx, ctx.poses))
        cells, owners, rel_dev, rel_robot = TR.cell_geometry(st, idx, sp, ctx.pos)
        delivered = None
        if loss:
            delivered = {}
            for r in range(model.rounds):
                for i, j in edges:
                    delivered[("x", r, i, j)] = torch.tensor([bool(draws[k, 1 + r, i, j])])
            for i in range(D):
                delivered[("up", i)] = torch.tensor([bool(draws[k, 0, i, GATHERER]) or i == GATHERER])
                delivered[("down", i)] = torch.tensor([bool(draws[k, model.rounds + 1, GATHERER, i]) or i == GATHERER])
        out = model(x, dp, edges, torch.tensor(owners), torch.tensor(rel_dev, dtype=torch.float32),
                    torch.tensor(rel_robot, dtype=torch.float32), alive=torch.tensor(alive[k:k + 1]),
                    gatherer=GATHERER, delivered=delivered, last=last).numpy()[0]
        est.append(M.extract(out, ep.robot[k], owners[0] >= 0))
        parts = [len(M.extract(out, ep.robot[k], owners[0] == i)) for i in al]
        output = sum(T.output_bytes(p) for p in parts if p)
        out_e = {i: [b for a, b in edges if a == i] for i in al}
        in_e = {i: [a for a, b in edges if b == i] for i in al}
        cell_counts = {i: int((owners[0] == i).sum()) for i in al}
        per = O.snm_step(model.sensor[0].in_features, model.h, model.m, model.s, model.c, model.rounds, list(al),
                         out_e, in_e, cell_counts, GATHERER)
        c = O.Counter()
        for i, v in per.items():
            c.add(i, v)
        cols.append(c.columns(GATHERER))
        t = T.structure_native(len(sp.edges), model.rounds, model.m, model.s, model.c, len(al), 0)
        traffic.append(t.interface + t.summary + output)
    return est, cols, traffic


@torch.no_grad()
def run_cen(model, ep, ctx: Context, alive=None, loss=False, changed=None, batch: int = 64):
    """CEN (any size or input setting): per step obstacle centres, operation columns, divided traffic."""
    Tn = len(ep.robot)
    alive = np.ones((Tn, 9), dtype=bool) if alive is None else alive
    readings = ep.readings.copy()
    if loss:  # the gathering device holds each device's last frames received
        d = message_draws(ep.seed, ep.path, Tn, 1)[:, 0]
        for k in range(1, Tn):
            for dev in range(9):
                if dev != GATHERER and not d[k, dev, GATHERER]:
                    readings[k, 6 * dev:6 * dev + 6] = readings[k - 1, 6 * dev:6 * dev + 6]
    e2 = type(ep)(ep.seed, ep.path, readings, ep.expected, ep.robot, ep.discs, ep.occupancy)
    st = TR.gather_steps_from([e2])
    zones = readings.shape[2]
    sp = ctx.split(tuple(range(9)))
    est, cols, traffic = [], [], []
    for b0 in range(0, Tn, batch):
        idx = np.arange(b0, min(Tn, b0 + batch))
        x = torch.from_numpy(TR.batch_features(st, idx, ctx.poses))
        cells, owners, _, rel_robot = TR.cell_geometry(st, idx, sp, ctx.pos)
        missing = torch.tensor(np.repeat(~alive[idx], 6, axis=1))
        out = model(x, torch.tensor(cells, dtype=torch.float32), torch.tensor(rel_robot, dtype=torch.float32),
                    missing=missing).numpy()
        for b, k in enumerate(idx):
            if not alive[k, GATHERER]:
                est.append(np.zeros((0, 2)))
                cols.append({"total": 0, "central": 0, "largest_edge": 0})
                traffic.append(0)
                continue
            e = M.extract(out[b], ep.robot[k], owners[b] >= 0)
            est.append(e)
            n_cells = int((owners[b] >= 0).sum())
            o = O.cen_step(model.embed.in_features, model.d, model.layers, model.heads, model.ff,
                           int(alive[k].sum()) * 6, n_cells)
            cols.append({"total": o, "central": o, "largest_edge": 0})
            n_alive = int(alive[k].sum())
            if changed is not None:
                t = T.central_changed(changed[k][alive[k]], len(e))
            else:
                t = T.central(n_alive, 6, zones, len(e))
            traffic.append(t.divided)
    return est, cols, traffic
