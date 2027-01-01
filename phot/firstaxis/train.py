"""Training SNM and CEN under the same budget (design record, section 3.4). CPU only; deterministic on one machine.

Each batch is built on the fly from the stored 16-bit readings. Both architectures see the same steps in the same order
for a given training seed (the seed sets the initial weights and the data order). Adam; a fixed number of epochs.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import torch

from phot.firstaxis import models as M
from phot.firstaxis.data import load
from phot.firstaxis.devices import Split

THREADS = 4


def set_deterministic(seed: int) -> None:
    torch.set_flush_denormal(True)  # denormal floats (weights driven towards zero by weight decay) are very slow on CPUs
    torch.manual_seed(seed)
    torch.use_deterministic_algorithms(True)
    torch.set_num_threads(THREADS)


@dataclass
class Steps:
    """All steps of a set of episodes, flattened: readings, expected, robot, discs (padded to 2), episode index."""
    readings: np.ndarray  # (N, 54, 64) uint16
    window: np.ndarray  # (N, K) indices into readings of frames k, k-1, .. (clamped inside the episode)
    expected: np.ndarray  # (54, 64)
    robot: np.ndarray  # (N, 2)
    discs: np.ndarray  # (N, 2, 2), padded with far-away points for a single disc
    n_discs: np.ndarray  # (N,)


def gather_steps(files: list[Path]) -> Steps:
    reads, win, rob, dis, nd = [], [], [], [], []
    base = 0
    exp = None
    for f in files:
        ep = load(f)
        T = len(ep.robot)
        exp = ep.expected
        reads.append(ep.readings)
        idx = np.clip(np.arange(T)[:, None] - np.arange(M.K)[None, :], 0, None) + base
        win.append(idx)
        rob.append(ep.robot)
        d = np.full((T, 2, 2), 1e3, dtype=np.float64)
        for i in range(len(ep.discs)):
            d[:, i] = ep.discs[i]
        dis.append(d)
        nd.append(np.full(T, len(ep.discs)))
        base += T
    return Steps(np.concatenate(reads), np.concatenate(win), exp, np.concatenate(rob), np.concatenate(dis),
                 np.concatenate(nd))


def batch_features(st: Steps, idx: np.ndarray, poses) -> np.ndarray:
    """Features (B, 54, FEAT) of the given steps, from their windows."""
    r = st.readings[st.window[idx]].astype(np.float32) / 1000.0  # (B, K, 54, 64)
    valid_now = st.readings[idx] > 0
    r[st.readings[st.window[idx]] == 0] = M.MAX_RANGE
    e = st.expected.astype(np.float32) / 1000.0
    e[st.expected == 0] = M.MAX_RANGE
    B = len(idx)
    win = np.transpose(r, (0, 2, 1, 3)).reshape(B, r.shape[2], M.K * r.shape[3])
    pose = np.array([[x, y, np.cos(yaw), np.sin(yaw)] for (x, y, yaw) in poses], dtype=np.float32)
    return np.concatenate([win, np.broadcast_to(e, (B,) + e.shape), r[:, 0] - e[None], valid_now.astype(np.float32),
                           np.broadcast_to(pose, (B,) + pose.shape)], axis=2).astype(np.float32)


def batch_labels(st: Steps, idx: np.ndarray):
    occ, off = [], []
    for i in idx:
        o, f = M.labels(st.robot[i:i + 1], st.discs[i, :st.n_discs[i]][:, None, :])
        occ.append(o[0])
        off.append(f[0])
    return np.stack(occ), np.stack(off)


def cell_geometry(st: Steps, idx: np.ndarray, split: Split, dev_pos: np.ndarray):
    cells = st.robot[idx][:, None, :] + M.cell_offsets()[None]  # (B, C, 2)
    owners = np.stack([split.owner_at(c) for c in cells])  # (B, C)
    rel_dev = cells - dev_pos[np.clip(owners, 0, None)]
    rel_robot = np.broadcast_to(M.cell_offsets(), cells.shape)
    return cells, owners, rel_dev, rel_robot


def directed(edges):
    return [(i, j) for i, j in edges] + [(j, i) for i, j in edges]


def forward(model, arch: str, x, cells, owners, rel_dev, rel_robot, dev_pos, split):
    if arch == "snm":
        return model(x, dev_pos, directed(split.edges), owners, rel_dev, rel_robot)
    return model(x, cells, rel_robot)


def train(arch: str, model, st: Steps, poses, split: Split, dev_pos: np.ndarray, seed: int, epochs: int,
          batch: int = 32, lr: float = 1e-3, weight_decay: float = 0.0, log=print, max_batches: int | None = None):
    set_deterministic(seed)
    rng = np.random.default_rng(seed)
    opt = torch.optim.Adam(model.parameters(), lr=lr, weight_decay=weight_decay)
    dp = torch.tensor(dev_pos, dtype=torch.float32)
    n = len(st.robot)
    seen, t0 = 0, time.time()
    history = []
    for ep in range(epochs):
        order = rng.permutation(n)
        total, nb = 0.0, 0
        for b0 in range(0, n, batch):
            idx = order[b0:b0 + batch]
            x = torch.from_numpy(batch_features(st, idx, poses))
            occ, off = batch_labels(st, idx)
            cells, owners, rel_dev, rel_robot = cell_geometry(st, idx, split, dev_pos)
            out = forward(model, arch, x, torch.tensor(cells, dtype=torch.float32), torch.tensor(owners),
                          torch.tensor(rel_dev, dtype=torch.float32), torch.tensor(rel_robot, dtype=torch.float32),
                          dp, split)
            lo = M.loss(out, torch.from_numpy(occ), torch.from_numpy(off))
            opt.zero_grad()
            lo.backward()
            opt.step()
            total += float(lo.detach())
            nb += 1
            seen += len(idx)
            if max_batches is not None and nb >= max_batches:
                break
        history.append(total / max(nb, 1))
        log(f"{arch} seed {seed} epoch {ep + 1}/{epochs}: loss {history[-1]:.4f}, {time.time() - t0:.1f} s, "
            f"{seen} steps seen")
        if max_batches is not None:
            break
    return history, time.time() - t0, seen


@torch.no_grad()
def predict_episode(model, arch: str, ep, poses, split: Split, dev_pos: np.ndarray, batch: int = 64):
    """Obstacle centres per step for one episode, nominal (no loss, no failure)."""
    st = gather_steps_from([ep])
    dp = torch.tensor(dev_pos, dtype=torch.float32)
    est = []
    n = len(st.robot)
    for b0 in range(0, n, batch):
        idx = np.arange(b0, min(n, b0 + batch))
        x = torch.from_numpy(batch_features(st, idx, poses))
        cells, owners, rel_dev, rel_robot = cell_geometry(st, idx, split, dev_pos)
        out = forward(model, arch, x, torch.tensor(cells, dtype=torch.float32), torch.tensor(owners),
                      torch.tensor(rel_dev, dtype=torch.float32), torch.tensor(rel_robot, dtype=torch.float32), dp,
                      split).numpy()
        for b, i in enumerate(idx):
            est.append(M.extract(out[b], st.robot[i], owners[b] >= 0))
    return est


def gather_steps_from(episodes) -> Steps:
    reads, win, rob, dis, nd = [], [], [], [], []
    base = 0
    for ep in episodes:
        T = len(ep.robot)
        reads.append(ep.readings)
        win.append(np.clip(np.arange(T)[:, None] - np.arange(M.K)[None, :], 0, None) + base)
        rob.append(ep.robot)
        d = np.full((T, 2, 2), 1e3, dtype=np.float64)
        for i in range(len(ep.discs)):
            d[:, i] = ep.discs[i]
        dis.append(d)
        nd.append(np.full(T, len(ep.discs)))
        base += T
    return Steps(np.concatenate(reads), np.concatenate(win), episodes[0].expected, np.concatenate(rob),
                 np.concatenate(dis), np.concatenate(nd))
