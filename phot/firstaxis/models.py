"""SNM and CEN (design record, sections 3.1 and 3.2), in PyTorch on the CPU.

Inputs, the same for both: for every sensor, its last K frames (metres; "no target" as the sensor's range), the static
map's expected distances, the current frame minus the expected, a validity flag per zone, and the sensor's pose
(x, y, cos yaw, sin yaw). The robot's position is known to every architecture.

Output, the same for both: for each cell of a 25 x 25 grid of 0.1 m centred on the robot (1.2 m each way, so that a
disc within 1.0 m is covered whole), an occupancy logit and an offset (dx, dy) from the cell's centre to the disc's
centre. `extract` turns this into an obstacle list by the same rule for both: 4-connected groups of cells with
occupancy above 0.5, each giving the mean of (cell centre + offset).

SNM (all four conditions): one small model per device on its own six sensors, with shared weights; R rounds of
m-value messages between neighbours (the split's edges, recomputed when a device fails); an s-value summary to the
global model on the gathering device and a c-value correction back; each device decodes the grid cells in its own
Voronoi region. CEN: one transformer over the 54 sensors' tokens on the gathering device; the grid cells are queries
attended to the tokens.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np
import torch
from torch import nn

K = 4
ZONES = 64
MAX_RANGE = 4.0
GRID_HALF = 12
GRID_STEP = 0.1
DISC_R = 0.2
FEAT = (K + 3) * ZONES + 4  # readings x K, expected, difference, valid; pose


def feat_size(zones: int) -> int:
    return (K + 3) * zones + 4
OFFSETS = GRID_STEP * np.arange(-GRID_HALF, GRID_HALF + 1)
CELLS = len(OFFSETS) ** 2


def cell_offsets() -> np.ndarray:
    """(CELLS, 2) offsets of the cell centres from the robot, row-major in y then x."""
    X, Y = np.meshgrid(OFFSETS, OFFSETS)
    return np.column_stack([X.ravel(), Y.ravel()])


def features(readings_mm: np.ndarray, expected_mm: np.ndarray, poses) -> np.ndarray:
    """(T, 54, FEAT) float32 for every step of an episode."""
    T = len(readings_mm)
    r = readings_mm.astype(np.float32) / 1000.0
    valid = readings_mm > 0
    r[~valid] = MAX_RANGE
    e = expected_mm.astype(np.float32) / 1000.0
    e[expected_mm == 0] = MAX_RANGE
    idx = np.clip(np.arange(T)[:, None] - np.arange(K)[None, :], 0, None)  # (T, K): k, k-1, ..., first frame repeated
    win = r[idx]  # (T, K, 54, 64)
    win = np.transpose(win, (0, 2, 1, 3)).reshape(T, r.shape[1], K * ZONES)
    pose = np.array([[x, y, np.cos(yaw), np.sin(yaw)] for (x, y, yaw) in poses], dtype=np.float32)
    out = np.concatenate([win, np.broadcast_to(e, r.shape), r - e[None], valid.astype(np.float32),
                          np.broadcast_to(pose, (T,) + pose.shape)], axis=2)
    return out.astype(np.float32)


def labels(robot: np.ndarray, discs: np.ndarray):
    """Occupancy (T, CELLS) and target offsets (T, CELLS, 2) to the nearest disc's centre."""
    cells = robot[:, None, :] + cell_offsets()[None]  # (T, CELLS, 2)
    if len(discs) == 0:
        return np.zeros(cells.shape[:2], dtype=np.float32), np.zeros(cells.shape, dtype=np.float32)
    d = np.stack([np.linalg.norm(cells - discs[i][:, None, :], axis=2) for i in range(len(discs))])  # (D, T, C)
    near = np.argmin(d, axis=0)
    occ = (d.min(axis=0) <= DISC_R).astype(np.float32)
    centre = np.take_along_axis(np.transpose(discs, (1, 0, 2))[:, None, :, :].repeat(cells.shape[1], 1),
                                near[..., None, None].repeat(2, -1), axis=2)[:, :, 0, :]
    return occ, (centre - cells).astype(np.float32)


def mlp(a: int, b: int, c: int) -> nn.Sequential:
    return nn.Sequential(nn.Linear(a, b), nn.ReLU(), nn.Linear(b, c))


class SNM(nn.Module):
    def __init__(self, h: int = 64, m: int = 32, s: int = 16, c: int = 16, rounds: int = 2, devices: int = 9,
                 feat: int = FEAT):
        super().__init__()
        self.h, self.m, self.s, self.c, self.rounds, self.devices = h, m, s, c, rounds, devices
        self.sensor = mlp(feat, h, h)
        self.device = nn.Linear(6 * h + 2, h)
        self.message = nn.Linear(h + 2, m)
        self.update = mlp(h + m, h, h)
        self.summary = nn.Linear(h, s)
        self.glob = mlp(devices * (s + 1), h, devices * c)
        self.correct = nn.Linear(c, h)
        self.decode = mlp(h + 4, h, 3)

    def forward(self, x, dev_pos, edges, owners, cell_rel_dev, cell_rel_robot, alive=None, gatherer=5,
                delivered=None, last=None):
        """x (B, 54, FEAT); dev_pos (9, 2); edges: directed pairs (i, j) for the alive devices; owners (B, C) device
        of each cell (-1 none); cell_rel_dev, cell_rel_robot (B, C, 2). alive (B, 9) bool or None. delivered: dict of
        (B,)-bool tensors per link key, for message loss; last: dict of the last values received per link (updated in
        place). Returns (B, C, 3)."""
        B = x.shape[0]
        D = self.devices
        alive = torch.ones(B, D, dtype=torch.bool) if alive is None else alive
        hs = self.sensor(x).reshape(B, D, 6 * self.h)
        h = self.device(torch.cat([hs, dev_pos[None].expand(B, D, 2)], dim=2))
        src = torch.tensor([i for i, _ in edges], dtype=torch.long)
        dst = torch.tensor([j for _, j in edges], dtype=torch.long)
        for r in range(self.rounds):
            if len(edges):
                rel = (dev_pos[dst] - dev_pos[src])[None].expand(B, -1, 2)
                msg = self.message(torch.cat([h[:, src], rel], dim=2))  # (B, E, m)
                if delivered is not None:
                    msg = _keep_last(msg, [("x", r, int(i), int(j)) for i, j in edges], delivered, last)
                agg = torch.zeros(B, D, self.m).index_add_(1, dst, msg)
                cnt = torch.zeros(D).index_add_(0, dst, torch.ones(len(edges))).clamp(min=1)
                agg = agg / cnt[None, :, None]
            else:
                agg = torch.zeros(B, D, self.m)
            h = h + self.update(torch.cat([h, agg], dim=2))
        summ = self.summary(h)  # (B, D, s)
        if delivered is not None:
            summ = _keep_last(summ, [("up", i) for i in range(D)], delivered, last, axis_devices=True)
        mask = alive.float()[..., None]
        g_in = torch.cat([summ * mask, mask], dim=2).reshape(B, D * (self.s + 1))
        corr = self.glob(g_in).reshape(B, D, self.c)
        if delivered is not None:
            corr = _keep_last(corr, [("down", i) for i in range(D)], delivered, last, axis_devices=True)
        g_alive = alive[:, gatherer].float()[:, None, None]  # degraded operation: no corrections without the global model
        h = h + g_alive * self.correct(corr)
        own = owners.clamp(min=0)
        hc = torch.gather(h, 1, own[..., None].expand(-1, -1, self.h))  # (B, C, h)
        out = self.decode(torch.cat([hc, cell_rel_dev, cell_rel_robot], dim=2))
        return out


def _keep_last(values, keys, delivered, last, axis_devices=False):
    """Replace lost messages by the last value received on that link (zeros before the first)."""
    parts = []
    for n, key in enumerate(keys):
        v = values[:, n]
        ok = delivered.get(key)
        if ok is not None:
            prev = last.get(key, torch.zeros_like(v))
            v = torch.where(ok[:, None], v, prev)
        last[key] = v.detach()
        parts.append(v)
    return torch.stack(parts, dim=1)


class CEN(nn.Module):
    def __init__(self, d: int = 64, layers: int = 4, heads: int = 4, ff: int = 128, feat: int = FEAT):
        super().__init__()
        self.d, self.layers, self.heads, self.ff = d, layers, heads, ff
        self.embed = nn.Linear(feat, d)
        layer = nn.TransformerEncoderLayer(d, heads, ff, dropout=0.0, batch_first=True, norm_first=True)
        self.encoder = nn.TransformerEncoder(layer, layers, enable_nested_tensor=False)
        self.query = mlp(4, d, d)
        self.cross = nn.MultiheadAttention(d, heads, batch_first=True)
        self.decode = mlp(d, d, 3)

    def forward(self, x, cell_abs, cell_rel_robot, missing=None):
        """x (B, 54, FEAT); cell_abs, cell_rel_robot (B, C, 2); missing (B, 54) bool: sensors whose readings are
        absent (a failed device). Returns (B, C, 3)."""
        t = self.encoder(self.embed(x), src_key_padding_mask=missing)
        q = self.query(torch.cat([cell_abs, cell_rel_robot], dim=2))
        a, _ = self.cross(q, t, t, key_padding_mask=missing, need_weights=False)
        return self.decode(q + a)


def loss(out, occ, off):
    logit, pred = out[..., 0], out[..., 1:]
    bce = nn.functional.binary_cross_entropy_with_logits(logit, occ)
    m = occ[..., None]
    l1 = (torch.abs(pred - off) * m).sum() / m.sum().clamp(min=1.0)
    return bce + l1


def extract(out: np.ndarray, robot: np.ndarray, valid_cells: np.ndarray | None = None) -> np.ndarray:
    """(C, 3) outputs of one step to obstacle centres (k, 2): 4-connected groups of cells above 0.5 occupancy."""
    n = len(OFFSETS)
    p = 1.0 / (1.0 + np.exp(-out[:, 0]))
    on = (p > 0.5).reshape(n, n)
    if valid_cells is not None:
        on &= valid_cells.reshape(n, n)
    centres = (robot[None] + cell_offsets() + out[:, 1:]).reshape(n, n, 2)
    seen = np.zeros_like(on)
    found = []
    for j0, i0 in zip(*np.nonzero(on)):
        if seen[j0, i0]:
            continue
        stack, members = [(j0, i0)], []
        seen[j0, i0] = True
        while stack:
            j, i = stack.pop()
            members.append(centres[j, i])
            for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                a, b = j + dj, i + di
                if 0 <= a < n and 0 <= b < n and on[a, b] and not seen[a, b]:
                    seen[a, b] = True
                    stack.append((a, b))
        found.append(np.mean(members, axis=0))
    return np.array(found).reshape(-1, 2)
