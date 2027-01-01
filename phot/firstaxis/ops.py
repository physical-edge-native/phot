"""Operation counts for the learned models (design record, section 4), one count per floating-point operation.

The unit is one scalar multiply, add, compare, exp or divide, as in `phot.opcount` for the classical estimator, so the
three architectures are counted in the same unit. A dense layer y = W x + b with x of size n and y of size m costs
2 n m (m n multiplies, m (n - 1) adds, m bias adds). Counts are kept per device, so gal's three columns (total,
central part, largest edge device) follow from them.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from collections import defaultdict


def dense(rows: int, n_in: int, n_out: int, bias: bool = True) -> int:
    """`rows` inputs through one dense layer."""
    return rows * (n_out * n_in + n_out * (n_in - 1) + (n_out if bias else 0))


def relu(n: int) -> int:
    return n


def layer_norm(rows: int, d: int) -> int:
    """Mean (d adds, 1 divide), variance (d subtracts, d multiplies, d adds, 1 divide), then (x - mean) / sqrt(var +
    eps) * gain + bias per element (subtract, divide, multiply, add), plus add eps and sqrt once per row."""
    return rows * (d + 1 + 3 * d + 1 + 4 * d + 2)


def softmax(rows: int, n: int) -> int:
    """Per row: n - 1 compares for the max, n subtracts, n exps, n - 1 adds, n divides."""
    return rows * (5 * n - 2)


def attention(n_query: int, n_key: int, d: int, heads: int) -> int:
    """Scaled dot-product attention after the projections: scores (n_query x n_key, d / heads each per head, plus one
    scale multiply), softmax over keys, weighted sum of values. Projections are counted with `dense`."""
    dh = d // heads
    scores = heads * n_query * n_key * (2 * dh - 1 + 1)
    weighted = heads * n_query * dh * (2 * n_key - 1)
    return scores + softmax(heads * n_query, n_key) + weighted


class Counter:
    """Operations and bytes of memory per device, added up by the forward pass of a model."""

    def __init__(self):
        self.ops = defaultdict(int)
        self.memory = defaultdict(int)

    def add(self, device: int, n: int) -> None:
        self.ops[device] += int(n)

    def hold(self, device: int, nbytes: int) -> None:
        self.memory[device] = max(self.memory[device], int(nbytes))

    def columns(self, central: int) -> dict:
        """gal's three columns for the step: total, central part (the gathering device) and the largest other device."""
        edge = {k: v for k, v in self.ops.items() if k != central}
        return {"total": sum(self.ops.values()), "central": self.ops.get(central, 0),
                "largest_edge": max(edge.values(), default=0)}


def mlp_ops(rows: int, a: int, b: int, c: int) -> int:
    return dense(rows, a, b) + relu(rows * b) + dense(rows, b, c)


def snm_step(feat: int, h: int, m: int, s: int, c: int, rounds: int, devices: list[int], out_edges: dict,
             in_edges: dict, cells: dict, gatherer: int) -> dict:
    """Operations per device for one SNM step. out_edges / in_edges: directed neighbours per device; cells: grid cells
    each device decodes. The global model runs on the gatherer (if alive)."""
    ops = {}
    D = len(devices)
    for i in devices:
        o = mlp_ops(6, feat, h, h) + dense(1, 6 * h + 2, h)
        for _ in range(rounds):
            o += len(out_edges[i]) * (2 + dense(1, h + 2, m))  # relative position (2 subtracts), then the message
            k = len(in_edges[i])
            o += max(k - 1, 0) * m + (m if k else 0)  # sum of incoming messages, then divide by their count
            o += mlp_ops(1, h + m, h, h) + h  # update and residual add
        o += dense(1, h, s)
        o += dense(1, c, h) + h  # correction and residual add
        o += cells.get(i, 0) * (4 + mlp_ops(1, h + 4, h, 3))
        ops[i] = o
    if gatherer in devices:
        ops[gatherer] += 2 * D * s + mlp_ops(1, D * (s + 1), h, D * c)  # mask the summaries, then the global model
    return ops


def cen_step(feat: int, d: int, layers: int, heads: int, ff: int, tokens: int, cells: int) -> int:
    """Operations of one CEN step on the gathering device (pre-norm encoder layers, cross-attention decoder)."""
    o = dense(tokens, feat, d)
    for _ in range(layers):
        o += layer_norm(tokens, d) + dense(tokens, d, 3 * d) + attention(tokens, tokens, d, heads)
        o += dense(tokens, d, d) + tokens * d
        o += layer_norm(tokens, d) + mlp_ops(tokens, d, ff, d) + tokens * d
    o += cells * 2 + mlp_ops(cells, 4, d, d)  # cell position relative to the robot, then the query
    o += dense(cells, d, d) + dense(tokens, d, 2 * d) + attention(cells, tokens, d, heads) + dense(cells, d, d)
    o += cells * d + mlp_ops(cells, d, d, 3)
    return o


def snm_memory(feat: int, h: int, m: int, s: int, c: int, params_small: int, params_global: int, cells: int,
               neighbours: int, gatherer: bool, devices: int = 9) -> int:
    """Bytes on one SNM device: its parameters (float32; the global model's too on the gatherer) plus the largest
    activations it holds in one step (inputs of its six sensors, their encodings, its state, the messages it keeps,
    its grid cells' decoder activations)."""
    p = params_small + (params_global if gatherer else 0)
    act = 6 * feat + 6 * h + 6 * h + 3 * h + 2 * neighbours * m + s + c + cells * (h + 4 + h + 3)
    if gatherer:
        act += devices * (s + 1) + h + devices * c
    return 4 * (p + act)


def cen_memory(feat: int, d: int, heads: int, ff: int, params: int, tokens: int, cells: int) -> int:
    """Bytes on the gathering device for CEN: parameters (float32) plus the largest activations of one step (inputs,
    one layer's q, k, v, scores and feed-forward, and the cross-attention's queries and scores)."""
    act = tokens * feat + tokens * 3 * d + heads * tokens * tokens + tokens * ff + tokens * d
    act += cells * 4 + cells * d * 3 + heads * cells * tokens + cells * 3
    return 4 * (params + act)
