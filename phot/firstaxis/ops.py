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
