"""Message loss and device failure, the same draws for every architecture (design record, section 4).

- Failure: device k fails at robot step FAIL_STEP with its sensors (S2's rule) and does not come back; no device takes
  over its model in any architecture.
- Loss: each message on a link is lost independently with probability LOSS_P. The draws are made once per episode
  for a fixed list of directed links (every ordered pair of devices, then device to itself as the slot for the global
  model's correction), from one generator seeded by the episode, so every architecture sees the same draw on a link
  it shares with another. A receiver keeps the last value it received on that link.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np

FAIL_STEP = 60
LOSS_P = 0.30
DEVICES = 9
PATH_INDEX = {"P1": 0, "P2": 1, "P3": 2}


def alive_mask(steps: int, failed: int | None, devices: int = DEVICES) -> np.ndarray:
    a = np.ones((steps, devices), dtype=bool)
    if failed is not None:
        a[FAIL_STEP:, failed] = False
    return a


def link_draws(seed: int, path: str, steps: int, p: float = LOSS_P, devices: int = DEVICES) -> np.ndarray:
    """(steps, devices, devices) bool, True = delivered, for the message from device i to device j at each step.
    The diagonal [i, i] stands for the global model's correction to device i (the global model sits on one device,
    so a correction to a small model on the same device is never lost: the diagonal of that device is ignored by the
    architectures)."""
    rng = np.random.default_rng(50_000 + 1000 * PATH_INDEX[path] + seed)
    return rng.random((steps, devices, devices)) >= p


def to_gatherer(draws: np.ndarray, gatherer: int) -> np.ndarray:
    """(steps, devices): the message of each device to the gathering device (its own is never lost)."""
    d = draws[:, :, gatherer].copy()
    d[:, gatherer] = True
    return d


def message_draws(seed: int, path: str, steps: int, slots: int, p: float = LOSS_P, devices: int = DEVICES) -> np.ndarray:
    """(steps, slots, devices, devices) bool, True = delivered: one independent draw per message. Slot 0 is exactly
    `link_draws` (so CLS's and CEN's messages to the gathering device, and SNM's summaries to it, use the same draws);
    SNM uses slots 1..R for its exchange rounds and slot R + 1 for the corrections from the gathering device."""
    rng = np.random.default_rng(50_000 + 1000 * PATH_INDEX[path] + seed)
    first = rng.random((steps, devices, devices)) >= p
    rest = rng.random((steps, slots - 1, devices, devices)) >= p
    return np.concatenate([first[:, None], rest], axis=1)
