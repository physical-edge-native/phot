"""Inputs of the settings in which CEN sends less (design record, section 5), made from the stored readings.

- `change`: a zone is sent only when its value changed by more than CHANGE_MM since it was last sent, or it gained or
  lost a target; the gathering device holds the last value sent. The first frame of an episode is sent whole.
  Returns the readings as the gathering device holds them, and the number of changed zones per device per step.
- `zones16`: each group of 4 neighbouring zones (the planar sensor's 64 zones are one row, so the record's "2 x 2
  block" is read as 4 neighbours in the row) becomes the smallest valid distance in the group (0 if none).
  The static map's expected distances are reduced the same way.

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

import numpy as np

CHANGE_MM = 5


def change_rule(readings: np.ndarray, devices: int = 9, per_device: int = 6):
    T, S, Z = readings.shape
    held = np.empty_like(readings)
    counts = np.zeros((T, devices), dtype=np.int64)
    held[0] = readings[0]
    counts[0] = per_device * Z
    for k in range(1, T):
        new = readings[k].astype(np.int64)
        old = held[k - 1].astype(np.int64)
        send = (np.abs(new - old) > CHANGE_MM) | ((new == 0) != (old == 0))
        held[k] = np.where(send, readings[k], held[k - 1])
        counts[k] = send.reshape(devices, per_device * Z).sum(axis=1)
    return held, counts


def min_valid_groups(a: np.ndarray, group: int = 4) -> np.ndarray:
    """Along the last axis, groups of `group` zones to their smallest non-zero value (0 if all are 0)."""
    sh = a.shape[:-1] + (a.shape[-1] // group, group)
    g = a.reshape(sh).astype(np.int64)
    g = np.where(g == 0, np.iinfo(np.int64).max, g)
    m = g.min(axis=-1)
    return np.where(m == np.iinfo(np.int64).max, 0, m).astype(a.dtype)
