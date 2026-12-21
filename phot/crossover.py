"""Counted bytes for the raw-or-summary study (issue #85; design record docs/design/2026-12-19-raw-or-summary-crossover.md).

Written by an AI assistant (Claude Code). Only formulas of the formats are here; nothing is simulated.

- Raw frames, two encodings (Q4): Dyne's wire format (24-byte header, 8 bytes of count and columns, 16 bytes per zone;
  1,056 B for 64 zones, as in S1b) and a compact one (the same 32 bytes, then 2 bytes per zone: millimetres).
- Summaries: the first comparison's encoding, an 8-byte header per message, 8 bytes per map point (float32 distance and
  a 4-byte index) and 20 bytes per track (x, y, vx, vy, r as float32).
"""

from __future__ import annotations

from dataclasses import dataclass

FRAME_HEADER_B = 24 + 8
BYTES_PER_ZONE = {"dyne-wire": 16, "compact": 2}
MSG_HEADER_B = 8
MAP_POINT_B = 8
TRACK_B = 20


@dataclass(frozen=True)
class SweepPoint:
    """One point of the sweep: zones per sensor as rows x columns, sensors per device, frame rate in Hz."""

    rows: int
    cols: int
    sensors: int
    rate_hz: float

    @property
    def zones(self) -> int:
        return self.rows * self.cols


def frame_bytes(zones: int, encoding: str) -> int:
    """Bytes of one range frame of `zones` zones."""
    return FRAME_HEADER_B + BYTES_PER_ZONE[encoding] * zones


def raw_bytes_per_device(p: SweepPoint, encoding: str) -> int:
    """R: one device's raw bytes per step (all its sensors' frames)."""
    return p.sensors * frame_bytes(p.zones, encoding)


def summary_bytes(map_points: int, tracks: int) -> int:
    """S for one message: map points changed above the tolerance and the device's tracks."""
    return MSG_HEADER_B + MAP_POINT_B * map_points + TRACK_B * tracks


def per_second(bytes_per_step: float, rate_hz: float) -> float:
    """Q3: one rate (15 Hz) is simulated; per-second figures at other rates are bytes per step x rate."""
    return bytes_per_step * rate_hz


# The sweep of the design record. `simulated` is False at the two points beyond Dyne's shape solver (64 zones per frame,
# sensor ids below 64): only raw bytes are given there (deviation of 2026-12-22).
DEVICES = 9
MAX_ZONES_PER_FRAME = 64
MAX_SENSORS = 64


def simulated(p: SweepPoint) -> bool:
    return p.cols <= MAX_ZONES_PER_FRAME and p.sensors * DEVICES <= MAX_SENSORS


ZONE_POINTS = [(1, 1), (8, 8), (16, 16), (48, 64), (240, 320)]  # rows x columns
SENSOR_POINTS = [1, 6, 12]
RATE_POINTS = [5.0, 15.0, 30.0]
