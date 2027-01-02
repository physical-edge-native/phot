"""Traffic per step, as two amounts (design record, section 5). Counts in bytes, from the formats the record fixes.

- Raw readings: one 16-bit distance per zone (0 = no target), only the current step.
- SNM's messages, summaries and corrections: 32-bit floats.
- Every message: Dyne's wire format v2 header of 24 bytes (dyne `docs/research/2026-12-07-direct-radio-links.md`).
- Output to the robot: the same obstacle list for every architecture, two 32-bit floats per obstacle.

"Divided" is what crosses between devices as the architecture runs; "gathered" is computed, never sent: the traffic if
the same computation ran on one device (all raw readings to it, plus the output).

Written by an AI assistant (Claude Code).
"""

from __future__ import annotations

from dataclasses import dataclass

HEADER = 24
RAW_ZONE = 2
FLOAT = 4
OBSTACLE = 2 * FLOAT


def raw_message(sensors: int, zones: int) -> int:
    return HEADER + sensors * zones * RAW_ZONE


def output_bytes(n_obstacles: int) -> int:
    return HEADER + OBSTACLE * n_obstacles


@dataclass(frozen=True)
class Traffic:
    raw_sensor: int
    interface: int
    summary: int
    output: int

    @property
    def divided(self) -> int:
        return self.raw_sensor + self.interface + self.summary + self.output


def central(devices: int, sensors_per_device: int, zones: int, n_obstacles: int) -> Traffic:
    """CEN or CLS: every device sends its raw readings to the gathering device."""
    return Traffic(devices * raw_message(sensors_per_device, zones), 0, 0, output_bytes(n_obstacles))


def central_changed(changed_per_device, n_obstacles: int) -> Traffic:
    """CEN with the change rule: one message per device per step carrying (1-byte zone index, 16-bit value) per zone
    that changed by more than the threshold since it was last sent. The zone index is 1 byte, so a sensor has at most
    256 zones; the sensor is implied by a fixed order inside the message (each of the six sensors' entries are
    preceded by a 1-byte count)."""
    raw = sum(HEADER + 6 + 3 * int(k) for k in changed_per_device)
    return Traffic(raw, 0, 0, output_bytes(n_obstacles))


def structure_native(edges: int, rounds: int, m: int, s: int, c: int, devices: int, n_obstacles: int) -> Traffic:
    """SNM: R rounds of m floats each way on every neighbour pair; one summary up and one correction down per device."""
    interface = 2 * rounds * edges * (HEADER + FLOAT * m)
    summary = devices * (HEADER + FLOAT * s) + devices * (HEADER + FLOAT * c)
    return Traffic(0, interface, summary, output_bytes(n_obstacles))


def gathered(devices: int, sensors_per_device: int, zones: int, n_obstacles: int) -> int:
    """The same computation on one device: all raw readings to it, plus the output (computed, never sent)."""
    return devices * raw_message(sensors_per_device, zones) + output_bytes(n_obstacles)
