# Raw data to a central machine, or summaries from the devices: where the bytes cross

Date: 2026-12-19. Issue: [#85](https://github.com/physical-edge-native/phot/issues/85). Written by an AI assistant
(Claude Code). **Status: design record, written before any run; the level-1 choices (Q1–Q6) were decided by the coordinating
agent on issue #85 on 2026-12-19** (all as recommended, with the details noted below). Nothing is run until this record
is merged. Nothing in it claims that
either set-up is better: results that go against a hypothesis are recorded as they are.

## Question

When each device's raw data is heavy (arrays of range zones, depth images, fast sampling), does computing on the device
and sending only a summary send fewer bytes over the radio, and use less energy, than sending all raw data to one central
machine? And where, as the raw data per device grows, do the two cross?

The other end is known from dyne: with one reading per device per step and the split side exchanging field borders every
step, sending everything to a central machine sent fewer bytes (dyne#494, dyne#470, as summarised in issue #85: 512 B per
step for all devices against 690,840 B per step; these figures are taken from the issue text and were not re-checked
here). phot's first comparison already sits on the other side for its own sensors
([results record](../results/2026-12-16-first-comparison-results.md), H2): with changes under 5 mm not sent, the
devices sent 0.9–1.5 kB per step, while the robot's six raw frames alone were 6,336 B.

dyne turns the bytes and instruction counts into energy (dyne#503), from the radio and computation energy it measures on
2026-12-23 (dyne#247). This study provides the bytes, the computation and the accuracy; it states no energy itself.

## Basis

- The first comparison's design record and results: the room, paths, seeds, sensor model, estimators and map-traffic
  rules are reused unchanged ([design record](2026-12-12-first-comparison-perception.md)).
- gal's shared definitions for effect studies (gal `docs/design/2026-12-11-effect-study-definitions.md`, with the
  additions of gal#35/#37 of 2026-12-19). phot's session cannot read gal directly; the text was relayed in full by the
  coordinating agent on issue #85 and is followed here. "Differ" = at least 5 seeds each and per-seed ranges that do not
  overlap; counted measures need no rule.
- No hardware: only dyne#247's measurement day (2026-12-23) is involved, and only on dyne's side.

## Set-ups (same room, paths, seeds, sensors and noise draws)

- **(a) Raw to centre.** Every device sends all its raw readings each step to one central machine, which runs Dyne's
  shape solver on one region and phot's obstacle estimator on all readings, as S1b's cloud does in the first
  comparison. The devices compute nothing.
- **(b) Summary.** Each device runs Dyne's shape solver on its own region (the split of the first comparison's S2, 3 × 3,
  L = 11) and phot's obstacle estimator on its own readings, and sends only a summary: its part of the map as changes
  (rule (b) of the first comparison: above 5 mm, against the value last sent) and its tracks. **(Q1)** The central
  machine merges the devices' tracks by a fixed rule (tracks closer than 0.3 m are one track, at their mean; the rule of
  S3-ii, not tuned). Exchange between neighbouring devices for the map (Dyne's hand-over of rays across region borders)
  is counted as radio bytes too.

Who receives the result (a robot, a display) is the same in both and is not counted: both deliver the same kind of
estimate to the central machine.

## The sweep: raw data per device

Three axes, each from a light end towards a heavy end. Which points are real sensor formats and which are synthetic is
stated per point.

| Axis | Points | Real or synthetic |
|---|---|---|
| Range zones per sensor | 1 (a single-point range sensor), 8 × 8, 16 × 16, 64 × 48, 320 × 240 | 8 × 8: real (the VL53L5CX used in dyne's devices, dyne `docs-site/hardware.md`). 1: real as a class (single-zone range sensors), not checked against a part here. 16 × 16, 64 × 48 and 320 × 240: **synthetic** points on the way to a dense depth image; no specific product is claimed |
| Sensors per device | 1, 6 (the tutorial), 12 | synthetic counts on the tutorial's devices |
| Frame rate | 5, 15 (the tutorial's step), 30 Hz | synthetic |

**The 2D limit (Q2).** The simulator is two-dimensional: a sensor's zones lie in one plane, and every obstacle is full
height. A sensor of R × C zones is therefore simulated as C zones across its field of view, and its R rows count **only
in the bytes and in the per-zone computation**, not in the accuracy (in a 2D room every row would see the same). This is
stated beside every result. A 3D study is out of scope.

**Frame rate (Q3).** One rate is simulated: 15 Hz (one step = 1/15 s). Bytes and computation per second at 5 and 30 Hz
are scaled from it (per step × rate). **Accuracy at other rates is not measured**; motion between frames at other rates
is not simulated.

**Deviation (2026-12-22, before any run; the coordinator's decision on issue #85).** Dyne's shape solver at the pinned
commit (`3e4dfb0`, `crates/sdf2d-grid-actor/src/lib.rs`) accepts at most **64 zones per range frame** and **sensor ids
below 64** (checked: 64 zones run, 65 and more stop the simulator). Two sweep points exceed them: **320 × 240** (320
columns) and **12 sensors per device** (108 sensors). At these two points only the raw bytes are given (exact, from the
format); summary bytes, computation and accuracy are marked **"not simulated (Dyne's limits)"**, and the crossover is
read from the points that run. Every other point runs as recorded. Splitting a wide sensor into several 64-zone frames
does not help, as it meets the sensor limit. Raising both limits is a follow-up for the shape solver's new home, biot
(it moved there on 2026-12-18), after 2027-02-21; it is listed under Limits.

**Deviation (2026-12-22, after the first slice of the zones axis and before any other run; the coordinator's decision
on issue #85).**

- **How R1 is judged.** The first slice (PR #88) showed that in set-up (b) almost all bytes are Dyne's own hand-over
  of rays between regions, which in the 2D simulator grows with a sensor's columns C but not its rows R. R1 is judged
  on the reading consistent with "rows count in bytes": **the exchange × R** (as a 3D room would hand over each row's
  rays). If R1 fails on it, it is recorded as refuted, with the 2D-as-simulated reading beside it, labelled.
- **A second summary set-up, (b′): devices keep their own rays.** Each device runs Dyne's shape solver alone, on one
  region covering the whole room, from its own six sensors only, so nothing is handed over between devices. It sends
  the central machine the map changes above 5 mm for the grid points in its own area (the points nearer to it than to
  any other device, its Voronoi cell among the nine devices, so that no area is left without an owner) and its tracks
  (merged at the centre by the 0.3 m rule of Q1). The central machine's map is the devices' areas put together. Area
  that a device's sensors do not see stays unobserved there, even if a neighbour sees it; this is part of the result.
  It needs no change to Dyne. The computation of each device covers the whole room (as simulated), which overstates
  what a device would need for its own area; this is stated beside the results.
- **R1′ (bytes, b′).** (b′)'s total bytes per step are lower than (a)'s at 8 × 8 and higher at one reading, under
  "differ", at 6 sensors per device and 15 Hz, Dyne's wire format, rows counted in bytes. (b′) does not re-judge R1.
  R2 and R3 are reported for (b′) too, with the same rules.

## Encoding of raw data (Q4)

- **Dyne's wire format** (the format the devices use): a 24-byte header, 8 bytes, then 16 bytes per zone (as in S1b:
  1,056 B for 64 zones).
- **A compact encoding** as a sensitivity point: 2 bytes per zone (distance in millimetres) and the same 32-byte
  header, since 16 bytes per zone overstates what a dense depth image would cost.

Both are reported; the crossover is read for each. Summaries use the first comparison's encoding (8 bytes per map point
and an 8-byte header; 20 bytes per track).

## Measures

| Measure | Definition |
|---|---|
| Radio bytes (D, counted) | per step and per second, per device (largest) and in total, split into device → centre and device ↔ device; each link's bytes with its length in metres (devices and centre at stated positions: the centre at the room's centre), as gal's measure D asks when devices have positions |
| Computation (C, counted) | instructions per step (wasmi fuel, rustc 1.97.0 as pinned in CI) for Dyne's shape solver, and phot's estimator operations (counters checked against formulas), per device (largest) and at the centre, as gal defines (total / central part / largest edge device) |
| Accuracy lost by the summary (Q, measured) | against the true room and the true positions: shape error (95th percentile within 1 m of the robot's paths, at observed points) and obstacle position error (95th percentile, missed share), for (a) and (b), and (b) − (a) |
| Delay (L, counted in steps) | in steps, from a change (a disc moving, the box moving) to the central estimate reflecting it, as in the first comparison |
| Blind spots (B, measured) | as in the first comparison, for (a) and (b) |
| Crossover | the raw size per device at which (a)'s and (b)'s total bytes per step are equal, by linear interpolation between the two sweep points that bracket it, read for each axis and encoding |

Not reported here, with the reason (gal, section 4): **R** (robustness under loss, delay and a device stopping) and
**M** (delay margin): the first comparison's failure and delay results stand, and loss is not simulated in this study;
**K** (reach of one device stopping): counted from the set-ups' dependency graph and reported in one line, not swept;
**T** (training): no learned parts; **G** (GPU): no GPU part; **E** (energy): computed by dyne from this study's bytes and
instructions (dyne#503), not here; **P** (price): not agreed.

## Hypotheses (each can fail; a failed one is a result)

- **R1 (bytes).** (a)'s bytes grow linearly with the raw size per device, while (b)'s depend on how much the room and
  the obstacles change, not on the raw size; so the two cross, and **the crossover lies between one reading per device
  and the 8 × 8 sensor** at 6 sensors per device and 15 Hz. (If (b) is already above (a) at 8 × 8, or below at one
  reading, R1 fails as stated.)
- **R2 (accuracy).** (b)'s map error is at most 5 mm worse than (a)'s at every observed point (by the tolerance) and its
  obstacle error is not worse under "differ".
- **R3 (computation, where the devices may be worse).** (b)'s largest device computes more per step than any device in
  (a) (which computes nothing); stated with its size, beside the bytes it saves.

## Pass conditions (proposed; level 1, Q5)

- "Differ" as gal defines; 10 seeds; three paths; the static, discs and moved-box scenarios.
- R1 passes when (b)'s total bytes per step are lower than (a)'s at 8 × 8 and higher at one reading, both under
  "differ", at 6 sensors per device and 15 Hz, with Dyne's wire format; the same is reported for the compact encoding.
- R2 and R3 by the first comparison's rules (direction under "differ" in every scenario).

## What is handed to dyne (Q6)

A CSV next to the table, regenerated in CI, with one row per sweep point and set-up, and the units in its header row:
**R**, raw bytes per device per step (B); **S**, summary bytes per device per step (B); **k**, instructions per step per
device and at the centre (and instructions per raw byte, instructions ÷ R) (count); the estimation error (shape and
obstacle 95th percentiles, m); plus the axis values (zones, sensors per device, rate in Hz) and the encoding. dyne#503
multiplies them by its measured energies; its inputs and placeholders are on dyne#503 (comment 7860982295).

## Limits

Two sweep points not simulated (320 × 240 and 12 sensors per device; see the deviation above): raising the shape solver's limits of 64 zones per frame and 64 sensors is a follow-up in biot after 2027-02-21. 2D room (rows count in bytes, not accuracy); one simulated frame rate; no radio loss or collisions; one central
machine; devices placed as in the tutorial; Dyne's shape solver and phot's estimator only (no learned or camera models:
those are comparison baselines until 2027-02-21, pena-meta `decisions/2026-12-18-training-and-foundation-models.md`).

## Dates

Design record by 2026-12-26 (this draft: 2026-12-19); results by 2027-01-17.
