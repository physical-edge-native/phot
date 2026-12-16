# Results of the first comparison: robot alone, devices in the space, and both

Date: 2026-12-16. Issue: [#72](https://github.com/physical-edge-native/phot/issues/72). Written by an AI assistant
(Claude Code). Design, hypotheses and pass conditions: [the design record](../design/2026-12-12-first-comparison-perception.md).
Instruction counts are those of the dyne pin `3e4dfb0` (issue #76; at the earlier pin `2313fb6` they were about 4–6 %
higher, with the same maps). The verdicts below come from [comparison.md](comparison.md), which CI regenerates from the per-seed statistics; the
numbers come from the tables listed in [README.md](README.md). Nothing here is a new measurement.

## What was compared

One room (Dyne's furnished tutorial room, 3.6 m × 2.7 m), one robot (a disc of radius 0.15 m at 0.3 m/s) on three
fixed paths, three scenarios (static room; one or two moving discs of a person's size; a box moved during the run),
10 seeds each. The same sensor types and models everywhere: planar range sensors (64 zones, 60°, 4 m, 2 mm noise)
and thermometers; no cameras. Three set-ups:

- **S1, robot alone:** six range sensors and one thermometer on the robot. S1a computes on the robot; S1b in the
  cloud, with the robot receiving the estimate d = 2, 3, 9 or 12 steps later (1 step = 1/15 s). Two starts: an
  empty map (cold start) and a map from the robot's own earlier pass along the same path (second pass).
- **S2, devices in the space alone:** nine devices with six range sensors each and twelve thermometers; Dyne's shape
  and heat solvers on the devices; phot's obstacle estimator on one gathering device.
- **S3, both:** the devices' map and field (as S2); the robot tracks obstacles with its own sensors (S3-i), or also
  uses the devices' tracks beyond 0.5 m (S3-ii). Reported at d = 0 (ideal) and at S1b's delays.

Each sensor received the same noise draws in every set-up, so the set-ups are paired.

## Verdicts (gal's rule: "differ" only when per-seed ranges do not overlap, at least 5 seeds each)

| Hypothesis | Verdict | In short |
|---|---|---|
| H1: the robot computes less in S3 than in S1a | **passes** for the shape solver; **no difference shown** for the obstacle estimator | S3's robot runs no shape solver (S1a: 10.3–11.4 million instructions per step). Its estimator work overlaps with S1a's across seeds |
| H2: S2 sends less to the robot than S1b sends up | **fails** under rule (a); **passes** under rule (b) | Counting every map change, S2 sends about 94 kB per step against S1b's 6,336 bytes; counting changes above 5 mm, 0.9–1.5 kB |
| H3: fewer blind spots near the robot in S3 than in S1 and S2 | **no difference shown** | S3 is lower in 88 of 99 cases, but with moving discs its range overlaps S2's (and on some paths S1's) |
| H4: longer delay for discs in S2 than in S1a (where the space was expected to be worse) | **no difference shown** | Per-seed maximum delays overlap: S2 0–24 steps, S1a 0–19 |
| H5: the largest edge device fits the ESP32 board | **fails** | Dyne's shape solver declares 8,704 KiB of memory; the ESP32 can use 4,096 KiB |
| H6: S3's obstacle accuracy is not worse than S1a's | **no difference shown** (no case where S3 is worse) | The ranges overlap in all 24 cases |

## Where the set-ups with devices in the space (PENA's) are worse

- **Memory (H5).** As measured, Dyne's shape solver does not fit the board Dyne's firmware targets, whichever split
  is used: its linear memory is the same 8,704 KiB on every device. This is the clearest negative result.
- **Data when every map change is sent (H2, rule (a)).** Dyne's map changes slightly at almost every point every
  step, so sending every change costs about 94 kB per step, 15 times what S1b sends up. Only a tolerance (rule (b),
  5 mm, fixed before running) brings it below S1b. Sending the map once, as the first S2 table assumed, is not the
  same rule and is not used for H2.
- **Obstacle accuracy from the devices.** S2's tracks have a 95th-percentile error of 0.25–0.29 m (S1a: 0.06–0.34 m;
  S3-i: as S1a). S3-ii, which takes the devices' tracks beyond 0.5 m, halves the share of missed discs on two
  paths (P1 0.060 → 0.029, P2 0.033 → 0.016) but its 95th-percentile error rises to 0.18–0.26 m. On P3 it gains
  nothing and its longest delay grows to 24 steps.
- **Shape accuracy bound.** No set-up meets the 2 cm bound on the 95th-percentile shape error near the robot in every
  case: S2 (and so S3) reaches 2.0–2.5 cm, S1's second pass 2.4–2.8 cm, S1's cold start 4.2–5.3 cm. The moved box
  is never re-mapped within the run by the robot alone; the devices make half its new place solid after 29 steps.

## Where they are better

- **The robot's own computation (H1).** In S3 the robot runs no shape solver; this removes 10.3–11.4 million
  instructions per step (S1a), at the price of the devices' work (S2: 19.1 million on the busiest device at 3 × 3)
  and of the data in H2.
- **Field near the robot.** Over the free area within 1 m, the devices' heat model (S2, S3) has a median error of
  0.22–0.24 °C, against 0.64–1.57 °C for the robot's own reading held constant (S1). At the robot's own position S1
  is better by construction.
- **Blind spots.** With the devices, the blind share within 1 m stays at most 0.09–0.27 (S2) and 0.09–0.17 (S3),
  while a disc next to the robot hides almost all of its own view (S1: up to 0.97–1.00). Under gal's rule this is
  not "differ" in every case (H3), because the per-seed means overlap with discs.
- **Delay through a link.** At equal link delay, S3-i keeps its obstacle accuracy (the robot tracks with its own
  sensors), while S1b's 95th-percentile error grows to 0.38–0.49 m at d = 9 and 12.

## How to read the verdicts

- Measures that do not depend on the seed (map bytes, the shape solver's instructions, blind share in the static
  room) have a range of one value, so "differ" reduces to a strict inequality and even a very small difference
  counts. The size of each difference is in [comparison.md](comparison.md) beside the verdict.
- The per-seed statistic of each measure is the tables' statistic computed per seed; it was chosen after the
  aggregate tables were seen.
- With 10 seeds and one or two discs, many disc measures overlap across seeds; "no difference shown" is not "the
  same".
- The committed comparison is the one CI produces on Linux, macOS and Windows, which agree. On some other machines
  a few blind-share ranges differ in the 4th significant digit (the C maths library's sine and cosine can differ in
  the last bit by processor, and a ray can end exactly on a cell boundary); no verdict depends on it.

## Limits

- **No tuning.** The estimator's parameters are those fixed before the first measurement; no set-up was tuned.
- **The robot sends nothing in S3.** Its readings do not improve the devices' map; a variant where they do is left
  for its own issue.
- **The link is simulated** as a fixed delay of d steps (M4), with no loss or bandwidth limit, and the devices'
  hand-over to the robot in S2 and S3 at d = 0 is ideal.
- **Devices failing or rejoining** cannot yet be run together with moving sensors in Dyne's simulator (dyne#373), so
  the failure measure is not in this comparison for S1 and S3.
- **GPU time** for S1a is not given: the GPU's peak rate (M4) has not been supplied.
- The robot's position is known; the room is 2D; all values are from simulation, not hardware.
