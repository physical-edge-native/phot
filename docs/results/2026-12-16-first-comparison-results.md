# Results of the first comparison: robot alone, devices in the space, and both

Date: 2026-12-16, updated 2026-12-25 with the studies run since (issue
[#108](https://github.com/physical-edge-native/phot/issues/108)). Issue: [#72](https://github.com/physical-edge-native/phot/issues/72). Written by an AI assistant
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

## Studies added since 2026-12-16

Each study had its definition and hypotheses fixed in a design record before it was run; the verdicts below are those
of its table, under the same rule (at least 5 seeds each, per-seed ranges that do not overlap). "Missed share" is the
share of steps with a disc within 1 m of the robot for which the robot has no estimate within 0.5 m of it.

### Message loss on the links to the robot ([loss-sweep.md](loss-sweep.md))

Each message to the robot is lost independently with probability p = 0, 10, 20 or 30 %; the robot keeps the last
estimate it received. Discs scenario, at d = 0 and 2 steps.

- **L1 fails in its first part.** Only S1b's missed share rises and differs (at 30 %: 0.271–0.385 at d = 0, against
  0.000–0.175 without loss). S2's (0.000–0.021) and S3-ii's (0.000–0.129) do not differ from their values without
  loss. S1a and S3-i receive no estimate over the link during the run, so loss cannot reach them.
- **L1's second part (least in S3-i) is not shown.** S3-i is lower than S1b and differs; against S1a, S2 and S3-ii
  no difference is shown.
- The 95th-percentile error of the obstacle estimates differs from its value without loss in no set-up.

### Loss in bursts ([bursty-loss.md](bursty-loss.md), [bursty-loss-fixed.md](bursty-loss-fixed.md))

Losses come in bursts (a two-state model) of mean 3 or 10 messages, at the same average loss; in the second run each
path, seed and link loses exactly the same share, so only the burst length changes.

- **No burst setting differs** from independent (or isolated) losses, in any set-up or measure. B1 and F1 hold for
  bursts of 3 only in the weak sense ("no difference shown"); the parts that expected bursts of 10, or a higher
  95th-percentile obstacle error with bursts of 3 (B2, F2), are not shown.
- Descriptive only, not a difference under the rule: the worst seed moves with the burst length. At 30 % with the
  share held fixed, S2's largest missed share over the seeds goes 0.009 → 0.012 → 0.066 (isolated → bursts of 3 →
  bursts of 10), S1b's 0.427 → 0.479 → 0.498.

### A region of the devices failing in S2 ([s2-failure.md](s2-failure.md))

Each region of Dyne's 3 × 3 split fails in turn, with the sensors inside it, at robot step 60. A failure is a
region with its sensors, not one named device: three regions hold no sensors, one holds three devices' sensors.

- **Where the devices' set-up is worse.** The failed region is left empty in Dyne's map, and phot reads it as solid.
  For the regions holding sensors, the share of the area within 1 m that is not observed reaches 0.363 (region 4),
  and the missed share of disc-steps within 1 m reaches 0.355 (region 4) and 0.293 (region 1), against 0.000 without a failure.
- A region with no sensors loses only computation, yet the 95th-percentile shape error within 1 m of the robot
  (scored at observed points only) can grow: up to 0.27 m (region 0), against 0.019 m without a failure.
- If the link to the robot is lost, the robot in S2 has nothing of its own: every disc-step near it is missed (by
  construction, not simulated). In S1a and S3 the robot keeps its own sensors.

### Devices coming back in S2 ([s2-rejoin.md](s2-rejoin.md))

The failed region's sensors come back at robot step 120, for phot's obstacle estimator and the blind share.

- **J1 holds in all six regions with sensors, in the weak sense:** with the map restored at rejoin (a best-case
  bound), the missed share after rejoin shows no difference from the run without a failure.
- **J2 is not shown:** with the map as Dyne leaves it (the region still empty), many seeds have no disc near the
  region and miss nothing, so the ranges overlap at 0. Pooled over the seeds (descriptive), the missed share after
  rejoin is 0.192 (region 1) and 0.311 (region 4) with the map left empty, against 0.017 and 0.015 with it restored.
  Only 344 disc-steps near the robot fall after rejoin in all.

### Raw data to a central machine or summaries from the devices ([crossover-summary.md](crossover-summary.md))

A separate study (its own [design record](../design/2026-12-19-raw-or-summary-crossover.md)): (a) every device
sends its raw readings to one central machine; (b) the devices run Dyne's split shape solver and exchange rays
between regions; (b′) each device maps only its own rays and sends a summary. Bytes are counted for all nine devices
per step, along the number of zones per sensor.

- **R1 is refuted** as written: counting the exchange once per row of zones, (b) sends more than (a) both at one zone
  and at 8 × 8 (252,805 against 57,024 bytes per step); Dyne's hand-over of rays carries almost all of (b)'s bytes.
  Read as simulated in 2D, (b) is lower at 8 × 8 (31,969 bytes).
- **R1′ is refuted:** (b′) is lower than (a) at every simulated point (265 against 57,024 bytes at 8 × 8), so there
  is no crossover in this range.
- **R2 fails** for both summaries at one zone (more discs missed on every path), and for (b′) also at 48 × 64 (its
  95th-percentile shape error of the map is 11 mm above (a)'s).
- **R3 holds:** (a)'s devices compute nothing; (b)'s largest device runs 0.9–25.6 million instructions per step,
  (b′)'s 6.8–12.0 million.
- After the box is moved (at 48 × 64 zones), (b′) never makes half of its new place solid within the run; (a) does so after 19 steps
  and (b) after 29 ([crossover-box.md](crossover-box.md)).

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
- **The link is simulated** as a fixed delay of d steps (M4) with message loss, independent or in bursts, and no
  bandwidth limit; the devices' hand-over to the robot in S2 and S3 at d = 0 is ideal. The loss models are not
  fitted to a measured network.
- **Devices failing and coming back** are measured for S2 only, as a region of Dyne's split with its sensors, at one
  failure step and with Dyne's default detection. They cannot yet be run with moving sensors in Dyne's simulator
  (dyne#373), so S1 and S3 are not covered. The shape map's own rejoin is not covered either: the shape solver (now
  in biot) does not yet accept a rejoin in Dyne's simulator (biot#4).
- **GPU time** for S1a is not given: the GPU's peak rate (M4) has not been supplied.
- The robot's position is known; the room is 2D; all values are from simulation, not hardware.
