# First effect study: perception on the robot, in the space, or shared

Date: 2026-12-12. Issue: [#17](https://github.com/physical-edge-native/phot/issues/17). Written by an AI assistant
(Claude Code). **Status: design record; hypotheses and pass conditions decided by the maintainer on 2026-12-13**
(issue #17, decisions M1–M6, relayed by the coordinating agent). Of M4, the cloud-link figures of S1b were agreed
on 2026-12-13 (see "Assumptions"); the GPU figures of S1a are still to be proposed and agreed before use. Nothing in
this record claims that any set-up, PENA's included, is better; where computing in the space is worse is part of the
result.

## Basis

- Maintainer's decisions of 2026-12-11, pena-meta `decisions/2026-12-11-dyne-as-partitioning-library.md` and
  `decisions/2026-12-11-effect-studies-first-comparisons.md`: one first comparison, in simulation, CPU only, no
  hardware, results by the end of January 2027.
- The maintainer's decision on vision, pena-meta `decisions/2026-12-11-vision.md` (relayed in issue #2): the set-ups
  being compared use the same sensors; no camera in this comparison, and that is not a claim of PENA.
- The maintainer's decision on training and foundation models, pena-meta
  `decisions/2026-12-18-training-and-foundation-models.md` (added 2026-12-18, issue #83): vision-language models and
  image models such as SAM count as observation models. Until 2027-02-21 they are only baselines that other models are
  compared with, not something to split; after that date, a split that follows the placement (each camera's image
  encoded near that camera, the encodings combined centrally) is a candidate study for phot. Large language models are
  out of scope. This first comparison uses no camera, so nothing in it changes.
- gal's shared definitions for effect studies, decided by the maintainer in gal PR #18 (relayed by the coordinating
  agent in its comments of 2026-12-12). They are summarised where they are used below.
- The design in section 3 of the research note
  ([`../research/2026-12-02-state-of-the-field-and-first-comparison.md`](../research/2026-12-02-state-of-the-field-and-first-comparison.md)),
  with the coordinator's answers Q1–Q4 of 2026-12-11 (issue #2).

## Set-ups

| Set-up | Sensors used | Where the estimate is computed | Sent over a network |
|---|---|---|---|
| S1a robot alone, on-board GPU | the robot's | on the robot | nothing |
| S1b robot alone, cloud | the robot's | in the cloud | robot's raw readings up, estimate down |
| S2 space alone | the devices' in the space | on the devices, each on its own region, exchanging region edges with neighbours (as in Dyne) | estimate to the robot |
| S3-i shared | both | devices: room shape, field, moved furniture; robot: obstacles near it | devices' estimate to the robot; robot's readings stay on it |
| S3-ii shared | both | devices also track moving obstacles; robot keeps a short-range check | as S3-i, plus the obstacle list |

Offloading the robot's own readings to the devices is left out as a point covered by existing work (note,
section 2.5), not because it is worse.

## Room, robot, sensors and scenarios

- **Room:** Dyne's room tutorial room, `crates/dyne-sim2d/scenes/room6.txt` (3.6 m × 2.7 m; a desk, a bed, a
  bookshelf), at a pinned dyne commit (proposal for pena-meta in issue #2). Its walls and furniture are the ground
  truth for shape. When the digital twin moves out of dyne into its own repository (named biot by the maintainer on
  2026-12-12), the scenes and solvers used here may move with it; phot's pin then moves in its own issue.
- **Devices in the space:** as in the tutorial, nine devices with six distance sensors each and one thermometer, plus
  three wall thermometers. IMUs on movable furniture, to detect that it moved (Q3).
- **Robot:** a disc that follows fixed paths through the free space at a fixed speed; three paths, chosen and
  written down before measuring. Its control is not compared.
- **Sensors, same kinds everywhere:** planar range sensors modelled as in Dyne's simulator (a number of zones over a
  field of view, Gaussian range noise), thermometers and IMUs. The robot carries the same range-sensor model as the
  devices (proposed: six sensors around its body, as on one device). Parameters (zones, field of view, range, rate,
  noise) are those of the tutorial unless stated.
- **Scenarios (Q1):** (1) the static room, the base case; (2) the static room with one or two moving discs of a
  person's size and walking speed on seeded paths; (3) a box moved during the run, from Dyne's scenes
  `room6_move.txt` and `room6_carry.txt`.
- **Field:** the tutorial's made-up temperature field is the ground truth for "nearby physical fields".
- **Seeds** vary sensor noise and moving-disc paths: **10 seeds** per set-up and scenario (M1, decided 2026-12-13;
  gal requires at least 5 for any "differ").

## Robot paths (fixed 2026-12-16, before any measurement; issue #46)

The robot is a disc of radius **0.15 m** moving at **0.3 m/s**, one step every 1/15 s (the sensors' frame rate in
Dyne's scenes), along three polylines in the tutorial room. They are stored in `scenarios/paths.json` and checked by
`scripts/check_paths.py` in CI.

| Path | Vertices (m) | Length | Steps | Covers |
|---|---|---|---|---|
| P1 | (0.3, 1.45) → (1.85, 1.45) → (1.85, 1.25) → (2.4, 1.25) | 2.30 m | 116 | the middle of the room, west to east, between the two rows of devices |
| P2 | (0.3, 0.75) → (1.75, 0.75) → (1.75, 2.2) | 2.90 m | 147 | past the desk, then north towards the bookshelf side |
| P3 | (1.35, 0.3) → (2.4, 0.3) → (2.4, 1.2) → (1.75, 1.3) | 2.61 m | 132 | the south-east corner between the desk and the bed, then back |

Every point of every path keeps at least 0.20 m from walls and furniture (robot radius plus 5 cm) and 0.25 m from
every device in the space (the 9 sensor devices and the 3 wall thermometers, taken as points; robot radius plus
10 cm). The strip north of the bed is not used: devices stand along it, and no path through it keeps these
clearances. Turns at the vertices are instantaneous, since the robot's control is not compared.

## Moving-obstacle scenarios (fixed 2026-12-16, before any measurement; issue #48)

Stored in `scenarios/obstacles.json`, generated by `phot/scenarios.py` and checked by `scripts/check_scenarios.py` in
CI. Each scenario runs for 150 steps (10 s) with the 10 seeds of M1.

- **static:** the tutorial room as it is.
- **discs:** seeds 0–4 have one disc, seeds 5–9 two. A disc has radius 0.2 m (about the footprint of a person) and
  walks at 0.6 m/s along six waypoints drawn by its seed from a 5 cm grid of the free floor, stopping at the last
  one. Every point of every disc's path keeps at least 0.25 m from walls and furniture and 0.30 m from the 12
  devices. A disc may cross the robot's path; the robot does not react (its control is not compared).
- **moved box:** a 0.30 m × 0.20 m box (a cardboard box) starts north of the bed at (2.65–2.95, 2.00–2.20) m and is
  moved instantly to the north-west corner at (0.30–0.60, 2.00–2.20) m at step 60 (4 s). Both places keep at least
  0.15 m from the robot's three paths (beyond its radius) and 0.05 m from the devices. A place between paths P1
  and P2 was tried first and left out: the strip between them is too narrow for a box with that clearance.

## S1 details (fixed 2026-12-16, before any S1 measurement; issue #62)

Level-1 choices, taken with the recommendations of issue #62 (the coordinator can overrule them there before S1 is
measured; any change after measuring is dated and kept beside the original, as for the moved box).

- **Sensors and scene.** The robot carries six range sensors at its centre, evenly spaced in yaw from its heading
  (`phot.sensors.robot_sensor_poses`), with the devices' model (64 zones, 60°, 4 m, 2 mm). Its own disc is left out
  of its own rays (in S2 the devices do see it). Dyne's shape solver runs on one region (1 × 1) with the six sensors
  as `movesensor` lines, one pose per step; Dyne's scene for S1 has no device sensors.
- **What the robot knows at the start (Q1).** Main row **(A) cold start**: the map holds only what the robot's own
  sensors have seen along the path so far. Second row **(B) second pass**: the robot runs the same path twice; only
  the second pass is scored, so the map starts from its own first pass (S2's counterpart is the tutorial's 40
  warm-up steps). A map given from outside is not "robot alone" and is left out. Shape error is scored, as in S2,
  at observed grid points only; beside it, the share of the free area within 1.0 m that the map has not yet
  observed is reported, so a cold start is not flattered by scoring only what it has seen.
- **Field (Q2).** The robot alone has one thermometer, on itself; its estimate at its own position is its own
  reading, with the tutorial's thermometer error (normal, σ 0.1 °C, rounded to 0.01 °C; seeded per seed). The
  field measure as fixed (error at the robot's position) therefore favours S1 by construction; this is stated beside
  the number, and the measure is not changed. Thermometer response time is not modelled (a limit).
- **Field near the robot (added 2026-12-16 by the coordinator's decision on issue #62, before it was measured in any
  set-up).** For every set-up (S1, S2, S3) and unchanged between them: absolute temperature error at the free grid
  points (2.5 cm grid, true signed distance > 0) within 1.0 m of the robot, the radius used for blind share; median
  and 95th percentile along the path. S2 and S3 use their field estimate at those points; in S1 the robot
  extrapolates from its own reading by the simplest rule, **its reading of that step held constant** over the
  points. The measure at the robot's own position is kept beside it.
- **Equal sensor conditions (pena-meta decision of 2026-12-11 on vision).** In S1 the robot carries six planar range
  sensors and one thermometer, no camera; S1 and S2 use the same sensor types and the same models (range: 64 zones,
  60°, 4 m, 2 mm noise; thermometer: σ 0.1 °C, rounded to 0.01 °C). Only their number and placement differ.
- **Data sent in S1b (Q3).** Up: the robot's raw frames in Dyne's wire format (24-byte header, 8 bytes, then 16
  bytes per zone: 1,056 bytes per sensor frame, 6,336 bytes per step). Down: the obstacle list in S2's format
  (8-byte header, 20 bytes per track) plus the map points that changed since the last step (4 bytes float32 and a
  4-byte index each). S1a sends nothing.
- **Delay in S1b.** The robot uses the cloud's estimate of step k − d, with d from M4 (2 and 3 steps in the main
  cases, 9 and 12 in the stress cases); the delay measures count from the change to the estimate reaching the robot.
- **Scenarios.** As in S2: the map for the static and discs scenarios is computed without the discs (Dyne's scene
  has no moving discs); in the moved-box scenario Dyne's scene has the box, which moves at robot step 60.
- **Computation (central part = the robot in S1a, the cloud in S1b).** Dyne's shape solver: instructions per step
  from `--perf-log` (rustc pinned as in S2's cost table); phot's obstacle estimator: the counters of issue #60.

## S3 details (fixed 2026-12-16, before any S3 measurement; issue #69)

Level-1 choices: the recommendations of issue #69, with the coordinator's decision there (Q1–Q4 agreed; Q5 changed
as below), all fixed before S3 is measured. Paths, scenarios, seeds and measures as in S1 and S2; the robot's sensors as in S1, the devices' as in S2.

- **Room shape (Q1).** The devices' map only, exactly as in S2; the robot computes no shape. Fusing the robot's
  readings into the devices' map would need a method that no set-up has yet.
- **Obstacles, S3-i (Q2).** The robot runs phot's estimator on its own six sensors, with the devices' map as the
  free-space reference.
- **Obstacles, S3-ii (Q3).** The devices run the estimator on their 54 sensors and send their tracks, as in S2; the
  robot runs the same estimator on its own readings within 0.5 m of its centre (half the 1.0 m radius of the
  measures). The robot's estimate is its own tracks, plus the devices' tracks farther than 0.3 m from every one of
  its own tracks (a fixed rule, not tuned).
- **Field (Q4).** The devices' field, as in S2, so S3's field is the same as S2's by construction; the robot's own
  thermometer is not fused (a limit: no method for a moving thermometer yet).
- **Delay (Q5, changed by the coordinator).** S3 is reported at d = 0, labelled **ideal** (the devices' estimate
  reaches the robot in the same step, the most favourable case for S3), and at the same d values and link model as
  S1b (d = 2, 3, 9, 12 steps, M4): at robot step k the robot has the devices' map, tracks and rays of step k − d
  and its own of step k. Before step d it has only what the devices sent before the run (the map, as in S2) and its
  own readings. H2 and H3 compare S3 with S1b only at equal d.
- **Blind spots (Q5).** Free cells within 1.0 m that no ray of the robot's sensors (step k) or the devices' sensors
  (step k − d) crossed.
- **Data (Q5, changed by the coordinator).** From the devices to the robot: the map by rules (a) and (b) of issue
  #67 (5 mm tolerance), plus the tracks in S3-ii (8 + 20 bytes each). **The robot sends nothing**: a design choice
  of this first S3, and a limit — the robot's range readings do not improve the devices' map. A variant in which the
  robot sends its readings to the devices can come later, as its own dated issue.
- **Computation (central part = the robot).** The robot's estimator operations (counters of issue #60); in S3-ii
  the devices' estimator as in `s2-estimator-costs.md`, and Dyne's solvers on the devices as in `s2-costs.md`.
## Map traffic, counted by one rule (fixed 2026-12-16, before running; issue #67)

The first rows count S1b's downlink as every changed map value per step, but S2's map once before the run; those
rows are kept as they are, and the asymmetry is stated next to them. By the coordinator's decision on issue #62,
both set-ups are also counted by the same rule, as dated variants, and H2 compares only (a) with (a) or (b) with
(b):

- **(a) every change:** every grid point whose observed flag or distance differs from the previous step's map is
  sent; S2 also counts its map's changes every step, as its devices keep updating it.
- **(b) changes above a tolerance of 5 mm:** a grid point is sent when its observed flag changes, or when its
  distance differs by more than 5 mm from the value the receiver last got (a dead band against the last sent value,
  so the receiver's copy never differs from the source by more than 5 mm at any point and errors do not build up).
  Reason: 5 mm is a quarter of the 2 cm shape bound (M2) and above the 2 mm range noise.
- **Encoding, both:** 8 bytes per point (float32 distance and a 4-byte index) and an 8-byte header per step; the
  first step sends every observed point. S2's map comes from Dyne's shape solver as in the tutorial (8 × 4 regions,
  40 warm-up steps), with a snapshot every step along each path; S1b's from the robot's maps. The maps do not
  depend on the seed.

## Devices failing in S2 (fixed 2026-12-16, before running; issue #74)

Level-1 choices, the recommendations of issue #74 (the coordinator can overrule them there before this is run).

- **What fails (Q1).** Dyne's simulator assigns each sensor to the region that contains it, and the nine devices do
  not fall one per region of a 3 × 3 split: region 4 holds two devices' sensors, region 7 three, regions 1, 3, 6
  and 8 one each, and regions 0, 2 and 5 none. So a failure here is a **region failing, with the sensors inside
  it**. Each of the nine regions of the 3 × 3 split (hand-over delay L = 11, the same field as S2's table before the
  failure) fails in turn at robot step 60, with Dyne's default failure detection, and the run continues to the end
  of the path. For each region the result names the devices whose sensors it took; the worst and the median over
  regions are reported. Assigning regions to named devices is a later dyne feature.
- **Measures (Q2).** On the static and discs scenarios, before and after the failure step: shape error and
  unobserved share within 1 m, blind share within 1 m (the failed sensors gone), obstacle missed share and delay
  (the failed sensors gone from the estimator), and map bytes by rule (b) of issue #67.
- **Link to the robot lost (Q3).** In S2 the robot then receives nothing new: it keeps its last map and has no
  tracks, so every disc within 1 m counts as missed. This is reported as a row derived by construction, not
  simulated.
- **Rejoin (Q4).** Devices coming back are left out of this first measure, and stated as such.

## Devices coming back in S2 (fixed 2026-12-24, before running; issue #101)

The failure measure above leaves devices coming back out. At phot's dyne pin, `dyne-sim2d` refuses `--rejoin` and
`--return` for the shape solver (it does not export `dyne_set_step`), so **the shape map's rejoin is not covered
here**. The shape solver now lives in biot; the work is requested there as biot#4 (`sdf2d-grid-actor` to export
`dyne_set_step`, `biot-sim2d` to accept `--rejoin`/`--return`; no date). Measuring the shape map's rejoin then needs
phot to run that solver at a pinned commit, which is its own issue. The coordinator decided (2026-12-24) to measure the rejoin now for what phot computes itself: the obstacle
estimator and the blind share. Level-1 choices, fixed before running:

- **What fails and comes back.** As above: a region of the 3 × 3 split with the sensors inside it fails at robot
  step 60; its sensors come back at **robot step 120** (an outage of 4 s, leaving about 250 steps of each path after
  it). Only the six regions that hold sensors are run; the three with none have nothing to bring back to phot's
  estimator. One tracker runs through the whole path; from step 120 it again gets the returning sensors' readings.
- **Which shape map the readings are read against.** The obstacle estimator keeps readings only where the shape map
  says free space. Two cases, both reported:
  - **(i) map as Dyne leaves it:** the failed run's maps throughout, so the failed region stays empty (read as solid)
    and returning readings that land inside it are still not candidates. This is what the pin gives.
  - **(ii) map restored at rejoin:** from step 120 the maps of the run with no failure. This is a **bound**, as if
    the shape map came back at once and complete; it is not something Dyne does at the pin.
- **Windows and measures.** Discs scenario, paths P1–P3 pooled per seed, seeds 0–9, frames drawn as in S2. Within
  1 m of the robot, in three windows (before the failure, robot steps 0–59; outage, steps
  60–119; after rejoin, steps 120 to the end): missed share of disc-steps, longest delay to within 10 cm, mean blind
  share. The run with no failure is the reference in the same windows.
- **Hypothesis J1 (bound).** In case (ii), the missed share after rejoin does not differ from the no-failure run's
  in the same window, for every region with sensors (holds if gal's rule shows no difference; fails if it shows one).
- **Hypothesis J2 (at the pin).** In case (i), for regions 1 and 4 (the two whose failure gave the largest missed
  share in the measure above, 0.29 and 0.36), the missed share after rejoin is higher than the no-failure run's and
  differs under gal's rule, because readings inside the still-empty region are dropped. A part whose ranges overlap
  is "not shown".
- **Not a hypothesis.** The blind share counts only the sensors' rays, so it returns to the no-failure value by
  construction in both cases; it is reported as a check.
- **Limits.** The shape map's rejoin is not covered (case (ii) is only a bound); one failure step and one rejoin
  step; the returning device keeps its old calibration and pose; Dyne's default failure detection.

## Message loss on the links to the robot (fixed 2026-12-24, before running; issue #95)

gal's measure R (robustness under message loss of 0–30 %). Level-1 choices: the recommendations of issue #95 with the
coordinator's three additions there (2026-12-24), all fixed before running.

- **Links.** The link that carries the estimate to the robot: cloud → robot in S1b, devices → robot in S2 and S3 (map
  changes and tracks); and the robot → cloud uplink in S1b (a lost frame is a step the cloud does not see).
- **Loss.** Each message (one per link per step) is lost with probability p ∈ {0, 10, 20, 30} %, independently, from
  a seeded generator (30 000 + seed); the same draws for every set-up at a given p.
- **On a loss** the robot keeps the last estimate it received (no prediction). A lost map-change message is re-sent with
  the next one, so rule (b)'s copy is within 5 mm once it arrives.
- **Measures.** Obstacle error (95th percentile), missed share and longest delay within 1 m of the robot, discs
  scenario, 10 seeds, three paths, at d = 0 and at d = 2 (S1b's main case); gal's rule between p = 0 and each p, and
  between set-ups at equal p. **S1a is shown at every p as the reference with no link** (its values do not change with p).
- **Hypothesis L1.** The missed share grows with p in every set-up, and least in S3-i (the robot tracks with its own
  sensors and only the map comes over the link), under "differ" at p = 30 %. "Least in S3-i" holds only if S3-i's
  missed share at p = 30 % is lower than each other set-up's and differs from each under gal's rule; if it is lower but
  the ranges overlap, it is "not shown". A result against it is recorded as it is.
- **Limit.** Each message is lost independently; real links are assumed to lose messages in bursts (an assumption with no checked source yet; see `docs/research/2026-12-25-bursty-loss-models.md`), which this sweep does not model.

## Bursty message loss (fixed 2026-12-24, before running; issue #98)

The sweep above loses each message independently. Real wireless links are assumed to lose them in bursts; this is an
assumption with no checked source yet (`docs/research/2026-12-25-bursty-loss-models.md`), and it is why this sweep
exists. This sweep keeps the average loss
and changes only how the losses are grouped. Level-1 choices of the coordinator (2026-12-24), worked out here before
running.

- **Loss model.** Each link (S1b's uplink, and the downlink of every set-up that has one) is a two-state chain
  (Gilbert–Elliott in its simplest form): in the good state every message arrives, in the bad state every message is
  lost. From good to bad with probability q, from bad to good with probability r, once per step (1/15 s). The mean
  burst length is 1/r and the average loss is p = q / (q + r). The first state is drawn from the chain's stationary
  distribution.
- **Grid.** p ∈ {0, 15, 30} % (the coordinator's set; the sweep above used 0/10/20/30, so 15 % is new). Three burst
  settings: **independent** (each message lost with probability p, drawn exactly as in the sweep above; this is a
  chain with r = 1 − p, mean burst 1.18 frames at 15 % and 1.43 at 30 %), and **mean bursts of 3 and of 10 frames**
  (0.2 s and 0.67 s). r = 1/3 and 1/10; q = p·r / (1 − p), i.e. q = 0.0588 and 0.1429 for bursts of 3, 0.0176 and 0.0429
  for bursts of 10.
- **Why 3 and 10.** They bracket the two hold times of the set-ups, computed from the code and parameters before
  running: (1) the cloud's tracker in S1b deletes a track after 4 steps without a detection and needs 2 hits to report
  it again; (2) an estimate the robot keeps after a loss still counts as found until the disc has moved past the
  0.5 m gate, about 12 steps at 0.6 m/s (4 cm per step), less the delay d. Bursts of 3 are shorter than both; bursts of
  10 are close to the second and longer than the first, and since burst lengths are geometric, many exceed it. The values
  are not taken from Wi-Fi measurements.
- **Draws.** One chain per link per seed from a seeded generator (31 000 + seed for bursts of 3, 32 000 + seed for
  bursts of 10; the independent setting uses the sweep above's 30 000 + seed), the same draws for every set-up. Unlike
  the independent setting, losses are not nested across p. The achieved loss and mean burst length per seed are
  reported beside the results, so the draws can be checked.
- **Same as the sweep above.** Set-ups (S1a reference, S1b, S2, S3-i, S3-ii), discs scenario, paths P1–P3 pooled per
  seed, seeds 0–9, d = 0 and 2, measures (missed share, 95th-percentile obstacle error, longest delay within 1 m of the
  robot), "keep the last estimate received" on a loss, and gal's "differ" rule. Comparisons: each burst setting against
  independent at equal p and d.
- **Hypothesis B1 (missed share).** In S2, S3-ii and S1b, the missed share with bursts of 3 does not differ from
  independent loss, and with bursts of 10 it is higher and differs, at p = 30 % and d = 0 and 2. Reason: bursts of 3
  rarely outlast the 12-step gate hold, bursts of 10 often do. For S1b this replaces the coordinator's example ("S1b's
  missed share grows with burst length"): S1b's cloud tracker reports only tracks updated in that step, so every lost
  uplink frame is a missed step whatever the burst length, and only downlink bursts beyond the gate hold, or uplink
  bursts long enough to delete tracks, add to it.
- **Hypothesis B2 (accuracy).** In S2 and S3-ii, the 95th-percentile obstacle error is higher with bursts of 3 than
  with independent loss and differs, at p = 30 %: a kept estimate goes stale by 4 cm per step before it is lost.
- **Not a hypothesis.** S1a and S3-i have no estimate on the link during the run, so they do not change; they are shown
  as the reference. At p = 15 % the results are reported without a pass or fail.
- Each part of B1 and B2 is judged on its own, per set-up and d. A part that claims a difference holds if gal's rule
  shows it in the stated direction, fails if the rule shows the opposite, and is "not shown" if the ranges overlap.
  The part that claims no difference (bursts of 3, B1) holds if the ranges overlap and fails if the rule shows a
  difference; gal's rule cannot show equality, so "holds" there means only that no difference was shown. Results
  against them are recorded as they are.
- **Limit.** The two-state chain has no memory beyond the current state, a burst loses every message, and the two
  links' bursts are independent of each other; a shared outage (both directions at once) is not modelled.

## Bursty message loss with the achieved loss held fixed (fixed 2026-12-24, before running; issue #105)

In the bursty sweep above, the share each seed actually loses varies widely with bursts (bursts of 10 at 15 %: 5–32 %
per seed), so its per-seed ranges mix burst length with the amount of loss. The coordinator decided (2026-12-24) not
to add seeds and to hold the achieved loss fixed instead. Level-1 choices, fixed before running:

- **Draws.** For each path, seed, link and p ∈ {15, 30} %, exactly K = round(p · n) of the n steps are lost (n = the
  path's steps). Burst lengths are drawn from a geometric distribution with the chosen mean b until they sum to at
  least K; the last is cut so that they sum to exactly K. The bursts are then placed at random among the n − K
  delivered steps, at distinct gaps, so no two bursts touch and each keeps its length. One generator per seed and
  setting (33 000 + seed for b = 1, 34 000 + seed for b = 3, 35 000 + seed for b = 10); per p, the uplink is drawn
  first, then the downlink.
- **Settings.** Mean bursts b = 1, 3 and 10. b = 1 means every loss is isolated, which is the **reference** here (it
  replaces the independent draws of the sweep above, whose achieved loss also varied). The achieved share (exact by
  construction) and mean burst length per seed are reported.
- **Same as the sweep above.** Set-ups, discs scenario, paths P1–P3 pooled per seed, seeds 0–9, d = 0 and 2,
  measures, "keep the last estimate received", and gal's "differ" rule, each setting against b = 1 at equal p and d.
- **Hypothesis F1 (missed share).** In S2, S3-ii and S1b, the missed share with b = 3 does not differ from b = 1
  (holds if no difference is shown), and with b = 10 it is higher and differs, at p = 30 % and d = 0 and 2. The
  reason is the same as B1's: bursts of 3 rarely outlast the 12-step gate hold, and bursts of 10 often do.
- **Hypothesis F2 (accuracy).** In S2 and S3-ii, the 95th-percentile obstacle error is higher with b = 3 than with
  b = 1 and differs, at p = 30 %.
- Each part is judged on its own, as for B1 and B2. Holding the loss fixed removes one source of spread, but not the
  other: seeds still differ in how often discs come near the robot (S1a's missed share alone spans 0–0.175). So the
  parts may still be "not shown"; that is recorded as it is.
- **Limit.** The bursts are placed uniformly at random, independently on the two links;
  the last burst is cut to make the total exact, so the achieved mean burst can be slightly below b.

## Estimation methods

All set-ups use the **same estimators**, so that only where they run and which sensors feed them changes:

- **room shape:** a signed distance field on a 2.5 cm grid built from range readings (Dyne's shape solver,
  `sdf2d-grid-actor`, run on one region in S1 and split over regions in S2 and S3);
- **field:** Dyne's heat model with nudging to the thermometers (`heat2d-actor`), as in the tutorial;
- **moving obstacles:** readings that fall in space the shape map marks as free are grouped into clusters, and each
  cluster is tracked with a constant-velocity filter (a classical method; the exact method is fixed in the first
  implementation issue and is the same for all set-ups);
- **robot position:** taken as known in this first comparison (the same for all set-ups), so that localisation is
  not mixed into the result; listed as a limit.

The first comparison has **no learned parts**, so gal's learning-curve rule does not apply here. If a learned
estimator is added later, it is trained under gal's rules (learning curves against data and operation counts,
read at an equal-data and an equal-computation point stated beforehand, the same number of hyperparameter trials
for every set-up).

## Measures (in gal's form)

| Measure | Definition |
|---|---|
| Accuracy of shape | absolute error of the signed distance at grid points within 1.0 m of the robot, against ground truth; median and 95th percentile along the path |
| Accuracy of obstacle positions | distance between each estimated and true moving obstacle within 1.0 m of the robot; missed obstacles counted separately |
| Accuracy of the field | absolute error of temperature at the robot's position along the path |
| Inference computation and memory, per step | three columns, as gal defines: **total**, **central part** (the robot in S1a, the cloud in S1b, the robot in S3), **largest edge device** (found by measurement). Operations counted two ways and checked to agree |
| Data sent, per step | bytes, beside the computation columns, split by link (robot–cloud, devices–robot, device–device) |
| Delay of one step | in **simulation steps**, counted exactly: from a change (a disc moving, the box moving) to the estimate on the robot reflecting it within the accuracy bound. A millisecond value only as a marked upper bound |
| Blind spots that remain | share of the area within 1.0 m of the robot that no sensor of the set-up has seen, along the path |
| GPU (S1a) | operations the GPU would run and a lower bound on its time from a stated peak rate; not run |
| Devices and boards | number of devices in the space and of boards on the robot, per set-up (M5; no cost in this comparison) |

Wall-clock time is recorded for reference only.

## Hypotheses

Each can fail; a failed hypothesis is reported as a result.

- **H1 (robot computation, narrowed by the maintainer on 2026-12-13).** The robot's computation per step
  (central-part column) is lower in S3 than in S1a; the result states how much it falls, beside the data sent and
  the delay that S3 costs. In S2 the robot hardly computes, so a hypothesis about S2 could not fail; S2's robot
  computation is reported as a number only.
- **H2 (data sent).** The data sent per step to the robot in S2 is lower than the data sent up from the robot in S1b.
- **H3 (blind spots).** The blind spots near the robot are fewer in S3 than in both S1 and S2.
- **H4 (delay, where the space may be worse).** For moving discs near the robot, the delay in steps is **longer** in
  S2 than in S1a, because the devices see the robot's surroundings from farther away and the estimate is handed
  over.
- **H5 (largest edge device).** In S2 and S3, the largest edge device's memory per step fits the ESP32 board Dyne's
  firmware targets (ESP32-DevKitC-VE with 8 MB PSRAM, as stated in Dyne's `docs-site/results/room-twin-cost.md`),
  with the usable memory taken from Dyne's firmware records and cited.
- **H6 (accuracy).** At the same sensors, S3's accuracy of obstacle positions near the robot is not worse than S1a's.

## Pass conditions (decided by the maintainer on 2026-12-13, M2, M3, M6)

- **"Differ"**, as gal defines: two set-ups differ on a measure only when each has at least 5 seeds and their
  per-seed ranges (minimum to maximum) do not overlap; otherwise "no difference shown". Mean and standard error may
  be reported but do not decide.
- **H1–H4, H6** pass when the stated direction holds under "differ" in every scenario where the measure applies;
  they fail when the opposite direction holds under "differ"; otherwise "no difference shown".
- **H5** passes when the largest edge device's peak memory over all steps and seeds is below the cited usable memory.
- **Accuracy bounds for an estimate to count as usable** (M2): shape error 95th percentile ≤ 2 cm (the tutorial reaches about 1 cm, per Dyne's `docs/en/tutorial-room.md`); obstacle position
  error ≤ 10 cm; field error at the robot ≤ 1.0 °C. A set-up that misses a bound is reported as such, not tuned away.
- **Simulator check (coordinator's condition; M3, before any comparison):** on the same rooms, the 2D simulator's range
  readings agree with ray casts in MuJoCo on Dyne's MJCF export of the same room within one grid spacing of the
  export, for every ray of 100 random poses on the free floor; collisions of the robot's path with the room agree.

## Assumptions (M4, M5)

- **M4, GPU of S1a:** its peak rate and memory bandwidth for the lower bound, proposed with a checked source and used
  only after agreement. Not yet proposed: the vendor's pages could not be reached from the session that writes this
  record; when they can, the figures are added with the date they were read.
- **M4, cloud link of S1b** (agreed by the coordinating agent on 2026-12-13 in issue #17, under pena-meta
  `decisions/2026-12-13-coordinator-decides-except-spending.md`). Source: K. Chen et al., *FogROS2-PLR: Probabilistic
  Latency-Reliability For Cloud Robotics*, arXiv:2410.05562 (full text, HTML v1, read 2026-12-14; figures read only
  through the text). Latency there is end to end, "from the moment an image was captured to the time a response was
  received". **One step is 1/15 s (about 66.7 ms)**, the frame rate of the time-of-flight sensors given as one step in
  Dyne's scene files (`crates/dyne-sim2d/scenes/room6_move.txt`); if a set-up uses another rate, the conversion is redone
  for it.

  | S1b case | Round trip in steps (rounded up) | From the source |
  |---|---|---|
  | **indoor typical** (main) | 2 | mean 97.19 ms; a robot in an office over Wi-Fi and a 5G hotspot, pose estimation in the cloud (section V-B) |
  | **indoor tail** (main) | 3 | P99 193.52 ms, same setting (section V-B) |
  | **moving outdoors over 5G** (stress, reported separately) | 9 and 12; tails 49 and 73 | means 550.28 and 791.02 ms, P99 3208.04 and 4829.35 ms, one provider each, a laptop in a moving car (section V-A) |

  Caveats: which of the paper's paired numbers is its baseline is inferred from the ratios it states; the percentages
  in its section V-B do not match its numbers exactly; message size, message rate and the server's location are not
  stated. **Loss** has no source. The first S1b and S3 tables (2026-12-16) use the delays above with no loss and no
  bandwidth limit, stated as a limit in the results record; a loss swept as a parameter is defined in the section on message loss (issue #95).
- **M5:** no total cost in the first comparison. Counts of devices in the space and of boards on the robot are
  reported per set-up, in a form to which cost can be added once the price table (dyne#314, dyne#315) is agreed.

## Limits (recorded, not measured)

Delay on real hardware; real energy of devices other than the ESP32 (energy uses dyne's ESP32 measurements when
they exist); ease of use; a known robot position; a 2D room (every obstacle full height); no cameras in this
comparison.

**Devices failing while sensors move (S1, S3).** At the pinned dyne commit (`6e93f01`, dyne#371), Dyne's simulator
refuses sensors that move per step (`movesensor`) together with devices leaving, rejoining or failing
(`--leave`, `--rejoin`, `--fail`). So the failure measure (behaviour when devices fail or the link is lost) cannot
be run in the same simulator run as the robot's moving sensors. It is run for S2, whose sensors are fixed; for S1
and S3 it is recorded as a limit until dyne supports both together (dyne has been told, via the coordinating agent,
2026-12-15). The shape score that Dyne's simulator prints with moving sensors may also be inflated (dyne#370), while
the computed field is bit-exact; phot scores the shape itself against the scene file and does not use that printed
score until dyne#370 is fixed.

## What this record does not cover

Navigation and task success, G2-S, and the combined set-up of the twin and the robot in one network (use e), which
joins only after prediction, perception and control have results.
