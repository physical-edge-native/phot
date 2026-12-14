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
  stated. **Loss** has no source: S1b runs at 0 % and at a loss swept as a parameter, marked as an assumption.
- **M5:** no total cost in the first comparison. Counts of devices in the space and of boards on the robot are
  reported per set-up, in a form to which cost can be added once the price table (dyne#314, dyne#315) is agreed.

## Limits (recorded, not measured)

Delay on real hardware; real energy of devices other than the ESP32 (energy uses dyne's ESP32 measurements when
they exist); ease of use; a known robot position; a 2D room (every obstacle full height); no cameras in this
comparison.

## What this record does not cover

Navigation and task success, G2-S, and the combined set-up of the twin and the robot in one network (use e), which
joins only after prediction, perception and control have results.
