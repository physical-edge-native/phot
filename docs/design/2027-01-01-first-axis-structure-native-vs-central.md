# First axis: a Structure-Native Model against a central transformer and a classical method, for the room's state

Date: 2027-01-01. Issue: [#119](https://github.com/physical-edge-native/phot/issues/119). Written by an AI assistant
(Claude Code).

**Status: fixed by the coordinator on 2027-01-01, waiting for the maintainer's merge.** No experiment starts until pena-meta pull request 84 is on pena-meta's main, or until the maintainer
says "start" in phot's session. Pull request 84 holds `decisions/2027-01-01-structure-native-model.md` and
`decisions/2027-01-01-work-until-2027-01-04.md`. Everything below is a proposal until this record is merged. The
level-1 choices in it are marked **(L1)**; the coordinator accepted them on 2027-01-01, with the six changes made in
this version (the same map for all three, an equal-operations pair, the same failure rule, traffic in bytes, delay for a
stated link model, neighbours recomputed in the run), and two more: link models for the boards this project uses
(ESP32 with Wi-Fi or ESP-NOW), and a sweep, fixed now, in which both SNM and CEN send less. Preparing the data generator and the counters is implementation
too, and waits with the experiment.

**In short.** On the task of finding moving obstacles near the robot from nine devices' range sensors, three
architectures are compared: a Structure-Native Model (SNM), a central transformer (CEN) and a classical method (CLS). The
counts made before training predict that **SNM sends more bytes per step than CEN** at its main message size (N4), and
that its network delay per step is longer; a sweep of smaller messages, and two ways for CEN to send less, show the
trade-off. SNM is predicted to be less accurate (N1), to need less on its largest device (N3), and to keep working
when the device that gathers fails (N5).

## 1. What is compared

phot's purpose has two axes (pena-meta `decisions/2027-01-01-phot-purpose.md`): the architecture of the observation
model, and where it computes. The first comparison (`2026-12-12-first-comparison-perception.md`) measured the second
axis. This record is the first comparison on the **first axis**: it keeps where the computation can happen fixed (the
nine devices in the room, as in S2), and changes how the model is built.

Three architectures, on one task:

| Name | What it is | `kind` |
|---|---|---|
| **SNM** | A Structure-Native Model: one small model on each device, exchanging only with neighbouring devices, and exactly one global model on one device | `structure_native` |
| **CEN** | A central architecture: one transformer on one device that sees the readings of all sensors, every element attending to every other | central |
| **CLS** | A classical method: phot's existing obstacle estimator (`phot/obstacles.py`) on all devices' readings, as in S2 | classical |

No architecture is claimed to be better. Where SNM is worse is a result with the same weight as where it is better.

## 2. The task, data and sensors (the same for all three)

- **Room, sensors, robot:** the first comparison's set-up:
  - Dyne's furnished tutorial room;
  - nine devices with six planar range sensors each (54 sensors, 64 zones each, 15 Hz), in the tutorial's scene;
  - the robot on paths P1–P3, with its position known.

  The robot carries no sensors in this comparison (as in S2). Whether SNM or CEN could also run on the robot is the second axis, and is not mixed in here.
- **Scenario:** the discs scenario (one or two moving discs of a person's size, 0.6 m/s).
- **What is estimated:** at every step, the positions of the moving discs near the robot. Each architecture outputs an
  obstacle list, and the same scoring is applied to all three. Free space near the robot is scored as a secondary measure: per-cell occupancy, on a 0.1 m grid within 1.0 m of the robot.
- **Input:** each architecture receives exactly the same readings. For every sensor, that is the 64 zone distances of
  the current step and of the previous K − 1 steps (K = 4, **L1**), plus each sensor's fixed pose, plus **the same static
  map**: for every zone, the distance the ray would read in the room without discs, cast on the static map that CLS uses
  (Dyne's map of the room, as in S2). So all three compare the readings with the same map; SNM and CEN also learn this
  one room from training. Nothing else: no map of the discs, and no ground truth.
- **Training data (SNM, CEN):** simulated episodes of the discs scenario, with the same generator as the first comparison.
  - Training and validation seeds are disjoint from the test seeds: training uses episode seeds 1000–1199, validation 1200–1239 (**L1**).
  - Labels are the simulator's ground-truth disc positions and occupancy.
- **Test data (all three):** seeds 0–9 on paths P1–P3, the first comparison's 30 episodes, so that CLS's numbers can
  be checked against `s2-first-table.md`.

## 3. The three architectures

### 3.1 SNM (all four conditions of the definition)

1. **Mapping to devices.** Each of the nine devices runs one small model on its own six sensors. The global model runs
   on one device: the gathering device of S2 (**L1**). Every value passed between models on different devices is
   counted as traffic.
2. **Division by structure.** A range sensor sees only what lies along its rays, so the room is divided by what each
   device's sensors can see. Each small model is responsible for the grid cells nearest its device (a Voronoi split of the
   floor by device position), and it reports obstacles in its cells. The split is derived from the devices' positions
   and sensor poses, not chosen by hand.
3. **Neighbours only.** Two devices are neighbours when their Voronoi cells share an edge. The graph is recomputed
   whenever a device fails or returns, or a link is lost.
   - Each step, the small models run R rounds of exchange (R = 2, **L1**): each sends an m-value message to each neighbour (m = 32, **L1**).
   - Between a small model and the global model, only a summary goes up (s = 16 values, **L1**) and a correction comes down (c = 16 values, **L1**).
4. **One global model.** Exactly one. It receives the nine summaries and sends each small model a correction.

Weights are shared across the nine small models (optional in the definition; chosen so that a device can be replaced,
and so that the parameter count is comparable). If the global model's device fails, the run reports degraded
operation: the small models go on without corrections. **No take-over in any architecture** (a choice, the same for
all three): when a device fails, no other device takes over its model, whether that device holds one of SNM's small
models, SNM's global model, or CEN's and CLS's whole model. A variant with take-over after the same time in every
architecture is left to its own record.

**The neighbours are recomputed in the run.** When a device fails, the Voronoi split and the neighbour graph are
recomputed from the devices that remain, the remaining small models take over the failed device's cells, and the run uses
the new graph from the next step. This is part of the implementation and has its own test (the graph and the cells after a
failure, against a hand-worked case). If it does not run, condition 3 is not shown, and the result is reported as that of
a model without this condition, not as a Structure-Native Model.

### 3.2 CEN

- **One transformer on one device:** the same gathering device. Each sensor gives one token: its K × 64 zone distances, embedded, plus an encoding of its pose. There are 54 tokens, with full self-attention in L layers (L = 4, d = 64, **L1**).
- **Output:** a set of cell queries near the robot, attended to the tokens, gives occupancy. Obstacles are extracted from it by the same rule as for SNM.
- **Traffic:** every device sends its raw readings to the gathering device each step.
- **A second, equal-operations size (CEN-eq).** Besides the size above, CEN is also built at a size whose inference
  operations per step in total are within 10 % of SNM's total: all nine small models counted once per device, plus the
  global model. Its width d (and, if needed, L) is chosen by counting operations before training. CEN-eq is trained under
  the same rules (section 3.4), so that a difference between SNM and CEN-eq is not only one of size.

### 3.3 CLS

- **Method:** phot's obstacle estimator as in S2 (candidate points from the range readings against the static map, then tracking), with its parameters fixed before the first comparison and unchanged.
- **Placement:** it runs on the gathering device and receives all raw readings.
- **Training:** none.

### 3.4 Equal training budget (SNM and CEN), in gal's form

- The same training episodes, and the same number of hyperparameter trials per architecture (4, **L1**). The choice among trials is made on the validation seeds.
- **Learning curves:** against the number of training episodes (25, 50, 100, 200), and against the training operations counted.
- **Reading points, fixed now:**
  - the **equal-data point**: 200 episodes;
  - the **equal-computation point**: the training operations at which the cheaper of the two reaches 200 episodes.
- **Parameter counts:** reported for all learned models, in two forms: **unique** parameters (for SNM, the shared small
  model counted once, plus the global model) and **deployed** parameters (for SNM, the small model counted once per device,
  plus the global model). Apart from CEN-eq's operations, no size is tuned to match another.

## 4. Measures (gal's shared definitions)

| Measure | Definition |
|---|---|
| Accuracy of obstacle positions | As in the first comparison: the missed share of disc-steps within 1.0 m of the robot (no estimate within 0.5 m), and the 95th-percentile position error |
| Delay | Simulation steps from a disc coming within 1.0 m to an estimate within 10 cm of it (the first comparison's definition) |
| Free space (secondary) | Share of grid cells within 1.0 m of the robot whose occupancy is wrong |
| Inference computation and memory per step | gal's three columns: total, central part (the gathering device), largest edge device. Operations are counted, and memory is parameters plus activations |
| Traffic per step, two amounts | See section 5 |
| Rounds and delay of one step | Rounds per step: for SNM, R exchange rounds plus one summary and one correction; for CEN and CLS, one gather. Beside them, the network part of the delay of one step under the stated link model of section 5, the same model for every architecture. Computation time is not included, and no measured millisecond value is claimed |
| Message loss | Each inter-device message is lost independently with p = 30 %; the receiver keeps the last value received (as in `loss-sweep.md`) |
| Device failure | Each device in turn fails at robot step 60 with its sensors (S2's rule); separately, the gathering device fails |
| Training | Learning curves, and the reading points of section 3.4 |

Computation is counted on the CPU implementation. No GPU is used.

## 5. Traffic as two amounts

Both amounts are counted for every architecture, with the same processing on both sides, so that only the placement of
the data differs:

- **Divided:** what crosses between devices when the architecture runs as placed. It is the sum of four parts:
  - raw_sensor: raw readings sent off their own device;
  - interface: messages between neighbouring small models;
  - summary: summaries and corrections to and from the global model;
  - output: what goes to the robot.

  For SNM, raw_sensor is 0. For CEN and CLS, it is every device's readings to the gathering device.
- **Gathered:** the traffic if the same computation ran on one device. It is computed, never sent: all raw readings
  to that device, plus the output to the robot.

For CEN and CLS, the two amounts are the same by construction. For SNM, they differ. The table reports both.

**Bytes and number formats (the same rules for all).**

- Raw readings go in the sensor's own format: one 16-bit distance per zone. One device's six sensors give
  6 × 64 × 2 = 768 bytes per step. Only the current step is sent; the receiver keeps the K − 1 previous steps.
- SNM's messages, summaries and corrections go in the format SNM runs with: 32-bit floats.
- Every message carries the same header: Dyne's wire format v2 header of 24 bytes (as documented in dyne's
  `docs/research/2026-12-07-direct-radio-links.md` at the pin `3e4dfb0`).
- The output to the robot is the same obstacle list for all three, and is counted the same way.

**What the counts predict, before training.** Let E be the number of neighbour pairs among the nine devices.

- CEN and CLS, divided: 9 × (24 + 768) = 7,128 bytes per step, plus the output.
- SNM, divided: 2 × R × E messages of 24 + 4m bytes, plus 9 summaries and 9 corrections of 24 + 16 × 4 = 88 bytes.
  At m = 32 that is 608 E + 1,584 bytes per step, plus the output.
- So at m = 32, SNM sends less than CEN only when E ≤ 9. For nine points in general position, neighbouring Voronoi
  cells are the edges of the Delaunay triangulation, 3 × 9 − 3 − h of them, where h is the number of devices on the
  convex hull (3 to 9). So E is at most 15 to 21. Clipping the cells to the room can remove some of these pairs, so E
  may be lower; unless it falls to 9 or less, SNM's divided traffic at m = 32 is predicted to be **higher than CEN's**
  (10,704–14,352 bytes per step at E = 15–21). E is counted from the devices' positions when the split is built, before
  training.

**Sending less, on both sides (a sweep fixed now).** So that the result is a trade-off between accuracy and bytes, not
one point, each architecture gets its own way to send less, at settings fixed before any result is seen. Each setting is
trained and judged under the same rules (section 3.4); accuracy is plotted against divided bytes.

| Architecture | Settings | Divided bytes per step, predicted (E = 15–21) |
|---|---|---|
| SNM | m = 32 (the main setting), 16, 8; everything else unchanged | 10,704–14,352; 6,864–8,976; 4,944–6,288 |
| CEN | all 64 zones sent (the main setting) | 7,128 |
| CEN | a zone is sent only when it changed by more than 5 mm since it was last sent (the first comparison's rule (b)), as a 1-byte zone index and a 16-bit value, in one message per device | counted in the run |
| CEN | 16 zones per sensor instead of 64 (each 2 × 2 block of zones reduced to its minimum distance) | 9 × (24 + 6 × 16 × 2) = 1,944 |

No setting is picked after seeing results; all are reported.

**Link models for the delay of one step (stated, not measured for this model).** The boards are ESP32 with Wi-Fi or
ESP-NOW. The messages of a round are sent one after another.

| Link | Per round or per message | Source | CEN's gather | SNM at m = 32, E = 15–21 |
|---|---|---|---|---|
| Wi-Fi through an access point | one exchange round costs 17.5–19.7 ms, the measured mean exchange wait per step of a 2 × 2 run, taken as independent of payload at these sizes (an assumption; single steps: median 20.9–27.5 ms, p95 26–35 ms, max 126–155 ms) | measured by dyne on 4 × ESP32-DevKitC-VE (dyne issue #42), as given in dyne's `docs/research/2026-12-07-direct-radio-links.md` | one round: 17.5–19.7 ms (assuming a gather to one device costs one round, which is not the pattern dyne measured) | R + 2 = 4 rounds: 70–79 ms |
| ESP-NOW at its default 1 Mbit/s | 1 ms + 8 µs per byte per message; payloads up to 1,470 bytes (v2.0) | the same dyne note, from forum estimates it marks as anecdotal; not measured by the project | 9 messages: 66 ms | 164–217 ms |

Under both models SNM's network delay per step is longer than CEN's. At Wi-Fi's measured figures, SNM exceeds one step
(67 ms) and CEN does not. These are reported as results of the link models, not hidden by choosing a faster one. Device
defaults from dyne's spec of 2026-12-27 are not used: they are in a private repository that this session cannot read.

## 6. Seeds and the "differ" rule

- **SNM and CEN:** 5 training seeds (initialisation and data order, **L1**). Each trained model is evaluated on the same 30 test episodes. The per-seed statistic is the measure over those 30 episodes.
- **CLS:** deterministic, so its range is one value per measure.
- **"Differ":** gal's rule, as in the first comparison. At least 5 seeds each, and per-seed ranges that do not overlap; otherwise "no difference shown". Measures that do not depend on the seed (operations, memory, bytes, rounds) are judged by a strict inequality.

## 7. Hypotheses (proposals)

Each can fail. A failed hypothesis is a result.

- **N1 (accuracy, where SNM may be worse).** CEN's 95th-percentile error is lower than SNM's, at both reading points,
  and differs. The reason for this prediction: CEN sees every sensor at once, while SNM sees the far side of the room only through R rounds and
  the global summary.
- **N2 (missed share).** SNM's missed share does not differ from CEN's. This is the weak form: "no difference shown" is
  not evidence of sameness, and must not be summarised as "as accurate".
- **N3 (largest device).** SNM's largest edge device computes less, and holds less memory, per step than CEN's
  gathering device (strict inequality), at both CEN sizes. Beside it: total operations per step for every architecture,
  and N1 and N2 are also judged against CEN-eq.
- **N4 (traffic, where SNM is predicted to be worse).** SNM's divided traffic is higher than CEN's divided traffic
  at m = 32 (strict inequality), as the counts of section 5 predict for E ≥ 10. SNM's gathered amount is reported beside
  it, and the sweep of section 5 shows both sides sending less. If E turns out to be 9 or less, the prediction reverses; E is fixed before training, so this is settled before any
  learning result is seen.
- **N5 (failure).** Under the same rule for all (no take-over, section 3.1): with the gathering device failed, SNM's
  missed share is lower than CEN's and CLS's, and differs. This is a measurement, not a definition: it would be different
  under a take-over rule, and that is why the rule is stated. With one other device failed, the missed shares of all three
  are reported, with no prediction. For SNM, the failure runs use the recomputed neighbours (section 3.1).
- **N6 (loss).** At 30 % loss, the rise in missed share is reported for all three. There is no prediction. The first
  comparison's loss results showed no difference for the set-ups with devices, so any effect may be small.
- **Against CLS:** the learned models' missed share and error are reported against CLS under the same rule, with no
  prediction.

Pass: a directional hypothesis holds when its direction holds under "differ", and fails when the opposite direction does. Otherwise it is "not shown".

## 8. Where SNM can cost more (the same weight as the savings)

- **Accuracy at long range.** This is N1. Local exchange with few rounds may miss what only distant sensors see.
  Published graph-learning results point this way, with the caveat that tuning can close the gap
  (`docs/research/2026-12-25-local-message-passing-vs-global-attention.md`).
- **More devices compute.** All nine run a model, so the total computation may exceed CEN's.
- **More rounds per step.** SNM needs R + 2 rounds on the network, where CEN needs one gather. Under the stated link
  models, SNM's network delay per step is predicted at 70–79 ms against CEN's 17.5–19.7 ms (Wi-Fi, measured round),
  and 164–217 ms against 66 ms (ESP-NOW, estimated).
- **More bytes.** At 32-bit messages, SNM is predicted to send more than CEN (N4).
- **Training.** It is more complex, with more hyperparameters (R, m, s, c).

## 9. Implementation, CPU only

- A CPU library is chosen at implementation, under a separate level-0 decision recorded in its pull request. The sizes above are chosen so that training fits on a CPU.
- Determinism is checked by a test: the same seed on the same machine gives the same weights and results.
- CI runs a small version (fewer episodes). The full run is regenerated on demand and cached, like the failure runs.
- If a size turns out to need a GPU, it is not run. Its conditions and a training estimate are written down, and it waits for the
  maintainer (no spending).

## 10. Limits

- One room, 2D, simulation only, with the robot's position known.
- One task: moving discs, plus free space near the robot. Room shape is not estimated by the learned models here; it stays with Dyne's solver.
- One size per architecture, plus its hyperparameter trials. Results hold for these sizes only.
- The SNM here is all neural networks. The compositions with physics solvers (part or all) are later work.

## 11. Deviations found during implementation (2027-01-01, before any training)

- **Seeds.** The disc generator of the first comparison gives up on some seeds (no valid waypoint after 10,000
  tries). Training therefore takes the first 200 seeds of 1000–1999 that work, and validation the first 40 of
  2000–2099, instead of the fixed ranges 1000–1199 and 1200–1239. The skipped seeds are listed in
  `docs/results/firstaxis-data.md`. The test episodes are unchanged.
- **The change rule's message.** Each device's message carries, per sensor, a 1-byte count of its changed zones,
  then (1-byte zone index, 16-bit value) per changed zone: 24 + 6 + 3 × (changed zones) bytes.
- **E is now counted:** the nine devices' split has E = 15 neighbour pairs (`docs/results/firstaxis-data.md`). At
  m = 32, SNM's divided traffic is 10,704 bytes per step against CEN's 7,128, so N4's prediction is fixed before
  training.
- **The gathering device** is device 5, the nearest to the room's centre (S2 named none). It holds CEN, CLS and SNM's
  global model.
- **Library:** PyTorch 2.16.0, CPU build (`requirements-firstaxis.txt`), 4 threads, deterministic algorithms on.
- **CEN-eq's size**, counted before training over the test steps (512 grid cells inside the room per step on
  average): SNM runs 9.40 million operations per step in total. d = 20 with L = 4 gives −12 % and d = 24 with L = 4
  gives +12 %, both outside 10 %. So CEN-eq is d = 24, L = 3, 4 heads, feed-forward 48: 9.64 million (+2.5 %).
  CEN at the main size (d = 64, L = 4) runs 46.6 million.
- **The output grid:** 25 × 25 cells of 0.1 m (1.2 m each way), so that a disc within 1.0 m is covered whole. Each cell
  gives an occupancy and an offset to the disc's centre, and the same rule turns it into obstacles for SNM and CEN. An
  SNM device decodes only the grid cells in its own region; CEN decodes the cells inside the room.
- **Epochs:** 30 passes over the training episodes at every point of the learning curve (short runs: SNM and CEN
  were both still improving at 15–30 passes).
- **CEN with 16 zones:** the record's "2 × 2 block of zones" is read as 4 neighbouring zones in a row, because each
  planar sensor's 64 zones are one row (`phot/firstaxis/variants.py`). The block becomes its smallest valid distance
  (0 if none), and the static map's expected distances are reduced the same way. Written before CEN with 16 zones
  was trained.
- **Bytes that never leave the gathering device** (coordinator, 2027-01-02, no recount): the main figures keep
  section 5's rule, which counts the gathering device's own raw message (CEN, CLS: 792 bytes) and its own summary and
  correction (SNM: 176 bytes) as if sent. The results add a note under the tables with the figures without them, by
  the same rule for every setting (CEN and CLS 6,336 instead of 7,128; gathered 6,336 plus the output). Counted before
  the test is opened, SNM at m = 16 is the only setting whose comparison with CEN depends on this choice: 6,864
  against 7,128 by the record's rule, 6,688 against 6,336 without (plus the same output on both sides).
