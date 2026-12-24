# State of the field, and the design of the first comparison

Date: 2026-12-02. Issue: [#2](https://github.com/physical-edge-native/phot/issues/2). Written by an AI assistant
(Claude Code). **Status (2026-12-24): section 2 drafted from abstracts (full papers not yet read); section 3 was the proposal for
the first effect study and is now superseded by the design record; sections 5 and 6 point to where the measures and
pass conditions were fixed; section 4 stays an outline until after 2027-02-21; section 7 lists what is still open.** Sources are cited only as far as they were checked; anything taken from an abstract or a
secondary source is marked *(not checked)*.

## 1. Purpose and scope

phot asks: for a task that needs to know the state of a space (for example a robot moving through a room without
collisions), how much perception computation (and GPU) does the robot need to carry when that state is computed

- **(a)** on the robot, from its own sensors;
- **(b)** by devices in the space, and handed to the robot;
- **(c)** by both?

This note (1) surveys what is known about each arm, (2) proposes the first comparison to build after 2027-02-21,
with its metrics, and (3) proposes pass conditions for the maintainer to fix before any experiment. It does not
rank the arms, PENA's included; where computing in the space is worse is part of the result.

The project names this comparison **G1-S** (S for sensing the state of a space). On 2026-12-03 the maintainer added
a second comparison to be designed in the same note, **G2-S**: an all-learned perception model versus a classical
map (for example an occupancy or distance-field map built from fixed sensors) with a small learned correction,
measured by training needed and model size at the same task success
([pena-meta `decisions/2026-12-03-comparison-names-and-g2r.md`](https://github.com/physical-edge-native/pena-meta/blob/main/decisions/2026-12-03-comparison-names-and-g2r.md)).
G1-S also covers how the robot-side perception is itself split: one board in the robot's head, several boards in
the head exchanging values with their neighbours, or boards elsewhere on the body taking part (comment of
2026-12-03 in issue #2).

Perception here covers geometry (walls, furniture), occupancy, objects, people and a robot's position. Physical
fields governed by equations (temperature, humidity, airflow, sound, vibration) belong to
[stokes](https://github.com/physical-edge-native/stokes); the boundary is in phot's agent guide and in
pena-meta#45.

## 2. State of the field

For each topic: representative systems and papers, what is computed where, what is sent and how much, reported
latency, what is reported about the cost on the receiving side, and what happens when a sensor or the link fails.

- 2.1 Infrastructure-assisted perception: see 2.1 below.
- 2.2 Cooperative perception for vehicles: see 2.2 below.
- 2.3 Occupancy and distance-field maps from fixed sensors: see 2.3 below.
- 2.4 On-robot perception for navigation (arm a): see 2.4 below.
- 2.5 Splitting perception between robot and space (arm c): see 2.5 below.
- 2.6 Learned perception versus classical maps with a learned correction (for G2-S): see 2.6 below.
- 2.7 What existing work leaves out for phot's question: see 2.7 below.

### 2.1 Infrastructure-assisted perception

Written 2026-12-06 by an AI assistant (Claude Code). Found by web search; only arXiv abstracts were read, not the
full papers. Numbers are given only where an abstract states them. Several of these works are recent preprints
(2025–2026) and not yet peer reviewed, as far as their arXiv pages show.

**Indoor robots (rooms, factories, warehouses).** Closest to phot's setting.

- A review of infrastructure-based mobile robots for internal logistics [R10] proposes a reference architecture
  that combines sensing in the infrastructure, on-premise cloud computing and on-board autonomy, and demonstrates it
  in a heavy-vehicle factory. The abstract gives no numbers. *(abstract checked)*
- Multiple robots in a real warehouse are driven from a CCTV network and edge compute alone [R11]: planning and
  control work in image space over an uncalibrated graph of camera views, and the robots carry no task-specific
  navigation hardware; validated with four robots and 30 cameras across six 27 m aisles. This is the extreme of
  phot's arm (b): the robot's perception compute goes to zero and the cost moves entirely to the cameras and the edge
  server. *(abstract checked)*
- InfraVLA [R12] feeds views from fixed cameras into a vision-language-action navigation model, one token sequence
  per external view. It reports success rates of 100 % on two tasks against 34.0 % and 73.6 % for a baseline without
  the fixed cameras, and on a real quadruped 83.3 % against 29.2 % for an on-board-only baseline. This is an arm (c)
  in which one large model uses both the robot's and the fixed cameras' views. *(abstract checked)* **Full text (read
  2026-12-13, arXiv HTML v1):** the simulated tasks use four ceiling cameras in the corners, 7.89 m high (section
  IV-A), and the real-robot task two (Table I); each camera view is encoded and pooled from 256 to 64 tokens (section
  III-B); the policy runs at 3 Hz (section IV-A); and "the closed-circuit television encoder raises inference time on
  an RTX PRO 6000 from 95 to 190 ms with four closed-circuit television views" (section IV-B). The paper does not say
  whether the model runs on the robot or on an external computer, nor whether images or features cross a network,
  and does not discuss a camera failing or the link dropping. Here the space's sensors *add* computation to the model
  that uses them, measured on a workstation-class GPU.
- vAccSOL [R13] moves the vision inference of a commercial quadruped to nearby edge hardware, deciding transparently
  whether to run it locally or on the edge; across twelve models it reports up to 80 % lower robot-side power and up
  to 24× higher vision frame rate. This is offloading of the robot's own sensor data, not sensing by the space: the
  robot still sends its images. *(abstract checked)*

**Roadside infrastructure for vehicles.** Larger scale, but the only works found so far that report latency from
the infrastructure to the receiver.

- MSight [R14] runs roadside cameras and lidars that detect, locate, track and predict vehicles and send the results
  to connected vehicles; operated continuously at a two-lane roundabout. Its abstract claims lane-level accuracy with
  "minimal latency" but gives no figure. *(abstract checked; latency figures seen in a search summary are not
  checked)*
- Cooperative Infrastructure Perception [R15] fuses the outputs of several infrastructure LiDARs and produces
  perception outputs "within 100 ms using modest computing resources"; used with offloaded planning, it raises
  throughput at intersections. *(abstract checked)*
- CoInfra [R16] is a platform of 14 roadside sensor nodes on a commercial 5G network with delay-aware fusion; in
  its conflict scenarios, cooperation with the infrastructure raises "critical-frame completeness" from 33–46 % with
  the vehicle's own sensors to 86–100 %. *(abstract checked)* **Full text (read 2026-12-13, arXiv HTML v3, partly):**
  each node carries a LiDAR and two cameras on a light pole about 7.5 m high and runs detection, clustering, fusion
  and tracking locally on "an NVIDIA Jetson Orin NX (16 GB, 100 TOPS)" (section 4.1); nodes send structured outputs
  over 5G to a cloud server, which fuses them (sections 3 and 4). Its Table 2 (section 6.1.1, read verbatim on
  2026-12-15) gives 5G latency from the nodes to the cloud by payload, "per node per timestamp": bounding boxes of
  1–2 KB, mean 24.2 ms, median 19.8 ms, P95 38.2 ms, no drops; cropped point clouds of 30–40 KB, mean 44.3 ms, median
  44.6 ms, P95 64.7 ms, no drops; two compressed images of 500–600 KB, mean 2189.6 ms, median 2151.8 ms, P95 4266.4 ms,
  63.75 % dropped. The measurements come from the full 14-node deployment (section 6.1; the released dataset uses eight
  of the nodes); the server's location and the number of messages are not stated. The vehicle's own computation is not
  reported, and failing nodes are not discussed (late messages are).

**What phot can take from this.**

1. The range from [R11] (no navigation hardware on the robot) to [R12] (a large on-board model with extra views)
   shows that "perception in the space" covers very different splits; phot's arms (b) and (c) need a precise
   statement of what runs where, as section 3.5 proposes.
2. The abstracts report task success, completeness and latency; none of them reports the number and cost of the
   devices in the space against the robot-side compute saved, which is phot's question. [R13] reports robot-side
   power, the closest proxy found so far.
3. In [R11] the cameras are in a warehouse and in [R14]–[R16] the sensors are cameras and LiDARs on poles: far more
   capable than Dyne's microcontroller devices with 8×8-zone distance sensors. phot's arm (b) should include both a
   camera-class setting and a small-device setting, or say why only one.
4. Behaviour when the infrastructure fails is not discussed in these abstracts, nor in the full texts of [R12] and
   [R16] (read 2026-12-13; [R16] partly), which supports gap 3 of section 2.7.
5. [R16] is a direct example of the space-side cost that phot's metric 5.5 counts: one 100-TOPS edge computer per
   pole, in addition to its sensors. Its Table 2 also shows why arm (b) should hand over compact states (boxes, lists)
   rather than raw data: over the same 5G link, latency grows from tens of milliseconds for kilobyte payloads to
   seconds, with most messages dropped, for compressed images.

### 2.2 Cooperative perception for vehicles

Written 2026-12-05 by an AI assistant (Claude Code). Only arXiv abstracts were read so far, not the full papers;
numbers are given only where an abstract states them.

**Why it matters for phot.** Vehicles that share what they perceive with each other (V2V) or with sensors on the
roadside infrastructure (V2X, vehicle to everything) are the most studied case of a state computed partly outside
the agent that acts on it. The field usually distinguishes what is shared: raw sensor data (*early fusion*),
intermediate features of a neural network (*intermediate fusion*), or detected objects (*late fusion*). This maps
onto phot's arms: late fusion from roadside sensors resembles arm (b) handing a computed state to the robot, and
intermediate fusion resembles arm (c), where the receiver still runs part of the network.

- V2VNet [R5] sends compressed feature-map activations between nearby vehicles for joint detection and motion
  prediction, to see through occlusions and detect actors at long range; the abstract states that it meets
  bandwidth requirements but gives no number. *(abstract checked)*
- OPV2V [R6] is a simulated V2V dataset (CARLA plus a digital copy of a real town): over 70 scenes, 11,464 frames
  and 232,913 annotated 3D vehicle boxes; it benchmarks 16 models across early, late and intermediate fusion and
  reports that its attentive intermediate fusion works even at large compression rates. *(abstract checked)*
- DAIR-V2X [R7] is a real-world dataset for vehicle-infrastructure cooperative 3D detection (71,254 LiDAR and
  71,254 camera frames). Its abstract names the data transmission cost and the *temporal asynchrony* between
  vehicle and infrastructure sensors as part of the task, and its baseline is a late-fusion method with time
  compensation. *(abstract checked)*
- Where2comm [R8] shares only spatially sparse, perceptually important regions chosen by a spatial confidence map,
  and its abstract reports "more than 100,000×" lower communication volume (the baseline is not stated in the
  abstract) and adaptation to varying bandwidth; evaluated on OPV2V, V2X-Sim, DAIR-V2X and a drone dataset.
  *(abstract checked)*
- V2X-ViT [R9] fuses vehicles and infrastructure with a vision transformer and claims, qualitatively, robustness
  to asynchronous sharing, pose errors and heterogeneous agents, on a simulated dataset (CARLA, OpenCDA).
  *(abstract checked)*

**What phot can take from this.**

1. The early/intermediate/late split is a ready vocabulary for what arm (b) and arm (c) hand over, and for
   counting bytes (metric 5.4).
2. Delay between the sensors in the space and the receiver (DAIR-V2X's temporal asynchrony) and pose error between
   their frames are treated as first-class problems; phot's latency metric (5.3) and failure metric (5.6) should
   include them, not only the network delay.
3. In these abstracts, the reported costs are on the communication side (volume, bandwidth); none of them reports
   the receiver's compute or GPU use, which is phot's main metric (5.2). Whether the full papers do is to be checked.
4. These settings are outdoor driving at vehicle scale, with LiDAR and cameras on both sides. A room with small
   fixed devices, as in Dyne, has much smaller sensors and compute in the space; results do not transfer directly.

### 2.3 Occupancy and distance-field maps, and building them from fixed sensors

Written 2026-12-03 by an AI assistant (Claude Code). Sources were checked as stated in each bullet; only arXiv
abstracts were read so far, not the full papers.

**Representations.** A navigating robot usually needs one of two things from a map: whether a cell of space is
occupied (an occupancy grid or tree), or how far a point is from the nearest obstacle (a distance field). Planners
that optimise trajectories use the distance and its gradient, so a Euclidean signed distance field (ESDF) is the
common target.

- Voxblox [R1] builds an ESDF incrementally from a truncated signed distance field (TSDF). Its abstract states that
  TSDFs smooth sensor noise over many observations, that they can be built faster than OctoMap occupancy trees, that
  ESDFs built from them are more accurate than ESDFs from occupancy maps, and that the system runs in real time on a
  single CPU core on board a micro aerial vehicle. *(abstract checked; no numbers in the abstract)*
- FIESTA [R2] builds a global ESDF incrementally from an occupancy map, with separate update queues for inserted
  and deleted obstacles and a breadth-first update that touches as few cells as possible; integrated on a
  quadrotor. *(abstract checked; no numbers in the abstract)*
- nvblox [R3] moves TSDF and ESDF computation to a GPU and reports "up to a 177x speed-up in surface
  reconstruction, and up to a 31x improvement in distance field computation" over CPU methods; its motivation is
  that dense maps are computed on board, on constrained hardware, where CPU systems limit resolution or scale.
  *(abstract checked; baseline hardware not stated in the abstract)*
- OctoMap (occupancy octree; Hornung et al., Autonomous Robots, 2013) is the usual occupancy baseline. *(not checked
  in this run: the project page could not be reached from the session)*

**What this means for phot.** These systems, as described in their abstracts, run on the robot (arm a): the robot
integrates its own depth data and maintains the map. nvblox's motivation is direct evidence that map building is a
place where robot-side GPU is spent, which is the cost phot asks about. They also give phot candidate
representations to hand over in arm (b): a static ESDF or occupancy map of the room changes rarely and could be
sent once, while moving obstacles change the map continuously and set the bytes and latency of a hand-over.
Incremental update with insert and delete queues [R2] is the relevant mechanism for the moving part.

**From fixed sensors.** Dyne's room twin [R4] is one instance of building the distance field in the space rather
than on the robot: six microcontroller devices with 8×8-zone time-of-flight distance sensors each compute the
signed distance field of their own patch of a 4.0 m × 2.6 m room and exchange only patch-edge values with their
neighbours; the result is exported as USD and as MJCF for robot simulators. Dyne's own records estimate about
25–36 s until 80 % of the final surface coverage (simulator steps times a measured per-step time on the
microcontroller) and measure 1.3 s to export the room. *(checked in Dyne's repository, `README.md` and
`docs-site/results/room-twin-cost.md`)* Two consequences for the comparison: this is a time to build a static map,
not the latency for a moving obstacle, which Dyne does not yet report; and with eight-by-eight-zone sensors at
fixed positions, small or fast obstacles and occluded regions may be missed, so arm (b)'s detection of moving
obstacles needs its own sensor model in the design (section 3.4).

**Not yet covered (next runs).** Occupancy or distance maps built specifically from cameras or depth sensors fixed
in rooms, warehouses or at roadsides, and how often they are refreshed; this overlaps section 2.1 and will be
written there with checked sources.

### 2.4 On-robot perception and what it costs

Written 2026-12-07 by an AI assistant (Claude Code). Found by web search; only arXiv abstracts were read, not the
full papers. Numbers are given only where an abstract states them; they come from different tasks, datasets and
hardware and are not comparable with each other.

**Mapping and localisation on small computers.** These report the robot-side cost that phot's arm (a) carries.

- On a Raspberry Pi 5 with RGB-D input [R17], RTAB-Map's front end takes 38–74 ms per frame and its full pipeline
  150–462 ms, against 13–45 ms and 26–62 ms for ORB-SLAM3, on six TUM RGB-D sequences at three resolutions; timing
  repeats within 1–5 % but trajectory error varies by up to 27 % between identical runs. *(abstract checked)*
- A survey of semantic SLAM on embedded systems [R18], focused on an NVIDIA Jetson AGX Orin, reports that
  Gaussian-splatting SLAM needs more than 16 GB of memory, draws more than 15 W and is far from real time, and that
  semantic geometric SLAM is the most practical balance today. *(abstract checked)*

**Learned obstacle avoidance on a microcontroller.** The smallest end of arm (a).

- A 27 g nano-quadrotor runs a deep CNN for visual navigation on a GAP8 multi-core microcontroller at up to 18 Hz,
  flying up to 1.5 m/s without collisions [R19]. *(abstract checked)*
- Tiny-PULP-Dronets [R20] cut that network to 50× fewer parameters and 27× fewer multiply-accumulates "with similar
  flight performance". *(abstract checked)*
- When the same navigation network shares the GAP8 with an object detector [R21], it runs at 1.6 frames/s; the
  abstract reports obstacle avoidance succeeding with a probability of about 40 % for that setup and a mission
  success of 20–80 % in cluttered environments once other sensors are added. *(abstract checked)* This is a direct
  example of what phot's arm (a) risks: perception tasks on the robot compete for the same small processor.

**Splitting on-board perception over several small boards** (for G1-S's robot-side split, section 3.8).

- Split CNN inference across up to 8 networked microcontrollers [R22] partitions MobileNetV2 within layers to
  lower the peak RAM per microcontroller "while maintaining the practical end-to-end inference latency"; the
  abstract gives no latency or RAM figures. *(abstract checked)*
- Split learning across ESP32-S3 boards [R23] (the abstract speaks of split learning; whether the reported round
  trip includes training or only inference is to be checked in the paper) compares UDP, TCP, ESP-NOW and BLE between boards, with ESP-NOW best
  at a 3.6 s round trip (for MobileNet-V2 and ResNet50; the abstract does not say how latency changes with the
  number of boards). *(abstract checked)*

**What phot can take from this.**

1. Robot-side cost is reported as per-frame time, frame rate, memory and power, on named boards. phot's metric 5.2
   should use the same quantities, on named boards, and add a GPU-side lower bound only where a GPU is assumed.
2. Run-to-run variation can be large even when timing is stable ([R17]: up to 27 % in trajectory error), so pass
   conditions (section 6) need several seeds and a stated spread.
3. The microcontroller results show that obstacle avoidance alone fits on a very small processor, and that adding
   tasks lowers its rate sharply. Arm (a) should be posed at more than one robot size.
4. For splitting perception over boards on the robot, the abstracts found so far report memory per board and
   communication time between boards, not latency and accuracy against the number of boards, which is what 3.8
   asks. The latency figure in [R23] (seconds, over a radio link) is far from a control period; boards in one robot
   head would use a wired bus, which needs its own source.

### 2.5 Splitting perception between robot and space

Written 2026-12-09 by an AI assistant (Claude Code). Found by web search; only arXiv abstracts were read, not the
full papers. None of the abstracts below gives latency, bandwidth or accuracy numbers, so this section reports
their findings only qualitatively.

**General picture.** In the literature on running neural networks on a device and a nearby server, *split
computing* runs the first part of a network (the *head*) on the device and the rest (the *tail*) on an edge server,
sending intermediate features instead of raw data.

- A survey of split computing and early exiting [R30] states the motivation (continuous on-device inference drains
  batteries; offloading suffers delays from the channel, the network and server load) and that splitting "may reduce
  bandwidth usage as well as energy consumption". *(abstract checked)*
- A survey of network partitioning over cloud, edge and end devices [R31] classifies the methods along five
  dimensions: where parts are deployed, how finely the network is split, constraints, objectives and the algorithm
  that chooses the split. *(abstract checked)* This classification is a candidate frame for describing phot's
  arm (c) precisely (section 3.5).

**Measured on robots and drones.**

- A measurement study of mobile manipulation [R32] compares on-board, edge and cloud GPUs: the full workload does
  not fit on smaller on-board GPUs, larger on-board GPUs drain the battery "several hours faster", offloading eases
  both but its added network latency lowers task accuracy, and bandwidth makes naive cloud offloading impractical.
  *(abstract checked)*
- On a drone running a small vision-language model [R33], fully on-board, cloud and split deployments were compared
  across image resolutions and network conditions; "no deployment strategy is universally optimal". *(abstract
  checked)*
- On a Raspberry Pi testbed with a camera-to-manipulator pipeline [R34], static offloading to the edge lowered the
  robot's CPU load but increased tail latency and deadline misses; a controller that moved the task between robot
  and edge from measured latency and load lowered both. *(abstract checked)*
- A marker-detection network for SLAM split between a robot and an edge server over a real 5G testbed [R35] reports
  the trade-off between communication and computation across split points. *(abstract checked)*

**What phot can take from this.**

1. These works confirm phot's premise that the split moves cost between robot-side compute, bytes sent and latency,
   and they agree that no single split is best in all conditions. The best split depending on network conditions
   ([R33], [R34]) means arm (c) should be evaluated over a range of link qualities, not one.
2. Their setting differs from phot's arm (b): here the robot's *own* sensor data is processed partly elsewhere, while
   in arm (b) the space has its own sensors and computes a state the robot never sensed. Both are part of arm (c),
   and the design should name which kind of split it uses.
3. Tail latency and deadline misses ([R34]) matter more for collision avoidance than mean latency; metric 5.3 should
   report a high percentile, not only the mean.
4. Battery life ([R32]) is a robot-side cost not yet in phot's metrics; whether to add energy to 5.2 is an open
   question for the design.

### 2.6 Learned navigation versus classical maps with learned parts (for G2-S)

Written 2026-12-08 by an AI assistant (Claude Code). Found by web search; only arXiv abstracts were read, not the
full papers.

**Head-to-head comparisons.** Most comparisons found so far are between whole navigation systems (perception,
mapping and planning together), not between perception models alone.

- On a real robot in six homes [R24], modular systems (a classical pipeline with learned semantic sensing and
  exploration) reached a 90 % success rate, while an end-to-end policy dropped from 77 % in simulation to 23 % in
  the real world, which the abstract attributes to the gap between simulated and real images. *(abstract checked)*
- In two virtual-environment benchmarks [R25], hand-built classical agents outperformed the learning-based agents of
  the time; the learned agents avoided collisions and managed memory worse but handled ambiguity and noise better.
  *(abstract checked; no numbers in the abstract)*
- A modular system that builds an episodic semantic map [R26] outperformed both end-to-end and map-based baselines
  and won the CVPR 2020 Habitat object-goal challenge; its abstract says end-to-end methods are ineffective at
  exploration and long-term planning. *(abstract checked)*

**Training cost of the all-learned side.** For G2-S's metrics (training data, training compute, model size), the
abstracts found give little.

- For map-less end-to-end navigation [R27], pre-training on expert demonstrations reduced the training time to
  reach at least the same performance as plain reinforcement learning "by a factor of 5". *(abstract checked)* This
  is a reminder that the training cost of the all-learned arm depends strongly on how it is trained, which G2-S
  must fix in advance.
- None of [R24]–[R27] states model size or training data in its abstract. *(to be checked in the full papers)*

**Combining classical and learned parts.** What G2-S's second arm (a classical map with a small learned
correction) could look like.

- A high-level policy switches between a classical planner on a SLAM map and a neural planner [R28], trained fully
  in simulation and tested on a real LoCoBot robot. *(abstract checked)*
- A meta-reasoning rule switches between a classical velocity-space local planner and a reinforcement-learned one
  depending on the surroundings [R29], improving navigation time by 26 % on a live robot over each planner alone.
  *(abstract checked)*
- A search summary also pointed to work in which a learned module adds a correction command to a classical local
  planner's output; this was seen only in a survey's summary and is *not checked*.

**What phot can take from this.**

1. The published head-to-head results compare whole navigation systems on semantic tasks (finding objects), not
   the perception part on a collision-avoidance task. G2-S, as phot's question frames it, compares perception
   models with the planner held fixed; this does not seem to be what the abstracts found report, and needs to be
   confirmed in the full papers.
2. The works found combine learned and classical parts mostly by *switching* between them or by adding learned
   modules (semantics, exploration) to a classical pipeline; a learned *correction* of a classical map, as in G2-S's
   second arm, is not yet backed by a checked source.
3. The reported gap between simulation and the real world for end-to-end policies ([R24]) matters for phot, whose
   first comparison is in simulation: G2-S's result in simulation alone would not show this gap, and the note should
   say so when the design is written.
4. G2-S has to fix how the all-learned arm is trained (reinforcement, imitation, or both; [R27]), because training
   cost, one of its main metrics, depends on it.

### 2.7 What existing work leaves out for phot's question

Written 2026-12-10 by an AI assistant (Claude Code). A synthesis of sections 2.1 to 2.6 only; no new sources. Like
those sections, it rests on abstracts, not full papers, so each gap below means "not found in the abstracts read so
far" and should be checked against the full papers before the design relies on it.

| Gap | Where it shows | What phot would add | Section |
|---|---|---|---|
| The cost of the devices in the space is not set against the robot-side compute saved | 2.1 reports success, completeness and latency; 2.2 reports communication volume; none reports the number and cost of fixed devices next to the robot's compute | Report both on one table, per arm (metrics 5.2 and 5.5 together) | 2.1, 2.2 |
| The receiver's compute is rarely reported | Cooperative perception (2.2) and infrastructure perception (2.1) report bytes and latency, not what the receiving robot or vehicle computes; offloading studies (2.5) report on-board load and power for the robot's own data | Measure robot-side operations, memory and a GPU-side lower bound in every arm | 2.1, 2.2, 2.5 |
| Failure of the devices in the space | Not discussed in the infrastructure abstracts (2.1); 2.2 treats delay, asynchrony and pose error, not devices dropping out | Remove devices and cut the link during runs; report success, collisions and fallback (metric 5.6) | 2.1, 2.2 |
| Latency for a moving obstacle, end to end | Infrastructure works report processing or perception latency (2.1); Dyne reports time to build a static room map (2.3); tail latency matters (2.5) | Time from an obstacle's move to the robot's knowledge of it, with a high percentile (metric 5.3) | 2.1, 2.3, 2.5 |
| Small devices in the space | The space-side sensors found are cameras and LiDARs on poles or in warehouses (2.1, 2.2); Dyne's microcontroller devices are a much smaller class (2.3) | Pose arm (b) with both a camera-class and a small-device setting, or say why one | 2.1, 2.3 |
| Splitting perception over several boards on the robot | Split inference on microcontrollers reports memory per board and radio round-trips (2.4), not latency and accuracy against the number of boards on one robot | Section 3.8: latency and accuracy as the number of boards changes, over a wired bus | 2.4 |
| The perception part alone, with the planner fixed | Learned-versus-classical comparisons are between whole navigation systems, often on semantic tasks (2.6) | G2-S compares perception models with the same planner and task | 2.6 |
| A learned correction of a classical map | Combinations found switch between learned and classical planners or add learned modules (2.6) | G2-S's second arm, once a checked source or a clear definition supports it | 2.6 |
| Comparisons at equal task success | Works report different success rates at different costs; none found holds success equal and compares cost | Tune each arm to the same target success and compare costs (section 3.6) | all |

**Caveats.** The gaps are in what was found and read, not proven absences. Several works are recent preprints. A
gap is also not a claim that filling it will favour any arm; phot reports where computing in the space is worse as
well as where it is better.

## 3. Design of the first comparison, G1-S (an effect study in simulation)

Written 2026-12-11 by an AI assistant (Claude Code). **A proposal, not a decision.** It follows the maintainer's
decisions of 2026-12-11 (pena-meta `decisions/2026-12-11-dyne-as-partitioning-library.md` and
`decisions/2026-12-11-effect-studies-first-comparisons.md`): phot runs its effect study in simulation now, CPU only,
with no hardware and no new equipment, and has **one first comparison**, with results due by the end of January
2027. Those decisions replace the earlier rule of research and design only until 2027-02-21, and replace the
navigation task of the previous draft of this section (whose choices D1–D5 the coordinator answered on 2026-12-10 in
issue #2; the answers that still apply are kept below). Hypotheses and pass conditions are written in a separate
design record, following gal's shared definitions (expected by about the end of December), before anything is
measured. Facts about the room are from Dyne's `docs/en/tutorial-room.md` (checked 2026-12-11).

### 3.1 What is compared

Three set-ups estimate the same thing for the same robot in the same room:

| Set-up | Who senses | Who computes | Variants |
|---|---|---|---|
| S1 robot alone | the robot's own sensors | the robot | S1a on a GPU inside the robot; S1b the robot sends its data to the cloud |
| S2 space alone | devices in the space | the devices in the space | — |
| S3 shared | the robot and the devices | the robot and the devices, in one network | how the work is split (3.6) |

What is estimated is the state around the robot that it needs to move: **obstacle positions, the room's shape, and
nearby physical fields**. The robot's control is **not** compared: it moves along a fixed path.

### 3.2 Room and ground truth

- **Room:** the furnished room of Dyne's room tutorial: 3.6 m × 2.7 m, walls, a desk, a bed and a bookshelf, defined by
  a scene file in Dyne (`crates/dyne-sim2d/scenes/room6.txt`). The scene file is the ground truth for the shape.
- **Devices in the space (as in the tutorial):** nine devices, each with six distance sensors in different directions
  and one thermometer, plus three thermometers on the walls. In this comparison the devices' distance sensors are
  modelled as planar range scanners, the same kind as the robot's (3.3). Inertial measurement units (IMUs) in the space are
  listed in the decision as a possible sensor; they are placed on movable furniture, to detect that it moved (Q3,
  decided 2026-12-11).
- **Fields:** the tutorial's made-up temperature field (a heater on one wall, a window on another) is the ground truth
  for "nearby physical fields". phot estimates fields only as part of what the robot needs; comparing architectures
  for field prediction stays with stokes.
- **Moving obstacles** (Q1, decided 2026-12-11): the static tutorial room is the base case; one or two seeded moving
  obstacles (discs with a person-like size and speed) and one scenario where a piece of furniture is moved are added,
  so that "obstacle positions" include things that change.
- **Version:** the room and any Dyne solvers are used at a stated dyne commit (coordinator's condition of
  2026-12-10). A change phot needs in Dyne is a dyne issue, not a change made in phot.

### 3.3 The robot

- A circular base moving along a **fixed path** through the free space at a fixed speed (several paths, chosen
  before measuring), so that what it needs to know is the same in every set-up.
- **Same kinds of sensors in every set-up** (the maintainer's decision on vision of 2026-12-11, relayed by the
  coordinating agent in issue #2; pena-meta PR #60): the robot and the devices in the space carry planar range
  scanners (ray-cast in the plane), thermometers and IMUs, with range, field of view, resolution, rate and noise as
  stated parameters. No set-up uses a depth camera or other camera.
- **Not a claim:** leaving cameras out of this first comparison is a choice for this comparison only. PENA may use
  cameras; a comparison with cameras in every set-up can follow as a separate comparison.

### 3.4 Measures (as in the decision; definitions follow gal's)

| Measure | Meaning here |
|---|---|
| Accuracy of the estimate | errors of obstacle positions, of the room's shape near the robot (for example the signed distance at points around the robot) and of the field near the robot, against the ground truth |
| Data sent | bytes per step: robot to cloud (S1b), devices to the robot (S2), and in both directions (S3) |
| Computation on each device | operations and memory on the robot, on each device in the space and in the cloud; for a GPU, the operations it would run and a lower bound on its time, not a measured GPU |
| Delay of one step | from a sensor reading to the estimate being available on the robot, counting computation and the network model |
| Blind spots that remain | the share of the area the robot needs that no sensor in the set-up has seen, along the path |

These map onto metrics 5.1–5.5 and 5.7 of this note; task success and collisions (5.1) do not apply, since the
robot's path is fixed. Total cost of sensors and computers, and radio energy, are also named in the decision; price
assumptions are used only after the maintainer agrees to them, and energy uses dyne's ESP32 measurements when they
exist.

### 3.5 Simulation

- A purpose-built 2D simulator on the same grid (the coordinator's answer to D5 on 2026-12-10), CPU only; GPU and
  cloud computation are counted, not run.
- **Check before any comparison** (coordinator's condition): the simulator's ray casts against the same room loaded
  from Dyne's MJCF export in MuJoCo, agreeing within a tolerance stated in the design record.
- Network: delay, jitter, loss and bandwidth are seeded parameters, including the cloud link of S1b; their values
  need cited sources before use.
- Same seed and same machine give the same result, checked by a test.

### 3.6 How the work is split in S3 and inside the robot

- S3 variants: (i) the devices hand over the room's shape and the field once and then changes, and the robot
  estimates nearby obstacles itself; (ii) the devices also track obstacles, and the robot keeps a short-range check
  with its own sensor; offloading the robot's own data to the devices is left out as an existing-work reference
  point, not because it is worse (coordinator's note on D3).
- Inside the robot (section 3.8 of the earlier draft, kept): one board, or several boards exchanging values with
  their neighbours; for each, the number of boards, and the delay and accuracy as the number changes.

### 3.7 What simulation cannot measure

Recorded as limits, out of scope until 2027-02-21: delay on real hardware, real energy of devices other than the
ESP32, and ease of use.

### 3.8 Not in this first comparison

Navigation with a planner and task success (the previous draft), G2-S (section 4), and the combined set-up of a twin
and a robot in one network (use e), which joins only after prediction, perception and control have results.

### 3.9 Open questions

| # | Question | Recommendation | Who decides |
|---|---|---|---|
| Q1 | Moving obstacles in the first comparison | **decided 2026-12-11:** one or two seeded moving discs, plus one moved-furniture scenario; the static room stays the base case | coordinator (decided) |
| Q2 | The robot's sensors | **decided 2026-12-11:** the same kinds of sensors in every set-up (planar range scanners, thermometers, IMUs); no cameras in this comparison | maintainer (decided) |
| Q3 | Where IMUs in the space are used | **decided 2026-12-11:** on movable furniture, to detect that it moved | coordinator (decided) |
| Q4 | Using Dyne's simulator and solvers at a pinned commit | **decided 2026-12-11:** yes, `dyne-sim2d` and the solvers at a pinned dyne commit; the `contracts.md` row is proposed in pena-meta and is the maintainer's; the pin moves to the new twin repository in its own issue when the twin moves | coordinator (decided); `contracts.md` change: maintainer |
| Q5 | Prices of sensors and computers | proposed with sources in the design record | maintainer |
| Q6 | Hypotheses and pass conditions | written in the design record after gal's definitions | maintainer |

## 4. Design of the second comparison, G2-S (to be built after 2027-02-21)

*Not part of the first comparison (maintainer's decision of 2026-12-11: one first comparison per model). Kept as an
outline for later.*

Kept as an outline on purpose: the second comparison is planned for after 2027-02-21. Points to work out then:

- 4.1 Same task, rooms and obstacles as G1-S where possible, so that results can be read together.
- 4.2 Arms: an all-learned perception model (sensor input to the state the planner or policy uses) versus a
  classical map (occupancy or distance field, built from fixed sensors or on the robot) with a small learned
  correction (for example for moving obstacles or sensor errors).
- 4.3 Same task success; compare training data, training compute and model size; also inference cost on the robot,
  so that G2-S can be read against G1-S's metrics.
- 4.4 What the learned correction is allowed to see and output, so that the classical map is not silently replaced.

## 5. Metrics

The measures of the first comparison were fixed, in gal's shared form, in the design record
([`docs/design/2026-12-12-first-comparison-perception.md`](../design/2026-12-12-first-comparison-perception.md), section "Measures (in gal's form)", with the sections
on map traffic, failure and message loss). That record is the source for definitions and units; the list below maps
this note's outline to it. How other work reports each measure is given per topic in section 2, as far as the
abstracts say; no further survey was made.

5.1 to 5.6 are for G1-S; 5.7 and 5.8 are added for G1-S's robot-side split and for G2-S.

- 5.1 Task success and collisions (with obstacles, walls, people). Not measured in the first comparison: the robot
  follows fixed paths cleared of the room and devices, and its control is not compared (gal's part).
- 5.2 Robot-side compute: operations per second, memory, and a lower bound on GPU-side work (for example from a
  roofline-style estimate), stating which numbers are measured and which are bounds. In the record: operations and
  memory per step in three columns (total, central part, largest edge device); GPU work for S1a as counted
  operations and a lower bound on time from a stated peak rate.
- 5.3 Latency from a change in the room to the robot's knowledge of it. In the record: delay in simulation steps,
  counted exactly, from a change to the estimate on the robot within the accuracy bound.
- 5.4 Bytes sent to the robot (per second and per change). In the record: bytes per step, split by link, and map
  traffic counted by one rule (every change, or changes above 5 mm).
- 5.5 Number and cost of devices in the space (cost class, not prices of specific purchases). In the record:
  number of devices and boards only; no cost in this comparison (the maintainer's M5).
- 5.6 Behaviour when devices fail or the link to the robot is lost: success and collisions as devices are removed
  or the link drops, and how the robot falls back. In the record: a region of Dyne's split failing, the link to the
  robot lost, and message loss of 0–30 % (independent, and in bursts).
- 5.7 For the robot-side split (3.8): number of boards, and latency and accuracy against the number of boards;
  whether the control period is kept when body boards take part.
- 5.8 For G2-S: training data (samples or simulated hours), training compute, model size (parameters and memory),
  and robot-side inference cost.

## 6. Pass conditions (proposals for the maintainer)

Decided by the maintainer on 2026-12-13 and written in the design record
([`docs/design/2026-12-12-first-comparison-perception.md`](../design/2026-12-12-first-comparison-perception.md), sections "Pass conditions" and "Hypotheses"), with
gal's rule for "differ" (at least 5 seeds each and per-seed ranges that do not overlap). Later hypotheses (map
traffic, failure, message loss, the raw-or-summary crossover) were each written in the record before running.

## 7. Open questions

- Section 2 rests on abstracts; the full papers have not been read, so the reported numbers there are not checked.
- G2-S (section 4): which learned model, what training data, and how its cost is read against G1-S's measures.
- Prices of sensors and computers (3.9, Q5): not used in the first comparison; to be proposed with sources and agreed
  by the maintainer before any cost column is added.
- S1a's GPU time: needs the maintainer's figures for the robot's GPU; until then only operations are counted.
- Devices coming back after a failure (rejoin) and a shared outage of both link directions are not yet measured.

## References

To be added as sections are written. Each entry states whether it was checked.

- [R1] H. Oleynikova, Z. Taylor, M. Fehr, J. Nieto, R. Siegwart. Voxblox: Incremental 3D Euclidean Signed
  Distance Fields for On-Board MAV Planning. IROS 2017. arXiv:1611.03631. *(abstract checked 2026-12-03)*
- [R2] L. Han, F. Gao, B. Zhou, S. Shen. FIESTA: Fast Incremental Euclidean Distance Fields for Online Motion
  Planning of Aerial Robots. IROS 2019. arXiv:1903.02144. *(abstract checked 2026-12-03)*
- [R3] A. Millane, H. Oleynikova, E. Wirbel, R. Steiner, V. Ramasamy, D. Tingdahl, R. Siegwart. nvblox:
  GPU-Accelerated Incremental Signed Distance Field Mapping. ICRA 2024. arXiv:2311.00626. *(abstract checked
  2026-12-03)*
- [R4] Dyne, physical-edge-native/dyne: `README.md` and `docs-site/results/room-twin-cost.md` at the main branch of
  2026-12-03. *(checked)*
- [R5] T.-H. Wang, S. Manivasagam, M. Liang, B. Yang, W. Zeng, J. Tu, R. Urtasun. V2VNet: Vehicle-to-Vehicle
  Communication for Joint Perception and Prediction. ECCV 2020. arXiv:2008.07519. *(abstract checked 2026-12-05)*
- [R6] R. Xu, H. Xiang, X. Xia, X. Han, J. Li, J. Ma. OPV2V: An Open Benchmark Dataset and Fusion Pipeline for
  Perception with Vehicle-to-Vehicle Communication. ICRA 2022. arXiv:2109.07644. *(abstract checked 2026-12-05)*
- [R7] H. Yu et al. DAIR-V2X: A Large-Scale Dataset for Vehicle-Infrastructure Cooperative 3D Object Detection.
  CVPR 2022. arXiv:2204.05575. *(abstract checked 2026-12-05)*
- [R8] Y. Hu, S. Fang, Z. Lei, Y. Zhong, S. Chen. Where2comm: Communication-Efficient Collaborative Perception via
  Spatial Confidence Maps. NeurIPS 2022. arXiv:2209.12836. *(abstract checked 2026-12-05)*
- [R9] R. Xu, H. Xiang, Z. Tu, X. Xia, M.-H. Yang, J. Ma. V2X-ViT: Vehicle-to-Everything Cooperative Perception
  with Vision Transformer. ECCV 2022. arXiv:2203.10638. *(abstract checked 2026-12-05)*
- [R10] E. Brorsson et al. Infrastructure-based Autonomous Mobile Robots for Internal Logistics -- Challenges and
  Future Perspectives. arXiv:2512.15215, 2025. *(abstract checked 2026-12-06)*
- [R11] L. Robinson, B. Ramtoula, A. Izaaryene, P. Newman, D. De Martini. Multi-Robot Planning and Control from
  CCTV Camera Networks in a Real Warehouse. arXiv:2606.06762, 2026. *(abstract checked 2026-12-06)*
- [R12] L. Vierling, B. Ramtoula, L. Robinson, R. Clark, D. De Martini. InfraVLA: Extending Vision-Language-Action
  Navigation with Infrastructure Cameras. arXiv:2609.33647, 2026 (submitted to ICRA 2027). *(abstract checked
  2026-12-06)*
- [R13] A. Zahir et al. vAccSOL: Efficient and Transparent AI Vision Offloading for Mobile Robots.
  arXiv:2603.16685, 2026. *(abstract checked 2026-12-06)*
- [R14] R. Zhang, D. Meng, S. Shen, Z. Zou, H. Li, H. X. Liu. MSight: An Edge-Cloud Infrastructure-based Perception
  System for Connected Automated Vehicles. arXiv:2310.05290, 2023. *(abstract checked 2026-12-06)*
- [R15] F. Ahmad, C. S. Shin, W. Pang, B. Leong, P. Ghosh, R. Govindan. Cooperative Infrastructure Perception.
  arXiv:2207.08930, 2022. *(abstract checked 2026-12-06)*
- [R16] M. Ning et al. CoInfra: A Large-Scale Cooperative Infrastructure Perception System and Dataset for
  Vehicle-Infrastructure Cooperation in Adverse Weather. arXiv:2507.02245, 2025. *(abstract checked 2026-12-06; full
  text v3 read 2026-12-13 and 2026-12-15, including Table 2)*
- [R17] H. Patil, J. Joshi, R. Saluja, G. Ramakrishnan. RGB-D SLAM on the Edge: Benchmarking and Profiling RTAB-Map
  and ORB-SLAM3 on the Raspberry Pi 5. arXiv:2611.16472, 2026. *(abstract checked 2026-12-07)*
- [R18] C. Galagain, M. Poreba, F. Goulette. Is Semantic SLAM Ready for Embedded Systems? A Comparative Survey.
  Robotics and Autonomous Systems (accepted). arXiv:2505.12384. *(abstract checked 2026-12-07)*
- [R19] D. Palossi, F. Conti, L. Benini. An Open Source and Open Hardware Deep Learning-powered Visual Navigation
  Engine for Autonomous Nano-UAVs. DCOSS 2019. arXiv:1905.04166. *(abstract checked 2026-12-07)*
- [R20] L. Lamberti et al. Tiny-PULP-Dronets: Squeezing Neural Networks for Faster and Lighter Inference on
  Multi-Tasking Autonomous Nano-Drones. AICAS 2022 (as stated on the arXiv page). arXiv:2407.02405. *(abstract
  checked 2026-12-07)*
- [R21] M. Pourjabar et al. Multi-sensory Anti-collision Design for Autonomous Nano-swarm Exploration.
  arXiv:2312.13086, 2023. *(abstract checked 2026-12-07)*
- [R22] J. Lu, S. Suresh, H. Liu, Q. Hong, Q. Wang. Split CNN Inference on Networked Microcontrollers. IEEE WoWMoM
  2026. arXiv:2605.09357. *(abstract checked 2026-12-07)*
- [R23] Z. Jenhani, M. Bensalem, J. Dizdarević, A. Jukan. Optimizing Split Learning Latency in TinyML-Based IoT
  Systems. arXiv:2507.16594, 2025. *(abstract checked 2026-12-07)*
- [R24] T. Gervet, S. Chintala, D. Batra, J. Malik, D. S. Chaplot. Navigating to Objects in the Real World.
  arXiv:2212.00922, 2022 (submitted to Science Robotics, as stated on the arXiv page). *(abstract checked 2026-12-08)*
- [R25] N. Kojima, J. Deng. To Learn or Not to Learn: Analyzing the Role of Learning for Navigation in Virtual
  Environments. arXiv:1907.11770, 2019. *(abstract checked 2026-12-08)*
- [R26] D. S. Chaplot, D. Gandhi, A. Gupta, R. Salakhutdinov. Object Goal Navigation using Goal-Oriented Semantic
  Exploration. arXiv:2007.00643, 2020. *(abstract checked 2026-12-08)*
- [R27] M. Pfeiffer et al. Reinforced Imitation: Sample Efficient Deep Reinforcement Learning for Map-less
  Navigation by Leveraging Prior Demonstrations. arXiv:1805.07095, 2018 (submitted to IEEE Robotics and Automation
  Letters, as stated on the arXiv page). *(abstract checked 2026-12-08)*
- [R28] S. Dey, A. Sadek, G. Monaci, B. Chidlovskii, C. Wolf. Learning whom to trust in navigation: dynamically
  switching between classical and neural planning. IROS 2023. arXiv:2307.16710. *(abstract checked 2026-12-08)*
- [R29] V. D. Sharma, J. Lee, M. Andrews, I. Hadžić. Hybrid Classical/RL Local Planner for Ground Robot Navigation.
  arXiv:2410.03066, 2024. *(abstract checked 2026-12-08)*
- [R30] Y. Matsubara, M. Levorato, F. Restuccia. Split Computing and Early Exiting for Deep Learning Applications:
  Survey and Research Challenges. ACM Computing Surveys 55(5), 2022. arXiv:2103.04505. *(abstract checked
  2026-12-09)*
- [R31] D. Xu, X. He, T. Su, Z. Wang. A Survey on Deep Neural Network Partition over Cloud, Edge and End Devices.
  arXiv:2304.10020, 2023. *(abstract checked 2026-12-09)*
- [R32] S. Pohland et al. Offload or Overload: A Platform Measurement Study of Mobile Robotic Manipulation
  Workloads. arXiv:2603.18284, 2026. *(abstract checked 2026-12-09)*
- [R33] Z. Azimi, R. Farahani, S. Dustdar, C. Timmerer. Cloud, Edge, or Split? Profiling Onboard and Split
  Vision-Language Model Deployment for Drone AI. iEdge 2026. arXiv:2609.25415. *(abstract checked 2026-12-09)*
- [R34] T. Tran, J. Kua, T. Hoang, M. Tran, H. Lyu, J. Jin. Edge-Based QoS-Aware Adaptive Task Placement: A
  Closed-Loop Control in Multi-Robot Systems. IEEE INDIN 2026. arXiv:2606.00552. *(abstract checked 2026-12-09)*
- [R35] B. Radovanovic, V. Ninkovic, K. Vidojevic, B. Bajic Papuga, D. Vukobratovic. A Semantic Communication
  Approach to Fiducial Marker Processing in 5G-Enabled Edge SLAM. IEEE CSCN 2026. arXiv:2608.09620. *(abstract
  checked 2026-12-09)*
