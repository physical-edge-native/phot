# State of the field, and the design of the first comparison

Date: 2026-12-02. Issue: [#2](https://github.com/physical-edge-native/phot/issues/2). Written by an AI assistant
(Claude Code). **Status: outline only.** Scheduled runs fill in one section at a time, each as a pull request
linked to issue #2. Sources are cited only as far as they were checked; anything taken from an abstract or a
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

To be written. For each topic: representative systems and papers, what is computed where, what is sent and how
much, reported latency, what is reported about the cost on the receiving side, and what happens when a sensor or
the link fails.

- 2.1 Infrastructure-assisted perception: see 2.1 below.
- 2.2 Cooperative perception for vehicles: see 2.2 below.
- 2.3 Occupancy and distance-field maps from fixed sensors: see 2.3 below.
- 2.4 On-robot perception for navigation (arm a): typical pipelines (localization, mapping, obstacle detection
  and tracking) and how their compute, memory and GPU use are reported; perception split over several small
  on-board processors, and what is known about latency and accuracy as the number of processors changes.
- 2.5 Splitting perception between robot and space (arm c): offloading and edge-computing studies, and what is
  known about the trade-off between robot-side compute, bytes sent and latency.
- 2.6 Learned perception versus classical maps with a learned correction (for G2-S): end-to-end learned
  navigation from sensor input, learned corrections or residuals on top of occupancy or distance-field maps, and
  how training data, training compute and model size are reported.
- 2.7 What existing work leaves out for phot's question (to be filled from 2.1 to 2.6), for example counting the
  devices in the space as a cost, or measuring behaviour when devices fail.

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
  in which the robot still runs a large model and the fixed cameras add inputs; the abstract does not report the
  robot-side compute. *(abstract checked; a statement about inference time growing with the number of camera views
  appeared in a search summary and is not checked)*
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
  the vehicle's own sensors to 86–100 %. *(abstract checked)*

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
4. Behaviour when the infrastructure fails is not discussed in these abstracts; to be checked in the full papers.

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

## 3. Design of the first comparison, G1-S (to be built after 2027-02-21)

To be written. Proposal to work out:

- 3.1 Task: navigation and obstacle avoidance from a start to a goal in simulated rooms.
- 3.2 Rooms: built from Dyne's room exports (USD, MJCF; Z up, metres, per the environment export contract in
  pena-meta `contracts.md`), several sizes and layouts; moving obstacles (people-like and object-like) with seeded
  trajectories.
- 3.3 Robot: a simple mobile base in simulation; its on-board sensors for arm (a).
- 3.4 Devices in the space for arm (b): number, placement and sensor kind, chosen so that their cost can be
  counted; what they hand to the robot (map, occupancy, obstacles, robot position) and at what rate.
- 3.5 Arm (c): which parts are computed on the robot and which in the space.
- 3.6 Fairness: same rooms, obstacle trajectories, seeds and planner for all arms; arms compared at the same task
  success (how "the same" is set, for example by tuning each arm to a target success rate, to be decided).
- 3.7 Simulator and CPU-only small version for CI; deterministic with the same seed on the same machine.
- 3.8 How the robot-side perception is split (within arms a and c): one board in the head; several boards in the
  head exchanging values with their neighbours; boards elsewhere on the body taking part, only if the control
  period is not disturbed. For each: the number of boards needed, and latency and accuracy as the number changes.
  A quadruped's head drawn to hold up to three small boards (erg) is one concrete case to check against.

## 4. Design of the second comparison, G2-S (to be built after 2027-02-21)

To be written. Proposal to work out:

- 4.1 Same task, rooms and obstacles as G1-S where possible, so that results can be read together.
- 4.2 Arms: an all-learned perception model (sensor input to the state the planner or policy uses) versus a
  classical map (occupancy or distance field, built from fixed sensors or on the robot) with a small learned
  correction (for example for moving obstacles or sensor errors).
- 4.3 Same task success; compare training data, training compute and model size; also inference cost on the robot,
  so that G2-S can be read against G1-S's metrics.
- 4.4 What the learned correction is allowed to see and output, so that the classical map is not silently replaced.

## 5. Metrics

To be written: definition, unit and how other work reports each. 5.1 to 5.6 are for G1-S; 5.7 and 5.8 are
added for G1-S's robot-side split and for G2-S.

- 5.1 Task success and collisions (with obstacles, walls, people).
- 5.2 Robot-side compute: operations per second, memory, and a lower bound on GPU-side work (for example from a
  roofline-style estimate), stating which numbers are measured and which are bounds.
- 5.3 Latency from a change in the room to the robot's knowledge of it.
- 5.4 Bytes sent to the robot (per second and per change).
- 5.5 Number and cost of devices in the space (cost class, not prices of specific purchases).
- 5.6 Behaviour when devices fail or the link to the robot is lost: success and collisions as devices are removed
  or the link drops, and how the robot falls back.
- 5.7 For the robot-side split (3.8): number of boards, and latency and accuracy against the number of boards;
  whether the control period is kept when body boards take part.
- 5.8 For G2-S: training data (samples or simulated hours), training compute, model size (parameters and memory),
  and robot-side inference cost.

## 6. Pass conditions (proposals for the maintainer)

To be written. Proposals only; the maintainer fixes them before any experiment (a `needs-maintainer` question).
Each condition states what is compared, the threshold, the number of seeds and how uncertainty is reported.

## 7. Open questions

To be collected while writing sections 2 to 6.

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
  Vehicle-Infrastructure Cooperation in Adverse Weather. arXiv:2507.02245, 2025. *(abstract checked 2026-12-06)*
