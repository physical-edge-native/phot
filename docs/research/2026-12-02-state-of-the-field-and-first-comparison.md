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

- 2.1 Infrastructure-assisted perception: sensors and computers fixed in the space (rooms, warehouses, roadside
  units) that compute the state of the space and hand it to robots or vehicles.
- 2.2 Cooperative perception for vehicles: what is shared (raw sensor data, intermediate features, detected
  objects), its bandwidth and latency, and how robustness to delay, pose error and dropped messages is evaluated;
  existing datasets and simulators.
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
