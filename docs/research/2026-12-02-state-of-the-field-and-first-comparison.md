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
- 2.3 Occupancy and distance-field maps from fixed sensors: occupancy grids, signed and Euclidean distance fields,
  their incremental update, and how fixed sensors (cameras, depth and range sensors) build them; Dyne's room twin
  as one instance.
- 2.4 On-robot perception for navigation (arm a): typical pipelines (localization, mapping, obstacle detection
  and tracking) and how their compute, memory and GPU use are reported.
- 2.5 Splitting perception between robot and space (arm c): offloading and edge-computing studies, and what is
  known about the trade-off between robot-side compute, bytes sent and latency.
- 2.6 What existing work leaves out for phot's question (to be filled from 2.1 to 2.5), for example counting the
  devices in the space as a cost, or measuring behaviour when devices fail.

## 3. Design of the first comparison (to be built after 2027-02-21)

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

## 4. Metrics

To be written: definition, unit and how other work reports each.

- 4.1 Task success and collisions (with obstacles, walls, people).
- 4.2 Robot-side compute: operations per second, memory, and a lower bound on GPU-side work (for example from a
  roofline-style estimate), stating which numbers are measured and which are bounds.
- 4.3 Latency from a change in the room to the robot's knowledge of it.
- 4.4 Bytes sent to the robot (per second and per change).
- 4.5 Number and cost of devices in the space (cost class, not prices of specific purchases).
- 4.6 Behaviour when devices fail or the link to the robot is lost: success and collisions as devices are removed
  or the link drops, and how the robot falls back.

## 5. Pass conditions (proposals for the maintainer)

To be written. Proposals only; the maintainer fixes them before any experiment (a `needs-maintainer` question).
Each condition states what is compared, the threshold, the number of seeds and how uncertainty is reported.

## 6. Open questions

To be collected while writing sections 2 to 5.

## References

To be added as sections are written. Each entry states whether it was checked.
