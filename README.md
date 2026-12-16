# phot

For a task that needs to know the state of a space, how much perception computation does a robot need to carry
when that state is computed on the robot, by devices in the space, or by both? Part of the
[Physical-Edge Native Architecture](https://physical-edge-native.github.io/) project (PENA).

**Status: early: the first comparison has been run in simulation (robot only, devices in the space only, both;
non-visual sensors in Dyne's tutorial room). Its results are recorded as measured under the shared comparison rules,
including where the set-ups with devices in the space are worse ([results record](docs/results/2026-12-16-first-comparison-results.md));
not tuned, simulated network only, no hardware.**

## The question

A robot moving through a room without hitting anything needs to know the room: walls and furniture, which space
is free, objects, people, and where the robot itself is. That knowledge can be computed in three ways:

- **(a) on the robot**, from its own sensors;
- **(b) by devices placed in the space**, which compute the state and hand it to the robot;
- **(c) by both**.

phot compares these arms on the same task at the same task success, and reports what each costs:

- task success and collisions;
- compute on the robot (operations, memory, and a lower bound on what a GPU would have to do);
- latency from a change in the room to the robot knowing about it;
- bytes sent to the robot;
- the number and cost of devices in the space;
- behaviour when devices fail or the link to the robot is lost.

phot does not claim that any approach, PENA's included, is better. The measured differences, including where
computing in the space is worse, are the result.

Perception here means geometry, occupancy, objects, people and a robot's position. Physical fields governed by
equations (temperature, humidity, airflow, sound, vibration) are evaluated in the sibling repository
[stokes](https://github.com/physical-edge-native/stokes); robot control in
[gal](https://github.com/physical-edge-native/gal).

## Plan

1. December 2026 to February 2027: a research note on the state of the field and the design of the first
   comparison, in [`docs/research/`](docs/research/). The metrics and pass conditions are fixed before any
   experiment.
2. After 2027-02-21: the first comparison, navigation and obstacle avoidance in simulated rooms (built from
   [Dyne](https://github.com/physical-edge-native/dyne)'s room exports) with moving obstacles.

The decision that started phot:
[pena-meta `decisions/2026-12-02-evaluation-repositories-and-erg-comparison.md`](https://github.com/physical-edge-native/pena-meta/blob/main/decisions/2026-12-02-evaluation-repositories-and-erg-comparison.md).

This README was written by an AI assistant (Claude Code) for the maintainer.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.
