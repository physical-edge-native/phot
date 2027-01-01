# phot

For telling the state of a space from sensors, what does each architecture of an observation model gain and lose?
phot compares them along two axes:

- **how the model is built**: one large model that sees every sensor, many small models that exchange values only with
  their neighbours (with or without a small global model), or classical methods;
- **where it computes**: on the robot, on devices in the space, or on both.

Part of the [Physical-Edge Native Architecture](https://physical-edge-native.github.io/) project (PENA).

**Status: early. Only the second axis has been compared so far, in simulation (robot only, devices in the space only,
both; non-visual sensors in Dyne's tutorial room). Its results are recorded as measured under the shared comparison rules,
including where the set-ups with devices in the space are worse ([results record](docs/results/2026-12-16-first-comparison-results.md));
not tuned, simulated network only, no hardware.**

## The question

A robot moving through a room without hitting anything needs to know the room: walls and furniture, which space
is free, objects, people, and where the robot itself is. An observation model works that state out from sensors.

The first axis is how the model is built. One model can see every sensor at once; or many small models can each
see the sensors near them and exchange values with their neighbours, with or without a small global model; or a
classical method can do it without learning. This axis has not been compared yet.

The second axis is where the model computes:

- **(a) on the robot**, from its own sensors;
- **(b) on devices placed in the space**, which compute the state and hand it to the robot;
- **(c) on both**.

phot compares these on the same task and reports what each costs:

- how well the state is known, and task success and collisions;
- compute on the robot (operations, memory, and a lower bound on what a GPU would have to do);
- latency from a change in the room to the robot knowing about it;
- bytes sent to the robot;
- the number and cost of devices in the space;
- behaviour when devices fail or the link to the robot is lost.

phot does not claim that any architecture or place, PENA's included, is better. The measured differences, including where
computing in the space is worse, are the result.

Perception here means geometry, occupancy, objects, people and a robot's position. Physical fields governed by
equations (temperature, humidity, airflow, sound, vibration) are evaluated in the sibling repository
[stokes](https://github.com/physical-edge-native/stokes); robot control in
[gal](https://github.com/physical-edge-native/gal).

## Plan

1. Where the model computes: the first comparison is done in simulation, with its metrics and pass conditions written
   before it was run ([design record](docs/design/2026-12-12-first-comparison-perception.md)).
2. How the model is built: not started. Its hypotheses, metrics and pass conditions will be written in a design
   record before anything is measured.

The decision that started phot:
[pena-meta `decisions/2026-12-02-evaluation-repositories-and-erg-comparison.md`](https://github.com/physical-edge-native/pena-meta/blob/main/decisions/2026-12-02-evaluation-repositories-and-erg-comparison.md).

This README was written by an AI assistant (Claude Code) for the maintainer.

## License

Licensed under either of

- Apache License, Version 2.0 ([LICENSE-APACHE](LICENSE-APACHE))
- MIT license ([LICENSE-MIT](LICENSE-MIT))

at your option.
