# Use e: the robot's parts and the devices in the space in one network — estimates and a plan

Date: 2026-12-25. Issue: [#112](https://github.com/physical-edge-native/phot/issues/112). Written by an AI assistant
(Claude Code). Status: **proposal**. Nothing here has been run for e. The hypotheses and pass conditions are
proposals, to be fixed in a design record before any run for e, which comes after 2027-02-21 (section 6).

## 1. What e is, and what is due when

pena-meta's decision `2026-12-11-dyne-as-partitioning-library.md` lists the uses of Dyne (a library that splits a
problem across the compute at hand). Use **e** is lower cost through PENA, "for example parts inside a robot and
devices in the space computing together", and phot leads it. The same decision describes phot's effect study for b and e as one
space and one robot under two set-ups, with five measures:

- **Current practice:** the twin on a cloud GPU; the robot on its own GPU, observing and controlling separately.
- **PENA:** the devices in the space and the robot's parts share observation and computation in one network.
- **Measures:** total cost of sensors and computers; data sent to a GPU, and GPU use; radio energy; accuracy; the
  delay of one step.

`2026-12-11-effect-studies-first-comparisons.md` (decision 4) adds that e joins only after prediction, perception
and control have results. **At 2027-02-21, estimates and a plan are enough for e.** This record is that plan. It does
not claim that either set-up is cheaper or better.

## 2. How e relates to phot's first comparison

The first comparison (design record `2026-12-12-first-comparison-perception.md`, results record
`docs/results/2026-12-16-first-comparison-results.md`) already measures parts of both set-ups. It differs from e in
three ways:

| | First comparison | e |
|---|---|---|
| Robot alone | S1a (computes on the robot), S1b (computes in the cloud) | the robot half of current practice |
| Devices in the space | S2 | part of PENA |
| Both | S3: the robot takes the devices' map and tracks, but sends nothing back and is not split | PENA: the robot's own parts (its sensors' processors, its main computer, its motor controllers) are nodes of the same network as the devices, and work is placed across all of them |
| Control | not compared (a fixed path) | needed for "observing and controlling separately"; from gal |
| Computation counted as | instructions (WebAssembly) and operations on CPUs | the same, plus GPU use in current practice |

So e needs one thing the first comparison does not have: **a split that places work on the robot's parts and the
space's devices together**. Two parts of that do not exist yet:
- Dyne's simulator cannot yet run sensors that move, together with a split (dyne#373, phot#36).
- The robot's parts are not yet modelled as nodes.

## 3. Estimates that phot's measured tables already allow

All values are per robot step (1/15 s) unless stated. "Measured" means it is in a results table at the dyne pin
`3e4dfb0`. "Derived" means it is arithmetic on measured values. No value below is for e itself.

| Quantity | Value | Kind | Source |
|---|---|---|---|
| Shape solver on the robot (S1a) | 10.3–11.4 million instructions per step, i.e. about 154–171 million per second at 15 Hz | measured; per second derived | `s1-costs.md` |
| phot's obstacle estimator on the robot (S1a), discs | mean 62,000–162,000 operations per step, at most about 986,000 | measured | `s1-costs.md` |
| Shape solver's working memory | 8,704 KiB on the robot and on every device, at either split. The ESP32 can use 4,096 KiB (H5 fails) | measured | `s1-costs.md`, `s2-costs.md` |
| Busiest device in S2 (3 × 3 split) | 19.1 million instructions per step, about 287 million per second | measured; per second derived | `s2-costs.md` |
| Data the robot sends up in S1b (to the cloud) | 6,336 bytes per step, about 95 kB per second | measured; per second derived | `s1-first-table.md`, `map-traffic.md` |
| Map data to the robot in S2, every change | about 94 kB per step, about 1.4 MB per second | measured; per second derived | `map-traffic.md` |
| Map data to the robot in S2, changes above 5 mm | 0.9–1.5 kB per step, about 14–23 kB per second | measured; per second derived | `map-traffic.md` |
| Raw readings of all nine devices to one central machine, 8 × 8 zones | 57,024 bytes per step (Dyne's wire format) | measured | `crossover-summary.md` |
| Summaries from the devices, each mapping its own rays, 8 × 8 zones | 265 bytes per step | measured | `crossover-summary.md` |

What these allow, and what they do not:

- **Moving the shape solver off the robot** would remove about 154–171 million instructions per second from the
  robot, as S3 already does. It would put about 287 million per second on the busiest device, plus radio traffic in
  the range above. Whether that is cheaper depends on prices and energy, which phot does not have (section 4).
- **The memory measured does not fit the ESP32**, wherever the shape solver runs. A PENA set-up on ESP32-class
  devices needs a smaller solver or a larger device. This is a cost on PENA's side and stays in every table.
- **GPU use cannot be estimated** yet. phot counts CPU instructions; a lower bound on GPU time needs the GPU's peak
  rate (M4), which has not been supplied.

### Where e costs more (with the same weight as the savings)

- **More devices.** Every device in the space has its own cost, power and installation; current practice has none.
  The first comparison uses nine (S2), against none in S1. Their price is a blank (section 4).
- **More links.** Each device-to-device and device-to-robot link sends bytes and spends radio energy. Measured: Dyne's
  shape solver hands over 177,525 bytes per step between the nine devices (3 × 3, `s2-costs.md`), and every map change
  to the robot is about 94 kB per step. Only a tolerance or summaries bring this down.
- **More points of failure.** A failed region with sensors left up to 0.355 of the disc-steps near the robot missed,
  and a lost link to the robot left every one missed (`s2-failure.md`). The robot alone has no such devices to lose.
- **Memory that does not fit.** As above, the shape solver's 8,704 KiB does not fit the ESP32's 4,096 KiB.

## 4. What is missing, and where it comes from

| Missing | Needed for | Where it comes from | State on 2026-12-25 |
|---|---|---|---|
| Assumed prices of sensors and computers, with sources | total cost | dyne#314 (proposal; used only after the maintainer agrees) | open |
| Energy of one radio transmission against one computation step on an ESP32-S3 | radio energy | dyne#247 (needs the boards on hand) | open |
| The GPU's peak rate | GPU use (a lower bound) | the maintainer (M4; no issue yet) | not supplied |
| Sensors that move, run with a split | the robot's sensors as nodes | dyne#373, phot#36 | waiting on dyne |
| The robot's parts as nodes, with their compute, memory and links | placing work on the robot and the space together | dyne's general splitting (decision 2 of the 2026-12-11 record) | not started for robots |
| Control in the loop | "observing and controlling separately" | gal (its measures and the control results) | gal defines the measures first |
| Bit-exact split results and runs on the boards | trusting e's numbers | dyne#340 | open |

phot does not choose prices, energy values or the GPU's peak rate itself, and this record states no price. Until
they are agreed or measured, they stay **named blanks**: *price per device* and *price of the robot's computers*
(dyne#314), *energy per bit sent* and *energy per computation step* (dyne#247), *GPU peak rate* (M4, the
maintainer). e's cost and energy can be given only as formulas in those blanks, with phot's measured counts filled in.

## 5. Proposed hypotheses and pass conditions (for the coordinator and the maintainer)

Proposals only. They are fixed in a design record before any run for e, after 2027-02-21.

All are judged with gal's rule where a measure depends on the seed (at least 5 seeds each, ranges that do not
overlap). Where a measure does not depend on the seed, they are judged by a strict inequality. Each states in advance
where PENA might be worse.

- **E1 (the robot's computation).** In PENA, the robot's own computation per step is lower than in current practice
  and differs. Pass: lower under the rule, with the robot's parts counted as part of the robot. Only the robot's
  share is judged. Beside it, the computation summed over the robot and all devices is reported for both set-ups, so
  that E1 says whether PENA moves the work off the robot or reduces it.
- **E2 (total cost).** At the agreed prices (dyne#314), PENA's total cost of sensors and computers for one room and
  one robot is compared with current practice's. This states which is lower. It does not presume either; PENA adds
  devices, so it may cost more.
- **E3 (energy).** With dyne#247's energy per bit and per computation, the radio energy of PENA's split is compared
  with sending raw data to a central machine. The raw-or-summary study suggests the result depends on how much
  each device sends (`crossover-summary.md`: Dyne's ray hand-over sends more than raw data at 8 × 8 zones).
- **E4 (accuracy and delay).** PENA's obstacle accuracy and delay of one step do not differ from current practice's
  (the same weak "no difference shown" form as H6 and J1). "No difference shown" is not evidence that the two are
  the same, and E4 must not be summarised as "as accurate".
- **E5 (failures).** PENA's behaviour when a device fails, or a link is lost, is reported beside current practice's,
  as in `s2-failure.md`. Failure can only cost PENA, since current practice has no devices to lose. It is recorded,
  not passed or failed.

## 6. Order of work (with dependencies)

1. **Now (this record):** the estimates of section 3 and the plan.
2. **When dyne#314 is agreed:** E2 as a formula in phot's counts and the agreed prices. A results table with no
   simulation. dyne#314 waits on the maintainer's agreement to the prices.
3. **When dyne#247 has results:** E3 as arithmetic on the measured bytes (`map-traffic.md`, `crossover.md`) and the
   energy per bit and per computation. dyne#247 is measured by hand on the hardware day.

   If either input arrives after about 2027-02-07, E2 and E3 are recorded at 2027-02-21 as formulas with the blanks
   of section 4 left open.
4. **When dyne#373 / phot#36 allow sensors that move with a split:** a simulated PENA set-up where the robot's sensors are
   nodes. Its own design record comes first, then E1 and E4.
5. **When gal's control results exist:** control joins the loop, after 2027-02-21 (decision 4).

Steps 2 and 3 need no new simulation. They can be ready by 2027-02-21 if their inputs are. Steps 4 and 5 are the plan
beyond 2027-02-21.

## 7. Limits

- No value here is a measurement of e. Section 3 is phot's first comparison, read as an estimate.
- phot's computation is counted on CPUs, in WebAssembly instructions. Current practice's GPU is not modelled.
- Prices, energy and the GPU's peak rate are not phot's to choose. Until they are agreed or measured, cost and
  energy stay as formulas.
- One room, one robot, 2D, simulation only (as in the first comparison).
