# Five-bar unit twin: gear-stiffness study (not gate evidence)

**Verdict.** On the twin, the CAN 16 bench rotor's windup procedure (`gear_windup.fit_windup`: twist = encoder minus output
camera, regressed on a weighed mass's load `m g r sin q`) recovers a planted gear stiffness on the five-bar's boards in
**53 of 56** hidden draws (inside the 95 % CI), with errors up to **39 % (c1)**. With the mass taken off and the load still
assumed, it still calls a stiffness "measured" on **4 of 56** draws. It runs through a **virtual** output camera and a
**virtual** weighed mass. Neither real cell has either one (`fivebar_unit_s6.REAL_CELL_FIXTURES`), so under the roadmap
coordinator's 2026-12-12 ruling (the pendulum's option b) **T5 reads not_run** and S6 is partial. This page is a study only.

Code: `src/sim2real/hardware/fivebar_unit_s6.py` (each row's `stiffness_study`). Receipts:
`/archive/datasets/bam_rig/servo_m2_sim/fivebar-unit-s6/2026-12-12T06-35-34.332868Z.json` (first run) and
`2026-12-12T06-51-11.690721Z.json` (after the ruling). Both have the same draws and the same numbers.

## Per board (8 hidden draws each, seeds 0-7)

| board | type | planted k range, N.m/rad | planted k inside CI | max error | no-load still "measured" |
|---|---|---|---|---|---|
| w1 | GIM4305-10 on c1 | 30-120 | 7/8 | 9.7 % | 0/8 |
| w2 | GIM4305-10 on c1 | 30-120 | 8/8 | 1.8 % | 1/8 (seed 3: 456) |
| w3 | GIM4305-10 on c1 | 30-120 | 8/8 | 2.9 % | 0/8 |
| j1 | JMC60 + AD60 on r4.11 | 3000-15000 | 8/8 | 30.3 % | 2/8 (seeds 1, 5: 15973, 9770) |
| j2 | JMC60 + AD60 on r4.11 | 3000-15000 | 8/8 | 11.1 % | 0/8 |
| c1 | JMC60 + AD60 on r4.11 | 3000-15000 | 7/8 | 39.3 % | 0/8 |
| claw | GIM4305-10 on c1 | 30-120 | 7/8 | 7.5 % | 1/8 (seed 5: 510) |

Totals: planted inside CI **53/56**; no-load false "measured" **4/56**, about the 5 % a 95 % CI test allows by construction.

## What it would take to make this gate evidence

Both of these, on the real cell, named in the cell's own records:

- a per-joint view of the joint's **output** (a tag on each output under a camera, or an output encoder);
- a **known load** on each output (a weighed mass, or a torque reference).

Fixtures used here: 0.5 kg at 0.10 m on the wrists and claw; 20 kg at 0.04 m on j1/j2/c1. Neither stiffness range is
published (robotparts: GIM4305-10 `torsional_stiffness` "not published", and none on record for the AD60), so the planted
ranges are hidden draws only, not claims about the real gearboxes.

## Caveat that still applies to the gates

T6 (drive gain) in this recipe also uses the virtual weighed mass, as bench_rotor_m2 does. The ruling scoped only T5, so
T6 is kept. The same real-cell question applies to it.
