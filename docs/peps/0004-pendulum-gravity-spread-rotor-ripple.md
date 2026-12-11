---
type: decision
id: "0004"
title: "Pendulum gravity spread: the CAN 11 slow calibration's run-to-run gravity as a ruler, and the rotor ripple that explains it"
package: sim2real
status: draft
date: 2026-12-11
tags: [decision]
supersedes:
superseded_by:
related: ["[[0003-pendulum-twin-fidelity-gain-ladder]]", "[[0002-per-unit-calibration-and-homed-record]]"]
---

# PEP 0004: Pendulum gravity spread and the rotor ripple

- **Status:** draft. The ruler and the evidence are landed. One candidate passes it, `ripple_noise`: it is opt-in, and the twin
  of record is unchanged.
- **Code:** `src/sim2real/hardware/pendulum_gravity_spread.py` (replay of the real commands, the fit, the candidates).
  **Gate:** `tests/test_pendulum_gravity_spread.py`. The fast fixture checks always run; the acceptance needs `SIM2REAL_SLOW=1`,
  with one strict xfail per failing candidate. **Fixture:** `tests/fixtures/can11_gravity_spread_2026-12-11.json` (85 KB, each
  source cited by path and sha256; built by `tools/build_gravity_spread_fixture.py`). **Evidence:** `results/gravity_spread/`.
  All of it was produced device-free on 2026-12-11, while the hardware was off.

## Verdict

The real CAN 11 joint's slow-sweep gravity fit spreads 7.1 % run to run because the joint carries a **rotor-locked torque ripple
at 5 cycles per rotor turn** (7.2° of output on the 10:1 joint, ±0.05 to 0.21 N·m). The ripple's **phase moves from run to run**.
The landed fit (`[sin q, cos q]` over ±6°) reads part of that ripple as gravity. A twin carrying each real run's measured
ripple plus the measured torque-reading noise reproduces the spread: 6.2 % against 7.1 %, and copy by copy within 1.7 points
of each real run's bias. Every other candidate fails.

## The real runs

There are six runs of robot_skills' `SlowCalibratePendulum` at 254.6 N·m/rad: the three of wave 3 (2026-12-10) and wave 4's
cold start plus two re-calibrations (2026-12-11).

| run | landed fit G (N·m) | k = 5 ripple amplitude (N·m) | G fitted with the ripple (N·m) |
|---|---|---|---|
| w3 run 1 | 4.064 | 0.213 | 4.396 |
| w3 run 2 | 4.306 | 0.108 | 4.432 |
| w3 run 3 | 4.036 | 0.139 | 4.339 |
| w4 cold | 4.582 | 0.045 | 4.434 |
| w4 recal 1 | 4.523 | 0.139 | 4.461 |
| w4 recal 2 | 3.822 | 0.151 | 4.327 |
| **spread (1 σ / mean)** | **7.1 %** | | **1.2 %** |

- **Why k = 5.** A period scan of every run's cruise residual (free gravity, friction and one sinusoid per run) has its minimum at
  7.2° of output, which is 72° of rotor, or 5 per rotor turn. The per-speed spectra peak at 7.2 to 7.5° at 3, 5 and 8 °/s alike,
  so the ripple is periodic in **position**, not in time.
- **The phase moves.** The wave 3 runs, one minute apart, correlate 0.86 to 0.93 with each other. Wave 4's runs correlate
  −0.6 to 0.5 with wave 3 and with each other. The fitted phase is 20 to 44° across wave 3 and 147°, 222° and 302° across wave 4.
  A ripple locked to the encoder's rotor angle would keep its phase in the board frame. **What moves it is unknown** (see Left).
- **What the real gravity probably is.** With the ripple in the fit, the six runs give 4.40 N·m ± 1.2 %. That is 4 % above the
  parts nominal of 4.229 N·m. The landed fit's mean of 4.22 matched the nominal mostly by chance: on the twin, this ripple biases
  the landed fit 3.5 % low on average.

## Elimination (6 candidates × 6 copies; `results/gravity_spread/elimination_2026-12-11.json`)

Each copy replays wave 3 run 1's exact commands on the twin of record plus an overlay, through sim2real's MuJoCo
HardwareInterface, and is fitted with the landed `fit_slow_sweep`. Copy *i* takes real run *i*'s measured terms.

| candidate | overlay | spread | mean bias | residual RMS | verdict |
|---|---|---|---|---|---|
| record | none | 0.00 % | 0.0 % | 0.001 N·m | fails |
| noise_only | white reading noise, 0.053 N·m (the still windows' torque std) | 0.70 % | −0.1 % | 0.054 | fails |
| zero_error | noise, and the bottom of record off by ±0.118° (the two boots' difference) | 0.70 % | −0.1 % | 0.054 | fails: G = hypot(a, b) does not move with the zero |
| ripple_fixed | noise, and the six runs' **mean** ripple on every copy | 0.72 % | −3.5 % | 0.066 | fails: a fixed phase biases, it does not spread |
| ripple_measured | each copy's real run's ripple | 6.1 % | −3.4 % | 0.090 | fails the residual band only (−34 %) |
| **ripple_noise** | each copy's real run's ripple, and the noise | **6.2 %** | −3.5 % | **0.106** | **passes** |
| real | | 7.1 % | | 0.137 | |

Copy by copy, `ripple_noise` gives biases of −9.3, −1.5, −6.0, +3.5, +2.6 and −10.5 %. The real runs' biases against their
ripple-aware gravity are −7.6, −2.8, −7.0, +3.3, +1.4 and −11.7 %. The friction curve was not varied. The twin of record's
LuGre friction stays, and the fit's own friction columns absorb it, as `noise_only` shows: −0.1 % bias.

## Decisions

- **The acceptance is spread and residual, not gravity's value.** The real value is unknown, so a ruler on the value would be a
  ruler on a guess. Tolerances: the spread within 2× either way (six runs are 5 degrees of freedom, and the 95 % interval of a
  standard deviation is 0.62× to 2.45×), and the residual within 30 % (the real runs' own spread is −24 % to +26 %).
- **The candidate's terms are measured, not tuned.** The ripple is each real run's own least-squares fit. The noise is the
  median torque std of the quiet still windows.
- **The twin of record is not changed.** `ripple_noise` needs a per-copy phase that nobody can predict yet, so it stays opt-in.
  Consumers draw copies from it, as robot_skills' slow-calibration test does.

## Friction (2026-12-11)

The twin of record's friction is LuGre with a static 0.60 N·m rising to a Coulomb 0.75 N·m above a 0.3 rad/s (17 °/s) Stribeck
speed. The real joint does the opposite in the envelope: it is strongest at the slowest speed and weakens with speed (pooled over
three real slow calibrations: 0.7565 / 0.7417 / 0.7195 N·m at 3 / 5 / 8 °/s, line intercept 0.7786;
`friction_ff/analysis/sweep_fit.json`). `MEASURED_FRICTION` (Fs 0.76278, Fc 0.66969, vs 0.12904 rad/s, plus the record's joint
damping of 0.15 N·m·s/rad) passes exactly through those three numbers. Above 8 °/s the curve is an extrapolation.

- `ripple_noise_friction` is `ripple_noise` plus that curve. It passes the spread ruler (opt-in; the twin of record is unchanged,
  and the gain-ladder replay status is unchanged: 7 passed, 4 expected failures).
- `coulomb_at_sweep_speeds(twin, speeds)` is what a perfect slow fit finds: the intercept of the line through the twin's steady
  friction at the sweep speeds. A slow bring-up's Coulomb is graded against this, not against the LuGre `coulomb_nm`, which is
  an asymptote the 10 °/s envelope never reaches. On the twin of record that intercept is 0.588, which is the −21 % wave 6 saw.

## Left

- **Why the phase moves** (parked: it needs the real rig). The ripple's phase moved between wave 3 and wave 4, and between wave
  4's runs, on one boot whose frame stayed within 0.007°. Hypotheses, none tested:
  - a ripple locked to a gearbox member rather than the rotor;
  - a commutation or encoder-calibration error that depends on temperature or on current;
  - a second ripple at a nearby period beating with this one.

  Settling it needs a rotor-resolved sweep over at least one full rotor turn (36° of output, outside today's ±10° envelope, so
  only once the 509 to 700 N·m/rad oscillation is solved or at a gain below 254.6), repeated at two temperatures.
- The residual left after the ripple and the noise (0.106 against 0.137 N·m) is not modelled.
