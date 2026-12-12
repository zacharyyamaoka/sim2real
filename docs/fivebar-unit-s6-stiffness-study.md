# Five-bar unit twin: gear-stiffness and drive-gain study (not gate evidence)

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

## T6 (drive gain), also a study since 2026-12-12

T6 scales a known-mass torque through the same **virtual** weighed mass, so it also reads **not_run** ("no load fixture on the
real cell"), per the coordinator's 2026-12-12 follow-up. S6 stays partial on T1 / T2 plus the friction control. The numbers
below come from receipt `2026-12-12T07-02-30.315303Z.json`, 8 draws per board, with the planted drive gain 0.90-1.10:

| board | raw drive-gain error, max | after the written torque scale, max |
|---|---|---|
| w1 | 11.1 % | 0.13 % |
| w2 | 8.7 % | 0.17 % |
| w3 | 7.3 % | 0.28 % |
| j1 | 6.7 % | 0.06 % |
| j2 | 10.8 % | 0.08 % |
| c1 | 7.6 % | 0.06 % |
| claw | 7.2 % | 0.17 % |

Note: T1 / T2's held-out replays run with the torque scale this T6 calibration wrote, as bench_rotor_m2 does. Inconsistency,
left to its owners: the CAN 16 bench recipe (`bench_rotor_m2`) still credits T5 and T6 through its own virtual camera and
weighed mass.

## How much the virtual calibration was carrying for T1 / T2 (2026-12-12)

Since `f74c59e`, T1 / T2 identify and replay on the board's **nominal Kt** (the moteus 8.27 / Kv already in every reported
torque, scale 1.0). That is what the real bring-up knows without a load fixture. Before, they used the scale T6's
virtual weighed mass wrote. Both runs are in receipt `2026-12-12T07-14-03.375162Z.json`; each row keeps the virtual run as
`virtual_calibration_study`. Planted drive gain 0.90-1.10. T2 limit: 1.5x the repeat floor.

| board | T2 x floor, nominal Kt | T2 x floor, virtual-mass scale | T1 | twin-friction x4 control caught |
|---|---|---|---|---|
| w1 | 0.88-1.28 | 0.84-1.29 | pass 8/8 | 8/8 |
| w2 | 0.90-1.36 | 0.84-1.32 | pass 8/8 | 8/8 |
| w3 | 1.01-1.46 | 0.97-1.49 | pass 8/8 | 8/8 |
| j1 | 0.70-**1.51** | 0.70-1.35 | pass 8/8 | 8/8 |
| j2 | 0.53-0.76 | 0.53-0.80 | pass 8/8 | 8/8 |
| c1 | 0.59-0.81 | 0.66-0.81 | pass 8/8 | 8/8 |
| claw | 0.86-1.37 | 0.88-1.31 | pass 8/8 | 8/8 |

The virtual calibration carried little: T2 moves by at most a few hundredths on 55 of 56 draws. The exception is **j1 seed 5**
(planted drive gain 1.057): **1.51x** on nominal Kt against **1.35x** with the virtual scale. That draw fails T2, so j1, and
with it the pilot's `fivebar` slot, reads **fail**. It is recorded as the honest result. w3 sits close to the limit on both
(up to 1.46-1.49x).

## T1 / T2 without any fixture input: the encoder-only estimator (2026-12-12, sim2real `1fe36d6`)

Nominal Kt removed only T6's torque scale. T1 / T2 still took **T5's windup gap and stiffness** (virtual camera + weighed
mass) and aligned every held-out run on the camera. How much each input carried, from the peer's outside check (bam-roadmap-65,
J1 seed 5, nominal Kt, same 40 traces):

| J1 seed 5 | T2 x floor |
|---|---|
| baseline (windup gap + stiffness) | 1.510 |
| without the windup gap only | 1.572 |
| without the windup stiffness only (recipe default 1000) | 2.014 |
| without both | 1.821 |
| scorer-only, the exact hidden plant | 0.522 |

An interim twin with **no** fixture input but no fitted dynamics either failed T2 on 5 of 7 boards (one draw each on w1, w2, w3,
j1 and the claw, worst 1.90x on j1). That twin used the datasheet backlash (GIM4305-10 15', AD60 3') and the recipe's
unmeasured-stiffness default, at nominal Kt, against the camera-aligned reference (receipt `2026-12-12T07-26-08.298065Z.json`).

**The gate now uses** the peer's verified encoder-only estimator (`crosscheck.py` sha256 d52a1b3d...). It runs `identify()` on
the three training tapes zeroed on the board's raw start, then picks the effective output-inertia share, gap and stiffness by
**training encoder RMS only**. It is scored against the **board-only** held-out reference: each of the 40 repeats is zeroed
on its board's raw start, with no camera. Receipt `2026-12-12T07-31-53.292541Z.json`, 8 draws per board:

| board | T2 x floor (limit 1.5) | friction x4 control (T2 must fail) | the peer's board-only numbers |
|---|---|---|---|
| j1 | 0.566-0.932, 8/8 pass | 53.6-81.1x, 8/8 caught | identical on all 8 |
| j2 | 0.531-0.793, 8/8 pass | 58.2-79.8x, 8/8 caught | identical on all 8 |
| c1 | 0.588-0.826, 8/8 pass | 48.4-78.5x, 8/8 caught | identical on all 8 |

The gap, stiffness and output share it selects are **predictive parameters, never a measured stiffness**. 9 of these 24 fits
pick the grid's top, 12000 N.m/rad. So T5 stays not_run. The estimator is verified on j1 / j2 / c1 only. On w1 / w2 / w3 and
the claw, T1 / T2 read not_run and so does S6, because nothing fixture-free is measured there yet.

## SUPERSEDED: the wrists and the claw by the GIM relative-encoder estimator (2026-12-12, sim2real `e31a264`)

> Superseded by the position-tapes method below, the same day. Its result is kept as it was recorded: **54/56 wrist + claw draws** passed, with w3 s8 (1.936x) and claw s3 (1.513x) failing.

w1 / w2 / w3 and the claw use the peer's GIM relative-encoder estimator (`gim_encoder_fit.py` sha256 85113304..., called as
in `verify_helper.py`). It fits on three multisine tapes plus a 6 s command-reversal tape, board-relative start, at nominal
Kt, with a grid over output share / gap / stiffness and then a bounded least-squares refinement. Its parameters are
predictive only. Every drive now runs seeds 0-13. Board-only reference, limit 1.5x, receipt
`2026-12-12T07-43-02.265495Z.json`:

| drive | T2 pass | worst | friction x4 caught (lowest) | against the peer |
|---|---|---|---|---|
| j1 | 14/14 | 0.932 (s1) | 14/14 (53.6x) | identical, 14/14 |
| j2 | 14/14 | 0.801 (s10) | 14/14 (58.2x) | identical on 0-7; 8-13 new here |
| c1 | 14/14 | 0.909 (s11) | 14/14 (48.4x) | identical on 0-7; 8-13 new here |
| w1 | 14/14 | 1.452 (s12) | 14/14 (50.7x) | identical, 14/14 |
| w2 | 14/14 | 1.495 (s8) | 14/14 (51.2x) | identical, 14/14 |
| w3 | **13/14** | **1.936 (s8) FAIL** | 14/14 (49.3x) | identical, 14/14 |
| claw | **13/14** | **1.513 (s3) FAIL** | 14/14 (50.3x) | identical, 14/14 |

Both failures are kept, and not chased here: the peer's user is on them. A board with a failing draw fails, so w3 fails the
pilot's `arm` slot. The claw is in no pilot slot but is in North Shore's seven-drive arm, so it fails that arm's S6.
w1 and w2 pass with little margin (1.452, 1.495).

## The wrists and the claw: the position-tapes method (2026-12-12, sim2real `f6481f8`), current

The position-tapes method replaced `gim_encoder_fit.py` on w1 / w2 / w3 and the claw. It is the peer's `motion_fit.py`
(sha256 345ee128...), called as `run_motion.py` (sha256 eeb661a4...). The torque-packet candidate was not adopted.

How it works:

- **Training data.** The three board-zeroed multisine tapes feed `identify()`. One smooth and one stepped board-zeroed
  position tape then feed a 7-parameter fit: inertia, output inertia, Coulomb, output friction, viscous, gap, stiffness.
- **Training predictor.** The fit runs on `closed_integrator.so`, built here from the hashed `closed_integrator.c`
  (ecf87529...); no binary is copied. Each case refuses to run unless the integrator matches the stock `twin_replay`
  to 1e-8 for two parameter sets on both tapes.
- **Scoring.** Final scores and the friction x4 control stay on the stock replay. REPLAY_OUTPUT_INERTIA and
  REPLAY_OUTPUT_FRICTION are set to the fitted values for both; both are reset to the board's own values before `identify()`.
- **Status of the parameters.** They are predictive only. T5 and T6 stay not_run.

Results: board-only reference, limit 1.5x, seeds 0-17, receipt `2026-12-12T07-53-03.591661Z.json`.

| drive | T2 pass | worst | friction x4 caught (lowest) | against the peer's motion-<drive>-0.json |
|---|---|---|---|---|
| w1 | 18/18 | 0.935 (s15) | 18/18 (49.9x) | identical, 18/18 |
| w2 | 18/18 | 0.912 (s17) | 18/18 (52.1x) | identical, 18/18 |
| w3 | 18/18 | 0.909 (s11); s8 now 0.676 | 18/18 (48.2x) | identical, 18/18 |
| claw | 18/18 | 0.874 (s16); s3 now 0.746 | 18/18 (49.8x) | identical, 18/18 |

j1 / j2 / c1 are unchanged: encoder-split, seeds 0-13, 42/42 pass. The peer's chirp transfer test is supporting evidence only
(not confirmed by the peer's user) and enters no gate.
