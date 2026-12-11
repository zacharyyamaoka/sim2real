---
type: decision
id: "0003"
title: "Pendulum twin fidelity: the CAN 11 gain ladder as a ruler, and what the twin of record misses"
package: sim2real
status: draft
date: 2026-12-10
tags: [decision]
supersedes:
superseded_by:
related: ["[[0002-per-unit-calibration-and-homed-record]]"]
---

# PEP 0003 — Pendulum twin fidelity: the CAN 11 gain ladder as a ruler

- **Status:** draft. The ruler and the evidence are landed; **no twin variant passes it yet**, so nothing here changes a default
  plant and no variant is "the realistic twin".
- **Code:** `src/sim2real/hardware/pendulum_gain_ladder.py` (replay, the runner's verdict, `oscillation_hz`, `CANDIDATES`, opt-in
  `candidate_twin(name)`). **Gate:** `tests/test_pendulum_gain_ladder.py` (fast fixture checks always; the acceptance with
  `SIM2REAL_SLOW=1`, one strict xfail per candidate). **Fixture:** `tests/fixtures/can11_gain_ladder_2026-12-10.json` (48 KB,
  each source cited by path and sha256; `tools/build_gain_ladder_fixture.py`). **Engine:** `tools/gain_ladder_sweep.py`.
  **Evidence:** `results/twin_fidelity/`.

## Verdict

The twin of record (bam_rack_twin `record_twin(11)`, the plant ruler v2 scores on) is optimistic: it holds the CAN 11 joint
quietly at every gain the real board was tried at, including the 700 / 17.2 N.m/rad pair that limit-cycled on the real joint
within a second. The real board's verdicts need a **feedback-estimate lag** that the twin does not carry. A rigid twin whose board
PLL runs at 28 Hz (a filter time constant of about 5.7 ms, seven times the configured 200 Hz filter's) reproduces three noisy onsets to
within 0.25 s and their 12.5 Hz, but also oscillates on one slow return the real board held quietly. At the configured 200 Hz, the
lag needs a motor/link split (the gear gap, or a compliance) to bite, and no tested split reproduces the real signature. **The
physical source of the extra lag is not identified.** Measure it before ruler v3 freezes a value.

## The real ladder (what the twin must say)

Measured by me from the per-cycle timelines (the runner's own criterion, `can11_gain_rung.py` QUIET / LIVE / LIVE_ANY):

| rung (N.m/rad, kd) | moves | real verdict | worst rest hold error | oscillation |
|---|---|---|---|---|
| 127.3, 1.91 | +-3 deg, 5 deg/s | quiet | 0.375 deg | - |
| 254.6, 6.26 | +-3 deg at 5 and 10 deg/s; +-3/5/10 deg at 10 deg/s, FF on and off | quiet | 0.153-0.170 deg (FF off 0.311) | - |
| 509.3, 12.51 | +-3 deg, 5 deg/s (twice, one a slew return from 2.9 deg) | quiet | 0.070-0.087 deg | - |
| 509.3, 12.51 | 10 deg/s (FF on: in the first move up; FF off: in a 10 deg/s slew return from 2.65 deg) | stopped at 3.02 s and 0.19 s | - | 12.5 Hz (FF off; FF on stopped within two cycles) |
| 700, 17.2 | +-3 deg, 5 deg/s | limit cycle from 3.19 s, +-3 N.m, error -0.134..+0.044 deg (peak to peak 0.165 deg) | - | 12.5 Hz in the move, 9.5-10 Hz once the hold began |

The frequency is 1 / twice the median time between alternating torque extremes over the first 0.2 s window whose torque std
passes 1.0 N.m and 1 s after it. Caveat: 100 Hz samples; an 87.5 Hz motion would alias to 12.5 Hz. The amplitudes (0.3 deg peak to
peak, about 20 deg/s, +-3 N.m) fit a 10-25 Hz motion of the whole link better than a rotor buzz, but only faster logging settles it.

## The elimination (one term at a time, then together)

Every row replays the recorded commands (rebuilt from the plan: sent positions within 0.05 deg of the recorded ones, 0.10 deg on
one late frame; feed-forward within 1e-5 N.m). All numbers: `results/twin_fidelity/elimination_2026-12-10.json` (91 variant runs across 13 rounds; most rounds use a subset of 3-6 rungs, only rounds 8, 10, 12 and 13 use all 10; three motor-side-friction gap variants errored, verdict E, and were never evaluated).

| term (switch, physical parameter) | alone | in combination | necessary? | sufficient? |
|---|---|---|---|---|
| host command delay 5.5 ms (`command_delay_s`; record 2 ms) | no change | - | no: the runner's commands are open loop (built from the plan before the loop); the board's PD closes the loop | no |
| lost replies (1 in 670), 100 Hz host loop | not a plant term | - | no, by construction: no reading feeds a command; the quiet 127.3 run lost 4 replies | no |
| current-loop bandwidth (`current_loop_hz`; board `servo.pid_dq_hz` 200; tried 100, 50, 25, 12) | no change | - | no | no |
| board current limit (`current_limit`; record 4 A = 2.93 N.m, board `servo.max_current_A` 20) | no ladder change | - | no (ladder); yes for the bench hold rung (the record cannot hold past ~39 deg) | no |
| velocity / position estimate lag (`encoder_pll_hz`; board `pll_filter_hz` 200) | 200: no change; 40: 5 of 6 verdicts; **28: 9 of 10 verdicts, onsets 3.42 / 2.88 / 0.19 s vs real 3.19 / 3.02 / 0.19 s, 12.5 Hz / 12.5 Hz** | needed in every combination that oscillated | **the PLL model switched on is** (every variant that oscillated had it on; the 3 arcmin gap at the datasheet rotor fraction 0.03 with the configured PLL 200 ended STOPPED, `bl3_kNone`: 509 at 8.21 s and 7.32 s, 700 at 0.19 s; so a lag beyond the configured one is not shown necessary) | near: misses the 509 slow return (twin stops at 0.25 s, real quiet) |
| gear gap, encoder on the motor (`backlash_rad` 3 arcmin from the AD60 datasheet, `rotor_inertia_fraction` 0.03 from JMC + AD60, link-side friction) | no change | with PLL 200: unstable at every gain from the start; at rotor fraction 0.12 (4x the datasheet) **10 of 10 verdicts**, but stops 40.7 / 43.6 / 7.6 s late on the three noisy rungs (43.69 / 43.76 / 10.81 s vs real 3.02 / 0.19 / 3.19 s) and 700 at 2.94 Hz (round 12) or 6.25 Hz (round 13, differing only in current limit) | not shown: compliance alone does the same | no |
| gear compliance, no gap (`gear_stiffness_nm_rad` 500-2000 with a 1e-6 rad gap) | no change | with PLL 200, 2000 N.m/rad: 4 of 4 verdicts on the subset, but a bang-bang cycle (amplitude and frequency not recorded: `oscillation_hz` is None in the file) | not shown | no |
| motor-side friction (`output_friction_fraction` 0) | - | gap + PLL 200 + motor-side friction: quiet everywhere | no | no |
| stiction above sliding (`friction_lugre.static_nm` 0.8 vs record 0.6) | no oscillation; **hold errors right** (127.3: 0.34-0.39 vs real 0.375; 254.6: 0.16-0.17 vs 0.15-0.17) | with the lag or the gap it calms 700 (wrong) | yes for the hold-error band (every candidate without it is 31 % low at 127.3) | no |
| torque quantisation | not tested (no switch in the twin) | - | unknown | - |

## Fit quality (`tests/test_pendulum_gain_ladder.py`, bands 25 % hold error, 20 % frequency)

| candidate | verdicts | holds (127.3 / 254.6 5 deg/s) | Hz (700 / 509 slew) | misses |
|---|---|---|---|---|
| `record` | 7 of 10 | 0.258 / 0.131 deg (real 0.375 / 0.170) | none / none (real 12.5 / 12.5) | 509 at 10 deg/s twice and 700 quiet; 127 hold 31 % low |
| `lag28` | 9 of 10 | 0.258 / 0.124 | 12.5 / 12.5 | 509 slow return noisy; holds 31 % / 27 % low. Caveat: on 700 the "onset 3.42 s vs real 3.19 s" compares a runaway abort (stop on "tracking error at t=3.42 s", torque pinned at the cap; the real joint stayed within -0.134..+0.044 deg until the hold guard at 5.40 s) with the real first swing; the ruler checks neither amplitude nor stop kind |
| `gap3_rotor12` | 10 of 10 | 0.257 / 0.131 | 6.25 / none | signature; 127 hold |

## What the realistic candidates do to Milestone 2's existing gates

`tools/bench_rungs_on_twin.py` runs robot_controllers' B1.PendulumHold and B2.PendulumAToB (fc5367a; controllers, gains, moves and
gates imported unchanged; plant swapped; 100 Hz samples): `results/twin_fidelity/bench_rungs_on_candidates.json`.

| candidate | B1 hold (0 / 45 / 90 deg, gate 0.1) | B2 A-to-B (25 / 50 / 100 %, settle gate 0.03 deg) | would the real runner's buzz guard stop it? |
|---|---|---|---|
| `record` | FAIL: 4.8 / 49.8 deg (its 2.93 N.m current limit cannot hold 45 deg) | pass | B1 yes, B2 no |
| `record_i20` | pass (0.03 / 0.05 deg) | pass | no |
| `lag28` | FAIL: runs away (tracking lost in the first move; torque at the cap 9.8 % of samples) | FAIL: runs away at every speed (torque at the cap 20.7 / 31.0 / 36.1 %) | yes |
| `gap3_rotor12` | pass by its gates | pass by its gates (0.027 deg) | **yes** (torque std 1.6-2.2 N.m over 0.2 s) |

Both rungs command PD(700, 17.2), the pair that limit-cycled on the real joint at 5 deg/s; their moves reach 20-82 deg/s. On any
twin that matches the real ladder they are not runnable on the real joint as written.

Ruler v2 (commissioning_agent, solution s7-commission-tree) was **not** re-run on a candidate: `ruler_v2/world.py` builds every
copy from `bam_rack_twin.schedule.record_twin(11)` and a fixed `MujocoConfig`, so a variant can only be injected by patching the
frozen ruler from outside, and sim2real's `RackTwinBackend` computes a PLL twin's correction with the board's configured gains (31.8
N.m/rad), not the per-command stiffness the ruler's candidates send (up to 1500), so a PLL candidate under the ruler would be the
wrong physics.

## Recommendation for ruler v3

1. **A plant-variant knob.** `world.copy_twin` takes a named overlay (`sim2real.hardware.pendulum_gain_ladder.CANDIDATES`),
   pinned by `lock.json` like the record contract, and the scorecard names it.
2. **Hidden fidelity terms per copy**, drawn around measured values once they exist: an estimate lag (PLL-equivalent 20-40 Hz
   until measured), the gear gap (0-6 arcmin), stiction 0.7-0.9 N.m. A tree that is safe on the record but not on these is not
   ready.
3. **A real-joint-safe calibration sweep.** CommissionPendulum's identify sweep holds 1500 N.m/rad and its verify holds 700; the
   real joint's kept rung is 254.6 / 6.26 (509 oscillates at 10 deg/s). v3 should refuse, or score as a hardware risk, any command
   above the copy's quiet limit, and the sweep should identify at <= 254.6 N.m/rad and <= 10 deg/s.
4. **Fix the PLL seam first:** `RackTwinBackend` must pass each command's kp / kd scale into the PLL correction (bam_rack_twin's
   `joint_effects(pid_gains=...)` is fixed at build).

## What would settle the mechanism (measurements, all on the 254.6 rung or below)

- moteus at full rate (its diagnostic stream, kHz, not the 100 Hz host) through a 509 / 10 deg/s onset: tells a 12.5 Hz link
  cycle from an aliased rotor buzz;
- an output-side angle (camera or a second encoder) beside the motor encoder in the same run: gap and compliance;
- a closed-loop step / chirp at 254.6: the loop's phase at 10-20 Hz, i.e. the lag this PEP can only infer.

## Decisions taken without asking

- The ruler lives in sim2real, beside the HardwareInterface it drives, because bam_rack_twin's twin (the ruler v2 plant) already has
  every candidate term as a switch, and sim2real is what both the ruler and robot_controllers' tests already import. The
  robot_controllers bench plant cannot reach it; its rungs were run through a harness instead.
- The judge reads the torque clipped to the cap (a PLL twin reports request + correction before the firmware clamp).
- No candidate is promoted: landing `lag28` or `gap3_rotor12` as "realistic" would trade one optimism for an unmeasured pessimism.
