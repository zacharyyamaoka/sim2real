# Homing from READY: the belt probe and clearing moves, before / after (2026-12-09)

The MuJoCo twin only. The stock row is `park_first+witness+J1 @ READY`, run from 100 seeded READY-neighbourhood starts per seed
(`tools/homing_seeded_bench.py run`). "Before" is the homing-claw-down lane's own runs at b7fbcd3. "always clear" is fc61048, the first
version, which ran the clearing moves on every start. "probe + clear" is 55274b2:
- the stock limp-crank J2 seek runs first as a 6 N.m probe that ends on a jam;
- the five-bar runs plain when J2 travelled 30 deg or more;
- otherwise the clearing moves run (J1 tilt, J2+C1 lift, J1 tilt), then a bounded second probe, then J1 goes back to where it began,
  then the five-bar;
- an arm the belt still holds after that is refused by name.

The WHYs are BELT_PROBE_WHY, BELT_CLEAR_WHY and BELT_J1_BACK_WHY in `src/sim2real/sim/homing/fullarm_routine.py`.

Gates:
- A zero is silently wrong past routine_ruler.GATE_DEG (0.1 deg).
- Every joint's speed ceiling is 85.9 deg/s. The plant trips the five-bar joints past it. It reports a powered wrist or claw past it
  without tripping, so the wrist column counts those separately.
- `tools/homing_seeded_bench.py gate before.jsonl after.jsonl` fails when a start the reference homed cleanly ends over any ceiling
  or in a timeout. At 7a13684 it reports no regression on either seed.

![bench start 1, seed 20261206: the stock row sprang J2 to 121 deg/s here; now the probe stops on the jam, the clearing moves free it, J2 passes straight down, J1 returns, and the routine ends at READY](homing-belt-clear-start1-2026-12-09.png)

Bench start 1 (seed 20261206) is a claw-down jam, class X. The stock row tripped there with J2 at 121 deg/s. The frames are rendered
from its twin trace at 55274b2 (homed, worst zero 0.008 deg).

Start 48 (seed 20261207) was a regression at 55274b2, fixed at 7a13684. Its root cause is in the twin, not the hold. The claw rested on
its open stop, and one physics substep into phase 1 MuJoCo's box-box collider reported the claw's 3 x 3 x 1.5 mm stop-box pair 6 mm
deep. It pushed the 37 g finger with 2087 N, 510 deg/s. The cad2robot export writes every hard stop as two boxes in the same
orientation, so at the stop their faces meet coplanar with aligned edges, the collider's degenerate case. Every stop pair has that
layout, so the fix covers all of them: `fullarm_plant.skew_stop_boxes` turns each moving box 1 deg about its direction of travel
(STOP_BOX_SKEW_WHY). This moves the twin's stops by about 0.02 deg: the worst zero error goes from 0.008 to 0.0275 deg, against the
unchanged 0.1 deg gate. A 7 deg skew moved the stops 0.26 deg and was dropped. Disabling native CCD moved the pop elsewhere.

Not met (lane BLOCKED): on seed 20261207, 3 starts trip: 30, 38 and 52. All three tripped in the stock row too (gate: no regression).
The housing slips off the belt early in the J2 probe and the arm falls toward straight down with J2's setpoint ahead, at 87-102 deg/s.
- A probe that crawled 40 deg at 6 deg/s homed 38 and 52, but tripped 4 other starts (92409b9), so it was dropped.
- The suggested cap on J2's target lead is not in the sequence controller. Short bounded moves cap J2's push at kp x lead (2 N.m at
  5 deg), under the ~5 N.m the free arm needs to rise, so I did not pursue it.

## What this branch carries besides this lane

claude/homing-local is based on the earlier homing lanes, none of them landed on main. It lands all of them:
- **f20f72e and its run-up** (homing-from-ready): the five-bar stall witness on the four J1 @ READY rows. The crank's travel from its
  limp rest to its stall must match the stops before the walk to READY (ec1c7b1, 9ba25a1). The wrist's stall references point at the
  last phase (a70d4d6).
- **e44eb2d, d8343aa, 504cbef, b7fbcd3** (homing-claw-down). These change phase 1 of the stock rows:
  - `park_stall`: W1's park touch, and V1's W1 seek that commands the same, ends where the joint presses its cap at under half its
    pace (a park touch that pries the claw open on L2 no longer springs W1).
  - The claw goes limp (braked) while W1 parks back 135 deg.
  - A "claw back to its rest" step follows the park back.
  - The claw-folded row stays an experimental row, not stock.
- **86eeae3** (homing replays): docs/homing_replay.py writes an episode as a Rerun recording.

| run | starts | placeable | homed | tripped | refused | timeout | silently wrong | episodes over a speed ceiling | ... a wrist / claw joint over it | worst zero error (deg) |
|---|---|---|---|---|---|---|---|---|---|---|
| seed 20261206 - stock row @ b7fbcd3 | 100 | 94 | 77 | 10 | 7 | 0 | 0 | 10 | 0 | 0.0079 |
| seed 20261206 - probe + clear @ 55274b2 | 100 | 94 | 91 | 0 | 3 | 0 | 0 | 0 | 0 | 0.0079 |
| seed 20261206 - + stop boxes @ 7a13684 | 100 | 94 | 91 | 0 | 3 | 0 | 0 | 0 | 0 | 0.0275 |
| seed 20261207 - stock row @ b7fbcd3 | 100 | 93 | 71 | 14 | 6 | 2 | 0 | 14 | 0 | 0.0079 |
| seed 20261207 - probe + clear @ 55274b2 | 100 | 93 | 90 | 3 | 0 | 0 | 0 | 3 | 1 | 0.0084 |
| seed 20261207 - + stop boxes @ 7a13684 | 100 | 93 | 90 | 3 | 0 | 0 | 0 | 3 | 0 | 0.0275 |

**seed 20261206 - stock row @ b7fbcd3** - not homed or over a ceiling: 
- start 0: tripped - tripped: runaway: J2 at 91 deg/s powered, over 86 deg/s at t 14.40 s in step 'C1 seeks (J2 pushing)' {'J2': 91.41}
- start 1: tripped - tripped: runaway: J2 at 121 deg/s powered, over 86 deg/s at t 4.48 s in step 'J2 seeks (C1 unpowered)' {'J2': 121.48}
- start 2: tripped - tripped: runaway: J2 at 176 deg/s powered, over 86 deg/s at t 11.10 s in step 'C1 seeks (J2 pushing)' {'J2': 175.99}
- start 3: refused - refused: five-bar witness: the crank travelled -28.3 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 4: refused - refused: five-bar witness: the crank travelled -30.1 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 5: refused - refused: five-bar witness: the crank travelled -30.3 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 15: refused - refused: five-bar witness: the crank travelled -29.6 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 17: refused - refused: five-bar witness: the crank travelled -21.5 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 18: tripped - tripped: runaway: J2 at 146 deg/s powered, over 86 deg/s at t 26.66 s in step 'C1 seeks (J2 pushing)' {'J2': 145.52}
- start 46: tripped - tripped: runaway: J2 at 93 deg/s powered, over 86 deg/s at t 4.31 s in step 'J2 seeks (C1 unpowered)' {'J2': 93.35}
- start 50: tripped - tripped: runaway: J2 at 149 deg/s powered, over 86 deg/s at t 11.32 s in step 'J2 seeks (C1 unpowered)' {'J2': 148.95}
- start 52: refused - refused: five-bar witness: the crank travelled -34.1 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 60: tripped - tripped: runaway: J2 at 94 deg/s powered, over 86 deg/s at t 6.02 s in step 'C1 seeks (J2 pushing)' {'J2': 93.76}
- start 84: tripped - tripped: runaway: J2 at 92 deg/s powered, over 86 deg/s at t 2.68 s in step 'J2 seeks (C1 unpowered)' {'J2': 91.87}
- start 89: refused - refused: five-bar witness: the crank travelled -29.2 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 91: tripped - tripped: runaway: J2 at 91 deg/s powered, over 86 deg/s at t 10.62 s in step 'C1 seeks (J2 pushing)' {'J2': 91.44}
- start 93: tripped - tripped: runaway: J2 at 102 deg/s powered, over 86 deg/s at t 3.60 s in step 'J2 seeks (C1 unpowered)' {'J2': 101.85}

**seed 20261206 - probe + clear @ 55274b2** - not homed or over a ceiling: 
- start 2: refused - refused: belt clear: after the clearing moves J2's probe still carried the arm +0.1 deg (under 30) - the belt holds it; held there, nothing defined 
- start 15: refused - refused: belt clear: after the clearing moves J2's probe still carried the arm +0.0 deg (under 30) - the belt holds it; held there, nothing defined 
- start 60: refused - refused: belt clear: after the clearing moves J2's probe still carried the arm +0.1 deg (under 30) - the belt holds it; held there, nothing defined 

**seed 20261206 - + stop boxes @ 7a13684** - not homed or over a ceiling: 
- start 2: refused - refused: belt clear: after the clearing moves J2's probe still carried the arm +0.1 deg (under 30) - the belt holds it; held there, nothing defined 
- start 15: refused - refused: belt clear: after the clearing moves J2's probe still carried the arm +0.0 deg (under 30) - the belt holds it; held there, nothing defined 
- start 60: refused - refused: belt clear: after the clearing moves J2's probe still carried the arm +0.1 deg (under 30) - the belt holds it; held there, nothing defined 

**seed 20261207 - stock row @ b7fbcd3** - not homed or over a ceiling: 
- start 0: tripped - tripped: runaway: J2 at 91 deg/s powered, over 86 deg/s at t 14.40 s in step 'C1 seeks (J2 pushing)' {'J2': 91.41}
- start 9: tripped - tripped: runaway: J2 at 189 deg/s powered, over 86 deg/s at t 3.44 s in step 'J2 seeks (C1 unpowered)' {'J2': 189.0}
- start 10: tripped - tripped: runaway: J2 at 209 deg/s powered, over 86 deg/s at t 13.65 s in step 'C1 seeks (J2 pushing)' {'J2': 209.34}
- start 16: tripped - tripped: runaway: J2 at 107 deg/s powered, over 86 deg/s at t 2.73 s in step 'J2 seeks (C1 unpowered)' {'J2': 106.98}
- start 18: timeout - aborted: step 'C1 seeks (J2 pushing)' was not done within 40.0 s 
- start 26: tripped - tripped: runaway: J2 at 98 deg/s powered, over 86 deg/s at t 2.90 s in step 'J2 seeks (C1 unpowered)' {'J2': 98.15}
- start 29: tripped - tripped: runaway: J2 at 123 deg/s powered, over 86 deg/s at t 5.56 s in step 'J2 seeks (C1 unpowered)' {'J2': 122.73}
- start 30: tripped - tripped: runaway: J2 at 109 deg/s powered, over 86 deg/s at t 2.45 s in step 'J2 seeks (C1 unpowered)' {'J2': 109.15}
- start 36: refused - refused: five-bar witness: the crank travelled -34.3 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 38: tripped - tripped: runaway: J2 at 102 deg/s powered, over 86 deg/s at t 2.67 s in step 'J2 seeks (C1 unpowered)' {'J2': 102.42}
- start 51: refused - refused: five-bar witness: the crank travelled -30.1 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 52: tripped - tripped: runaway: J2 at 97 deg/s powered, over 86 deg/s at t 2.20 s in step 'J2 seeks (C1 unpowered)' {'J2': 97.0}
- start 55: tripped - tripped: runaway: J2 at 113 deg/s powered, over 86 deg/s at t 12.38 s in step 'C1 seeks (J2 pushing)' {'J2': 112.88}
- start 56: tripped - tripped: runaway: J2 at 97 deg/s powered, over 86 deg/s at t 3.90 s in step 'J2 seeks (C1 unpowered)' {'J2': 96.7}
- start 65: refused - refused: five-bar witness: the crank travelled -31.0 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 66: refused - refused: five-bar witness: the crank travelled -29.8 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 71: tripped - tripped: runaway: J2 at 86 deg/s powered, over 86 deg/s at t 11.34 s in step 'C1 seeks (J2 pushing)' {'J2': 86.3}
- start 73: tripped - tripped: runaway: J2 at 122 deg/s powered, over 86 deg/s at t 2.83 s in step 'J2 seeks (C1 unpowered)' {'J2': 122.0}
- start 88: timeout - aborted: step 're-hold revolute_7 before: C1 seeks (J2 pushing)' was not done within 60.0 s 
- start 90: refused - refused: five-bar witness: the crank travelled -33.6 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 94: refused - refused: five-bar witness: the crank travelled -27.0 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 98: tripped - tripped: runaway: J2 at 137 deg/s powered, over 86 deg/s at t 4.37 s in step 'J2 seeks (C1 unpowered)' {'J2': 137.35}

**seed 20261207 - probe + clear @ 55274b2** - not homed or over a ceiling: 
- start 38: tripped - tripped: runaway: J2 at 102 deg/s powered, over 86 deg/s at t 2.67 s in step 'J2 seeks as a probe (C1 unpowered)' {'J2': 102.42}
- start 48: tripped - aborted: revolute_5 was driven faster than 3.0 (+4.71, its drive pushing that way) in step 'phase 1: everything holds' {'CLAW': 509.53}
- start 52: tripped - tripped: runaway: J2 at 97 deg/s powered, over 86 deg/s at t 2.20 s in step 'J2 seeks as a probe (C1 unpowered)' {'J2': 97.0}

**seed 20261207 - + stop boxes @ 7a13684** - not homed or over a ceiling: 
- start 30: tripped - tripped: runaway: J2 at 87 deg/s powered, over 86 deg/s at t 2.44 s in step 'J2 seeks as a probe (C1 unpowered)' {'J2': 86.89}
- start 38: tripped - tripped: runaway: J2 at 102 deg/s powered, over 86 deg/s at t 2.67 s in step 'J2 seeks as a probe (C1 unpowered)' {'J2': 102.42}
- start 52: tripped - tripped: runaway: J2 at 97 deg/s powered, over 86 deg/s at t 2.20 s in step 'J2 seeks as a probe (C1 unpowered)' {'J2': 97.0}

