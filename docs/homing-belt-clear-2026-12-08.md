# Homing from READY: the belt-clearing moves, before / after (2026-12-08)

The MuJoCo twin only. The stock row is `park_first+witness+J1 @ READY`, run from 100 seeded READY-neighbourhood starts per seed
(`tools/homing_seeded_bench.py run`). "Before" is the homing-claw-down lane's own runs at b7fbcd3. "After" is fc61048:
`FullArmRoutine.belt_clear` on the four J1 @ READY rows (BELT_CLEAR_WHY in `src/sim2real/sim/homing/fullarm_routine.py`).

Rebuild the table:
`python tools/homing_seeded_bench.py table before_06.jsonl after_06.jsonl before_07.jsonl after_07.jsonl --labels ...`

![bench start 2, seed 20261206: the stock row sprang J2 to 176 deg/s here. Now: J1 holds on the belt, J2 + C1 lift the wrist, J1 tilts, J2 seeks past straight down, and phase 1 ends at READY](homing-belt-clear-start2-2026-12-08.png)

Bench start 2 (seed 20261206) is class X, a claw-down jam. The stock row tripped there with J2 at 176 deg/s. Rendered from its twin
trace at t 0, 4, 11, 16 s and at the end (homed, worst zero 0.008 deg).

Not met (lane BLOCKED): seed 20261206 homes 88 of 94 against a target of 90, and 3 starts trip on each seed against a target of 0. The
trips are J2 jams that remain in the stock limp-crank seek (30, 89 / 57, 72, 89) and one C1 lift release (50). On 8 episodes per seed a
wrist joint passes 86 deg/s. These come almost all from phase 1's W1 park touch striking L2: the braked wrist ends phase 0 in a new pose.
A slower park touch (18 deg/s) cleared 2 of 5 such starts in a probe, but that change is not committed.

Gates: a zero counts as silently wrong past routine_ruler.GATE_DEG (0.1 deg). A speed ceiling is 85.9 deg/s per joint. The plant trips
the five-bar joints past it, and the harness reports a powered wrist past it without tripping.

| run | seed | starts | placeable | homed | tripped | refused | timeout | silently wrong | episodes over a speed ceiling | worst zero error (deg) |
|---|---|---|---|---|---|---|---|---|---|---|
| stock row @ b7fbcd3 (seed 20261206) | - | 100 | 94 | 77 | 10 | 7 | 0 | 0 | 10 | 0.0079 |
| belt clear @ fc61048 (seed 20261206) | - | 100 | 94 | 88 | 3 | 1 | 2 | 0 | 8 | 0.0104 |
| stock row @ b7fbcd3 (seed 20261207) | - | 100 | 93 | 71 | 14 | 6 | 2 | 0 | 14 | 0.0079 |
| belt clear @ fc61048 (seed 20261207) | - | 100 | 93 | 88 | 3 | 2 | 0 | 0 | 8 | 0.0106 |

**stock row @ b7fbcd3 (seed 20261206)** - not homed or over a ceiling: 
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

**belt clear @ fc61048 (seed 20261206)** - not homed or over a ceiling: 
- start 5: timeout - aborted: step 'W1 park touch' was not done within 40.0 s {'W1': 110.22}
- start 14: homed - done {'W1': 102.95, 'W2': 88.82}
- start 15: refused - refused: five-bar witness: the crank travelled -28.9 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 30: tripped - tripped: runaway: J2 at 88 deg/s powered, over 86 deg/s at t 20.28 s in step 'J2 seeks (C1 unpowered)' {'J2': 87.51}
- start 43: homed - done {'W1': 87.81}
- start 44: homed - done {'W1': 116.84, 'W2': 96.01}
- start 50: tripped - tripped: runaway: C1 at 88 deg/s powered, over 86 deg/s at t 1.84 s in step 'J2 and C1 lift the wrist off the belt together (J1 held)' {'C1': 87.78}
- start 54: timeout - aborted: step 'W1 parks back 135 deg' was not done within 40.0 s {'W3': 88.53, 'CLAW': 124.27}
- start 89: tripped - tripped: runaway: J2 at 88 deg/s powered, over 86 deg/s at t 28.62 s in step 'J2 seeks (C1 unpowered)' {'J2': 88.38}

**stock row @ b7fbcd3 (seed 20261207)** - not homed or over a ceiling: 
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

**belt clear @ fc61048 (seed 20261207)** - not homed or over a ceiling: 
- start 7: homed - done {'W1': 95.05, 'W2': 102.8}
- start 13: homed - done {'W1': 156.42, 'W2': 176.55, 'W3': 251.82}
- start 57: tripped - tripped: runaway: J2 at 95 deg/s powered, over 86 deg/s at t 20.21 s in step 'J2 seeks (C1 unpowered)' {'J2': 95.13}
- start 65: refused - refused: five-bar witness: the crank travelled -29.0 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  
- start 72: tripped - tripped: runaway: J2 at 101 deg/s powered, over 86 deg/s at t 15.82 s in step 'J2 seeks (C1 unpowered)' {'J2': 100.98}
- start 78: homed - done {'W1': 91.43}
- start 83: homed - done {'W2': 140.62, 'W3': 98.08, 'CLAW': 108.92}
- start 89: tripped - tripped: runaway: J2 at 117 deg/s powered, over 86 deg/s at t 29.24 s in step 'J2 seeks (C1 unpowered)' {'J2': 117.1}
- start 93: homed - done {'W1': 91.17}
- start 94: refused - refused: five-bar witness: the crank travelled -29.2 deg off what its stops give from its limp rest to its stall (tolerance 5) - a stall short of the  

