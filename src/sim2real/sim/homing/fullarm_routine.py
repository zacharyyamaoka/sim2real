"""The full arm's homing ROUTINE (bam_fb_v2: five-bar J1 / J2 / C1, UR wrist W1-W3, crab claw), the rows it is compared with, and what each
row's touch does - sim only; the Sim to Real Agent runs the chosen row on the rack (bam_ws PEP 0047, its 2026-11-13 update).

Every row is a PEP 0002 ``HomingProcedure`` (``plan`` -> robot_msgs ``JointCommandSequence`` over the seven joints, ``observe`` ->
``HomingResult``), so the sequence the twin runs is the sequence the rack runs. What PEP 0047 landed (``fullarm_procedures.FullArmHome``)
stays as it was; the rows here differ from it in three ways:

1. **Where the wrist homes: READY, not the five-bar's home.** The five-bar's single_touch+gff ends with a walk to its home, the gravity
   bowl, where the full arm's claw sits ~101 mm into the belt (bam_rack_twin full_arm; the twin with the belt refuses that pose). Phase 0
   here is the same single_touch+gff with its last walk retargeted to READY (``SingleTouchReady``: the claw over the bin's drop, 215 mm
   over the belt) - the pose the rack walks to anyway (walk_ready) - and the wrist homes there, clear of the belt and the bin on every
   sweep. The routine ends holding READY with the claw plumb (TD4: W1 = L2's angle, W2 +90, W3 0).
2. **How a wrist joint touches its stop** (``touch``):
   ``single``         one seek at the recipe's 36 deg/s and 1 N.m, the zero at its stall (PEP 0047's)
   ``multi``          3D-printer homing: a FAST locate (``seek_speed_deg_s``), back off ``backoff_deg``, then ``touches - 1`` SLOW re-touches
                      (``slow_speed_deg_s``) at the same cap; the zero is the mean of the slow touches. The locate is never a reference -
                      it only finds the stop quickly - and the touches must agree: slow touches within ``consistency_tol_deg`` of each
                      other, the locate within ``locate_tol_deg`` of them, else the routine refuses (``HomingRefused``).
   ``press_reverse``  both stops at half and full cap, every joint, every home (robot_models ``fit(identify="B2")``): the gap and the mesh
                      compliance identified on each run, no stored table; the measured stop span must sit within ``span_tol_deg`` of the
                      CAD's plus a plausible gap, else it refuses (a stall on an obstacle on either side breaks the span).
3. **Every defining stall passes the rotor-phase witness** (PEP 0047's): a board boots reading its output modulo one rotor turn, so on its
   true stop it must read ``stop + phase`` mod 36 deg - including the locate of a multi touch. ``witness_tol_deg`` is PEP 0047's 2 deg by
   default; the rack runs 0.5 deg on a trusted home's own stall (``rotor_phase_from_homed``, ``rack_plan``), which the grid showed refuses
   every near-stop stall the 2 deg one lets through and no true stop (routine_check.tight_witness).

The rows (``ROWS``) are the ruler's list (routine_ruler's docstring); ``make_row(name)`` builds one. **The recommended routine**
(``RECOMMENDED``): V1's order with the stored table and the 0.5 deg witness, taking park_first's path when the witness refuses W1's
first stall - the two orders command the same up to that stall, so the grid scores it exactly from their runs (routine_check.FALLBACK)
and ``rack_plan_fallback`` hands the rack both paths and the branch rule.

Every angle shown is in degrees; the sequences are SI (rad, rad/s, N.m).
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path

from robot_models.homing.fit import fit
from robot_models.homing.protocols import Phase
from robot_models.homing.types import BacklashModel, BacklashTable, HomingResult, JointBacklash
from robot_msgs.control import Elapsed, JointCommand, JointCommandSequence, JointCommandStep, Reached, Stall

from ... import paths as _paths
from . import procedures as five
from .fullarm_plant import C1, CLAW, FIVEBAR, J1, J2, JOINTS, ROLE, W1, W2, W3, WRIST, ArmPrior
from .fullarm_procedures import (
    CLAW_CAP_NM,
    CLAW_HOLD_CAP_NM,
    CLAW_SEEK_SPEED,
    DEFAULT_COMP,
    PARK_BACK_RAD,
    PARK_BACK_SPEED,
    PARK_SEEK_SIDE,
    STEP_TIMEOUT_S,
    J1_HOLD_CAP_NM,
    WITNESS_TOL_RAD,
    WRIST_CAP_NM,
    WRIST_HOLD_CAP_NM,
    WRIST_MOVE_SPEED,
    FullArmHome,
    _by,
    _hold,
    _reached,
    _recapture,
    _seek,
    _stall,
    _to,
    arm_comp,
    full_step,
    project,
    stall_lead,
    step_readings,
    witness_error,
    wrist_seek_distance,
)
from ...named_poses import CRAIG_OFFSET_DEG as _DESCRIPTION_CRAIG_OFFSET_DEG
from ...named_poses import named_pose, wrist_deg
from .procedures import HomingRefused
from .routine_ruler import FIVEBAR_LEVELS

TAU = 2.0 * math.pi
# WHY these offsets (bam_fb_test_rig.gravity.CraigMap on the bam_fb_v2 twin; tests/test_homing_routine.py holds them equal): Craig = URDF +
# offset - the CAD's stops (bundle stops.json) read J2 Craig in [-0.03, 215.0], C1 in [24.77, 335.23]. The description's two numbers
# (sim2real.named_poses), so a pose written in Craig there reads back the same here.
CRAIG_OFFSET_DEG = {J2: _DESCRIPTION_CRAIG_OFFSET_DEG[J2], C1: _DESCRIPTION_CRAIG_OFFSET_DEG[C1]}
READY_CRAIG_DEG = FIVEBAR_LEVELS["READY"]
# TD4 at READY (bam_rack_twin full_arm.wrist_td4: W1 = L2's angle j2 + j3, W2 +90, W3 0; READY's j3 is -64.079 deg): the claw plumb. The
# description's named pose "homing" (bam_ws PEP 0056), never a copy: (1.167, 90.0, 0.0) today
READY_TD4_WRIST_DEG = wrist_deg(named_pose("homing"))  # the homing posture's TD4 wrist (READY's until 2026-11-19, when READY moved)
RECIPE_SEEK_DEG_S = math.degrees(0.1 * TAU)  # 36 deg/s: the recipe's max_vel 0.1 rev/s
MULTI_LOCATE_DEG_S = 60.0  # 0.7 x the wrist's 86 deg/s speed ceiling (the ruler's 0.8 margin, with room for the stall's overshoot)
MULTI_RETOUCH_DEG_S = 9.0  # a quarter of the recipe
MULTI_BACKOFF_DEG = 4.0
FAST_MOVE_DEG_S = 60.0  # the fast rows' moves (to 0, to TD4, across, parking back): as fast as their seeks
PARK_UNLOAD_DEG = 5.0  # the fast park-back's slow first part: the forearm / stop contact unloads (PARK_BACK_SPEED's WHY), then full speed
CONSISTENCY_TOL_DEG = 0.25
LOCATE_TOL_DEG = 1.5
SPAN_TOL_DEG = 1.0
GAP_MAX_DEG = 1.0  # the most backlash a GIM4305-10 could plausibly carry (datasheet class: 12-18 arcmin): a "gap" past it is not a gap
TOUCHES = ("single", "multi", "press_reverse")
# WHY "ready" is not renamed with the named pose (bam_ws 2026-11-21, "ready" -> "ready_to_pick"): it labels this routine's option, the wrist
# homed at the homing routine's READY (READY_CRAIG_DEG = FIVEBAR_LEVELS["READY"], the named pose "homing"), never the description's READY
WRIST_POSES = ("ready", "bowl")

# -- J1's home: ONE definition for the twin and the rack (j1_home: every number and its WHY; the rack entry point j1_rack runs the same steps)
from .j1_home import (  # noqa: E402 - beside the routine's other constants, where they always were
    J1_ENVELOPE_MAX_RAD,
    J1_FRICTION_MAX_NM,
    J1_GRAVITY_WORST_NM,
    J1_JOINT_CAP_NM,
    J1_KP_NM_PER_RAD,
    J1_READY_RAD,
    J1_RETURN_SPEED,
    J1_SEEK_CAP_NM,
    J1_SEEK_SPEED,
    J1_SEEK_TRAVEL_RAD,
    J1_STALL_EFFORT_NM,
    J1_STOP_SIDE,
    back_command,
    effort_stall,
    seek_command,
)
from .j1_home import reached_j1 as _reached_j1  # noqa: E402


def j1_gravity_nm(j1_rad: float) -> float:
    """J1's gravity feed-forward at URDF angle ``j1_rad`` (N.m): the rack's own (bam_rack_twin.hardware.j1_gains, read from its file)."""
    from .fullarm_plant import J1_RACK_ZERO_BOARD_RAD, j1_rack_gains  # noqa: PLC0415

    return float(j1_rack_gains().j1_gravity_nm(j1_rad + J1_RACK_ZERO_BOARD_RAD))


def craig_to_cad(joint: str, craig_deg: float) -> float:
    """A five-bar drive's Craig angle (deg) in the procedures' CAD / URDF frame (rad), C1 wrapped onto (-180, 180]."""
    value = math.radians(craig_deg - CRAIG_OFFSET_DEG[joint])
    return math.remainder(value, TAU) if joint == C1 else value


def ready_cad() -> dict:
    return {J2: craig_to_cad(J2, READY_CRAIG_DEG[0]), C1: craig_to_cad(C1, READY_CRAIG_DEG[1])}


# ------------------------------------------------------------------------------------------------------------------------ phase 0


@dataclass
class SingleTouchReady(five.SingleTouch):
    """sim2real ``procedures.SingleTouch`` (the five-bar's real default, inside RealRow's ``single_touch_ready+gff``) with its last walk
    ending at READY instead of tview's home (module docstring, 1). Everything before that walk - J1 held, J2's seek with C1 unpowered,
    C1's with J2 pushing, the defines - is SingleTouch's own."""

    name: str = "single_touch_ready"

    def plan(self, prior, so_far):
        sequence = super().plan(prior, so_far)
        if sequence is None:
            return None
        target = ready_cad()
        steps = list(sequence.steps)
        last = steps[-1]
        if last.name != "J2 + C1 home":
            raise RuntimeError(f"SingleTouch's last step is {last.name!r}, not the walk home this retargets")
        cad = {j: prior.stops.q_rad(j, +1) for j in five.DRIVES}
        steps[-1] = five._diagonal({J2: target[J2], C1: target[C1]}, cad, "J2 + C1 home (to READY)", others=(J1,))
        return replace(sequence, steps=tuple(steps), name=sequence.name.replace("single touch", "single touch to READY"))


five.PROCEDURES.setdefault(SingleTouchReady().name, SingleTouchReady)


def _c1seek_ready_class():
    """c1_seek's SingleTouchC1Seek (C1 seeking beside J2 in J2's first seek, the crank never let go once powered) walking to READY."""
    from .c1_seek import VARIANTS, SingleTouchC1Seek  # noqa: PLC0415

    @dataclass
    class SingleTouchC1SeekReady(SingleTouchC1Seek):
        name: str = "single_touch_c1seek_ready"

        def plan(self, prior, so_far):
            sequence = super().plan(prior, so_far)
            if sequence is None:
                return None
            steps = list(sequence.steps)
            if steps[-1].name != "J2 + C1 home":
                raise RuntimeError(f"the last step is {steps[-1].name!r}, not the walk home this retargets")
            target = ready_cad()
            cad = {j: prior.stops.q_rad(j, +1) for j in five.DRIVES}
            steps[-1] = five._diagonal({J2: target[J2], C1: target[C1]}, cad, "J2 + C1 home (to READY)", others=(J1,))
            return replace(sequence, steps=tuple(steps), name=sequence.name + ", to READY")

    VARIANTS.setdefault(SingleTouchC1SeekReady().name, SingleTouchC1SeekReady)
    return SingleTouchC1SeekReady


_c1seek_ready_class()


# -- the five-bar's stall witness (homing-from-ready, 2026-12-07) --------------------------------------------------------------------
# WHY a witness on the five-bar's two stalls: from a READY-neighbourhood start the unpowered arm falls onto the belt, and on 7 of the lane's
# 100 seeded starts (seed 20261206) it stands on its claw there: J2's first seek stalls a few degrees off its hanging rest and C1's seek
# 15-20 deg later, both on the belt, and both were labelled the upper stops - the walk to READY from that frame then tripped C1 (87-97
# deg/s at waypoint 6) or timed out. The two stalls carry a check that needs no zero: J2 on its stop with the crank LIMP leaves the crank
# at its gravity rest (recovery_ff.limp_rest: 152.31 deg on the comp, J1's tilt does not move it), so C1's own seek then travels from that
# rest to its stop - 45.47 deg - a relative reading. Measured on six homed starts: 45.45-45.65; on the belt: 17, 9 and 0.6 deg.
FIVEBAR_LIMP_SEEK_STEP = "J2 seeks (C1 unpowered)"
FIVEBAR_C1_SEEK_STEP = "C1 seeks (J2 pushing)"
FIVEBAR_WITNESS_TOL_DEG = 5.0  # 25x the six homed starts' spread around the comp (0.2 deg); 12 deg inside the nearest belt stall seen
# -- the claw off the belt (homing-claw-down, 2026-12-07; FullArmRoutine.claw_fold) -----------------------------------------------------
# CLAW_FOLD_WHY: power lost near READY lets the arm fall until the W2 / W3 housing or the claw rests on the belt (bench seed 20261206:
# J2 -32..-22 with L2 plumb, or standing on the claw at J2 ~ -5). L1 hangs straight down at J2 0 (the twin's J2 axis at x 0.157, z 0.617,
# L1 0.238 m), so J2's + seek first lowers the elbow ~24 mm into the belt: J2 sticks at its cap, its stall fires there and, when the wrist
# frees in C1's seek, J2 lurches to 91-176 deg/s (or both stalls land on the belt: the five-bar witness's refusals). With unknown zeros only
# relative moves and stalls are available, and W1's park touch is the one wrist move with a known end: whatever stops a +W1 sweep at its
# cap - its stop or the gripper on the forearm - leaves the claw folded back along L2 (PEP 0047, 4). So the five-bar's first J2 seek runs
# with the claw folded; J2 then backs off its stop a known amount and W1 parks the claw back 135 deg there, and the stock J2 seek runs
# again - its end is the limp-crank reading the five-bar witness and J2's define take, the wrist unfolded as on every start the stock
# routine homed.
CLAW_FOLD_STEP = "W1 folds the claw off the belt (park touch, J2 held, C1 unpowered)"
CLAW_FOLDED_LIFT_STEP = "J2 seeks with the claw folded (C1 unpowered)"
CLAW_BACKOFF_STEP = "J2 backs off its stop with the claw folded (C1 unpowered)"
CLAW_UNTUCK_STEP = "W1 untucks 135 deg (J2 held, C1 unpowered)"
# WHY 45 deg back off the stop before the untuck (sim): untucking on the stop (125) pressed the claw on base_link (timed out); untucking
# 75 deg above a fallen start left J2 at 31-48 and a claw sticking out (W3 ~90) met the belt and sprang W1 to 129-260 deg/s. At J2 ~80 the
# elbow is 0.58 m up and the wrist behind the belt's near edge (x < 0.125).
CLAW_BACKOFF_DEG = 45.0
# WHY a phase boundary and a refusal after the folded seek (sim, starts 17 / 89: 0-3 deg): when the claw stays caught on the belt the
# folded seek stalls where it began; driving W1 back over the belt from there sprang it to 190-260 deg/s. Fallen starts lie 110-160 deg
# below J2's stop, so a folded seek that carried J2 less than this has met the belt, not the stop: hold, define nothing, refuse.
CLAW_LIFT_MIN_DEG = 30.0
# -- the five-bar clears the belt before J2's first seek (homing, 2026-12-08; FullArmRoutine.belt_clear) ----------------------------------
# BELT_CLEAR_WHY: after power is lost near READY the stock row failed 17 of seed 20261206's 94 placeable starts, all from two rests.
# Class X (10): the claw down, J2 -32..-20, the W2 housing flat on the belt (mu 1, ~14 N of the arm's 20 N on it). J2's seek lowers the
# elbow 24 mm through L1's straight-down; the housing jams, J2 presses at its cap with its lead winding up and springs at 91-176 deg/s
# when the housing slips. No single joint moves the jammed arm (J2 or C1 alone stall at their caps both ways: any one motion drags the
# housing along the belt), but J2 -20 with C1 -50 together (C1 2.5x faster) raises the elbow while L2 swings the housing back under it -
# the contact moves up, so it opens instead of sliding (twin: off the belt 1.2 s in, J2 <= 2.8 N.m, C1 <= 10). Class Y (7): J2 -6..-3,
# the wrist hooked over the belt's near edge with the five-bar at its toggle: J2 and C1 bind at their caps whatever the mix, the witness
# then refuses. J1 tilting the arm's plane 30 deg lifts a wrist ~0.57 m under the shoulder by ~7 cm and slides it along the edge, off it.
# Order: tilt (a hooked wrist comes off; a claw-down one is held by its 14 N of friction and the J1 stall ends the tilt), lift, tilt again
# (the lifted claw-down arm now tilts; a hooked one tilts on, 60 deg total, both homed). Every move is relative (nothing is known before
# the defines), nothing is defined, and the stock limp-crank J2 seek and the witness run after it as before. Only after a jam
# (BELT_PROBE_WHY): run on every start the moves flung the braked wrist into phase-1 strikes on starts the stock row homed cleanly. Measured on the twin: the
# lift alone or the tilt alone leaves one class failing; lift first hooks Y harder; tilt first at J1's hold cap springs X (92 deg/s).
# BELT_PROBE_WHY (the homing lane's review, 2026-12-09): clearing on every start (fc61048) flung the braked wrist with the tilting
# plane on starts the stock row homed cleanly - 5 per seed then struck L2 in phase 1's W1 park touch past the wrist's 86 deg/s ceiling,
# and one timed out. So the clearing runs only where it is needed: phase 0 first runs the stock limp-crank J2 seek alone as a probe,
# with one more done-when - J2 presses its cap (the stock lead) at under half its pace: the belt holds it - so a jam ends there instead
# of creeping until it springs. Fallen starts rest 110-160 deg under J2's upper stop (CLAW_LIFT_MIN_DEG's measurement, the same
# READY-neighbourhood falls), and every jam seen stalled within 5 deg (class X at J2 -25, class Y at -3): a probe that carried J2 under
# BELT_JAM_TRAVEL_DEG met the belt. Then the stock five-bar runs (its own J2 seek stalls at once on the stop the probe reached), with the
# clearing moves before it only after a jam. Nothing is defined in the probe.
BELT_PROBE_STEP = "J2 seeks as a probe (C1 unpowered)"
BELT_PROBE_AGAIN_STEP = "J2 seeks as a probe again, the belt cleared (C1 unpowered)"
BELT_PROBE_AGAIN_DEG = 60.0
BELT_J1_BACK_STEP = "J1 back to where it began (J2 held, C1 unpowered)"
# BELT_J1_BACK_WHY (twin, seed 20261207 starts 65 / 90): with the plane still tilted up to 60 deg, the second probe and the stock seek
# carried the wrist into base_link at J2 ~108 and the jam sprang J2 to 91-95 deg/s. The second probe now moves J2 a bounded 60 deg - past
# straight down, the wrist up and behind the belt - and J1 then goes back to the reading it began the probe phase at (a J1 stall ends it
# where something holds it), so the stock five-bar runs in the plane it would have.
# WHY a second probe after the clearing moves, and a named refusal when it jams too (twin, bench start 60 of seed 20261206): a lift that
# ended on its stall before the housing came free left the arm on the belt; the stock seek then jammed and the C1 seek sprang J2 to
# 216 deg/s. Clearing is tried once; an arm the belt still holds is held there and refused, nothing defined.
BELT_JAM_TRAVEL_DEG = 30.0
# WHY the probe presses at 6 N.m, not the stock seek's 10 (twin, bench start 84 of seed 20261206): a jam that slips before J2 reaches its
# cap springs it from whatever it pressed with - 92 deg/s at 10 N.m; at 6 it homes. The free arm needs under ~5 N.m to rise (the comp's
# feed-forward at the stop is 4.94); a probe the arm's weight slows past 30 deg of travel is read as free and the stock seek, at 10,
# carries it on.
BELT_PROBE_CAP_NM = 6.0
# WHY a slow, bounded probe - 40 deg at 6 deg/s, not the stock seek's 18 deg/s to the stop (twin, seed 20261207 starts 38 / 52): there the
# housing slipped off the belt a second into the seek and the arm fell toward straight down under gravity with J2's setpoint ahead of it -
# 102 / 97 deg/s, the same as the stock row whatever the cap. A setpoint that crawls stays behind a falling arm, so the PD brakes the fall;
# 40 deg is past the 30 that reads the arm as free, and the stock seek carries it on from there.
BELT_PROBE_DEG = 40.0
BELT_PROBE_DEG_S = 6.0
BELT_CLEAR_TILT_STEP = "J1 tilts the arm's plane off the belt (five-bar limp, wrist braked)"
BELT_CLEAR_LIFT_STEP = "J2 and C1 lift the wrist off the belt together (J1 held)"
BELT_CLEAR_TILT_AGAIN_STEP = "J1 tilts the arm's plane again (five-bar limp, wrist braked)"
BELT_CLEAR_TILT_DEG = 30.0
# WHY 5 deg/s (twin, the first full bench at 10): the braked wrist swings with the tilting plane, and at 10 deg/s it was flung onto W2's
# stop or into L2 on 3 starts the stock row homed (8, 23, 54), whose phase-1 W1 park touch then struck L2 (W3 195, W2 207 deg/s); at 5
# deg/s 8 and 23 home. Holding the wrist powered through the moves instead was worse (W1 199 deg/s on start 0).
BELT_CLEAR_TILT_DEG_S = 5.0
# WHY a stall on the tilts (twin, bench start 3): a tilt whose wrist the belt holds creeps, then lets go with J1's setpoint 30 deg ahead
# and J1 springs to 88-92 deg/s (its 86 deg/s runaway stop). J1's rack PD (kp 445 N.m/rad) presses its 7 N.m cap with ~1 deg of lead, so
# 2 deg of lead at under 3 deg/s is the belt holding it: the tilt ends there, never springs.
BELT_CLEAR_TILT_STALL_LEAD_DEG = 2.0
BELT_CLEAR_TILT_STALL_DEG_S = 3.0
BELT_CLEAR_LIFT_J2_DEG = 20.0
BELT_CLEAR_LIFT_C1_DEG = 50.0
BELT_CLEAR_LIFT_J2_DEG_S = 6.0
BELT_CLEAR_LIFT_C1_DEG_S = 15.0
# WHY J2 at 4 N.m in the lift (twin): the claw-down lift needs <= 2.8 N.m on J2; at the stock 10 the lift drove a hooked (Y) arm deeper
# into its toggle and the second tilt then stuck and sprang J1
BELT_CLEAR_LIFT_J2_CAP_NM = 4.0
BELT_CLEAR_LIFT_C1_CAP_NM = 10.0
# BELT_CLEAR_LIFT_STALL_WHY (twin, bench starts 21 / 59 at the full bench): a lift the tilted arm's wrist drags along the belt jams, its
# setpoint runs on, and the release sprang J2 to 98 / C1 to 93 deg/s (start 59's C1 slid at ~10 deg/s at its cap first). The lift ends
# where a joint lags its setpoint by 0.6 of the PD's sag under its cap while slower than its own pace (C1 59 sprang with 17 deg of
# lead, under cap / kp = 18: the board's PD presses the cap before its lead reaches that; behind the J2 probe, start 2's C1 sprang to
# 88 deg/s from 13.6 deg at 0.75); nothing after it relies on how far it got - a lift that stopped short leaves the second probe to
# refuse (starts 2 and 60). Tried and dropped there: J2 backing off the probe's press first, and a second lift (neither freed 2 or 60).
BELT_CLEAR_LIFT_STALL_SAG_FRACTION = 0.6
BELT_CLEAR_SETTLE_S = 1.0


def fivebar_witness_travel_deg(comp: str = DEFAULT_COMP) -> float:
    """What C1's seek travels from the limp crank's rest (J2 on its upper stop) to C1's upper stop, on ``comp`` (deg)."""
    from .fullarm_plant import arm_prior  # noqa: PLC0415
    from .recovery_ff import limp_rest  # noqa: PLC0415

    prior = arm_prior()
    rest = limp_rest(arm_comp(comp), {J1: 0.0, J2: prior.stops.q_rad(J2, +1)}, near=prior.stops.q_rad(C1, +1))
    if rest is None:
        raise RuntimeError(f"the comp {comp!r} has no limp-crank rest at J2's upper stop")
    return math.degrees(prior.stops.q_rad(C1, +1) - rest)


def fivebar_witness_error_deg(c1_at_j2_stall_rad: float, c1_at_c1_stall_rad: float, comp: str = DEFAULT_COMP) -> float:
    """The crank's measured travel (its reading at C1's stall minus at J2's, the crank limp in between) minus what the stops give (deg)."""
    return math.degrees(c1_at_c1_stall_rad - c1_at_j2_stall_rad) - fivebar_witness_travel_deg(comp)


def park_stall(joint: str, seek_speed: float, kp_nm_per_rad: float) -> Stall:
    """A parking touch's done-when: the setpoint leads past the PD's sag under the cap (``stall_lead``: the board presses at its cap) while
    the joint moves slower than HALF its seek's own speed. WHY not the defining seeks' 0.01 rad/s (homing-claw-down, 2026-12-07): a park
    touch that meets the forearm with the claw's moving finger pries the 0.3 N.m claw open and keeps creeping at 6-30 deg/s under W1's
    1 N.m cap - never 'stopped' - until the finger slips off L2 and W1 springs from its wound-up lead to 247 deg/s (verifier start 10,
    seed 8675309). A joint at its cap that cannot keep half its setpoint's pace is held by something; the park touch is never a reference,
    only a parking move (fullarm_procedures' docstring), so ending it there is all it needs. In free motion the board tracks at the seek
    speed with a lead of its gravity sag only (< cap / kp), so this never fires there."""
    return Stall(joint=joint, lead=stall_lead(joint, WRIST_CAP_NM, kp_nm_per_rad), speed=0.5 * seek_speed)


def fivebar_hold_at(target: dict, comp: str = DEFAULT_COMP, ff_scale: float = 1.0, j1_rad: float = 0.0) -> dict:
    """The five-bar held at ``target`` (CAD rad) on the comp's gravity there with J1 at ``j1_rad`` (the plane's tilt turns gravity onto
    the joint axes), J1 held: what phase 1 sends J1 / J2 / C1 every step."""
    gravity = arm_comp(comp, ff_scale).torque({J1: j1_rad, J2: target[J2], C1: target[C1]}) or {J2: 0.0, C1: 0.0}
    return {J1: _hold(J1), J2: JointCommand.to(J2, target[J2], speed=0.1 * TAU, max_effort=10.0, feedforward_effort=gravity[J2]),
            C1: JointCommand.to(C1, target[C1], speed=0.1 * TAU, max_effort=7.0, feedforward_effort=gravity[C1])}


# ------------------------------------------------------------------------------------------------------------------------ the routine


@dataclass
class FullArmRoutine(FullArmHome):
    """``FullArmHome`` (PEP 0047: phase 0 the five-bar with the wrist braked, phase 1 the claw then the wrist one joint at a time in
    ``order``) with the wrist homed at ``wrist_pose`` and each wrist joint touched as ``touch`` says (module docstring)."""

    wrist_pose: str = "ready"
    touch: str = "single"
    touches: int = 2
    seek_speed_deg_s: float = RECIPE_SEEK_DEG_S
    move_speed_deg_s: float = RECIPE_SEEK_DEG_S
    slow_speed_deg_s: float = MULTI_RETOUCH_DEG_S
    backoff_deg: float = MULTI_BACKOFF_DEG
    consistency_tol_deg: float = CONSISTENCY_TOL_DEG
    locate_tol_deg: float = LOCATE_TOL_DEG
    span_tol_deg: float = SPAN_TOL_DEG
    end: str = "td4"
    use_table: bool = True
    # WHY a knob (the routine's grid, 2026-11-13): at PEP 0047's 2 deg the witness passed W2 stalling 1.24 deg short of its stop, the gripper
    # plate on the forearm (W1 parked at +33, W3 at -119): a silent wrong. Calibrated on a trusted home's own stall (the rack's
    # rotor_phase_from_homed is), the same stop reads the same to ~0.1 deg (the rack's W1 / W2 / claw over three homes), so 0.5 deg holds.
    witness_tol_deg: float = math.degrees(WITNESS_TOL_RAD)
    # J1's home before the claw and the wrist (module constants' WHY); off: J1 held as PEP 0047 holds it
    home_j1: bool = False
    j1_seek_cap_nm: float = J1_SEEK_CAP_NM
    # which of J1's stops the seek defines on (j1_home.seek_command's WHY): -1 the top (the rack's 11-14 homes), +1 the other one
    j1_stop_side: int = J1_STOP_SIDE
    # "effort" (the rack's rule) or "lead" (robot_msgs Stall - the trap the adversarial row shows: a gravity stall read as the stop)
    j1_stall_rule: str = "effort"
    # the five-bar's stall witness (FIVEBAR_WITNESS_TOL_DEG's WHY): phase 0 ends at the five-bar's defines, the witness is read there, and
    # the walk to READY runs as its own phase only when it passes - else the routine refuses with the arm holding on its two stalls
    fivebar_witness: bool = False
    # the claw off the belt while L1 passes straight down (CLAW_FOLD_WHY): W1 folds the claw onto the forearm before J2's first seek,
    # J2 seeks with it folded, W1 untucks 135 deg with J2 on its stop, then J2's stock seek (the witness's limp reading) runs again
    claw_fold: bool = False
    # the five-bar probes with J2 first and clears the belt only after a jam (BELT_PROBE_WHY, BELT_CLEAR_WHY): J1 tilts, J2 + C1 lift
    # the wrist, J1 tilts again, J2 probes again (an arm the belt still holds is refused)
    belt_clear: bool = False
    evidence_plan: list = field(default_factory=list)

    def __post_init__(self):
        if self.wrist_pose not in WRIST_POSES:
            raise ValueError(f"wrist_pose must be one of {WRIST_POSES}, not {self.wrist_pose!r}")
        if self.touch not in TOUCHES:
            raise ValueError(f"touch must be one of {TOUCHES}, not {self.touch!r}")
        if self.touch == "multi" and self.touches < 2:
            raise ValueError("a multi touch needs a locate and at least one re-touch (touches >= 2)")
        if self.fivebar_name is None:
            self.fivebar_name = "single_touch_ready+gff" if self.wrist_pose == "ready" else "single_touch+gff"
        if not self.name:
            self.name = self.default_name()
        super().__post_init__()

    def default_name(self) -> str:
        touch = {"single": "single" if abs(self.seek_speed_deg_s - RECIPE_SEEK_DEG_S) < 1e-9 else f"single {self.seek_speed_deg_s:g} deg/s",
                 "multi": f"multi x{self.touches}", "press_reverse": "press_reverse"}[self.touch]
        return f"{self.order}{'+witness' if self.witness else ''}{' +J1' if self.home_j1 else ''} · {touch} · wrist at {self.wrist_pose}"

    @property
    def _seek_speed(self) -> float:
        return math.radians(self.seek_speed_deg_s)

    @property
    def _move_speed(self) -> float:
        return math.radians(self.move_speed_deg_s)

    @property
    def _fast(self) -> bool:
        return self.move_speed_deg_s > RECIPE_SEEK_DEG_S + 1e-9

    # -- plan ------------------------------------------------------------------------------------------------------------------------

    def plan(self, prior: ArmPrior, so_far: Sequence[Phase]):
        if self.fivebar_witness and not self.wrist_only:
            return self._plan_witnessed(prior, so_far)
        if self.wrist_only or len(so_far) != 1:
            return super().plan(prior, so_far)
        return self._phase1_at_target(prior)

    def _phase1_at_target(self, prior: ArmPrior) -> JointCommandSequence:
        target = ready_cad() if self.wrist_pose == "ready" else {j: v for j, v in five.home_cad(prior).items() if j in (J2, C1)}
        return self._phase1(prior, fivebar_holds=fivebar_hold_at(target, self.comp, self.ff_scale), fivebar_target=target)

    def _plan_witnessed(self, prior: ArmPrior, so_far: Sequence[Phase]):
        """Three phases (``fivebar_witness``): the five-bar up to its defines; its walk to READY, planned only once the witness has passed
        (``_fivebar_witness``) - none when it refused; then phase 1."""
        if not so_far:
            sequence = super().plan(prior, [])
            head = None
            if self.belt_clear:
                if self.claw_fold:
                    raise ValueError("belt_clear and claw_fold are two answers to the same belt; a row takes one")
                head = self._belt_probe(sequence)
                self._fivebar_clear = self._clear_phase(sequence)
            if self.claw_fold:
                head, sequence = self._fold_claw(sequence)
            names = [s.name for s in sequence.steps]
            if FIVEBAR_C1_SEEK_STEP not in names:
                raise RuntimeError(f"the five-bar sequence has no step {FIVEBAR_C1_SEEK_STEP!r} to end its first phase on")
            # the first phase keeps every step up to the walk's first move (the define, and single_touch's J1 steps its observe reads)
            cut = next((i for i, n in enumerate(names) if i > names.index(FIVEBAR_C1_SEEK_STEP)
                        and not n.startswith(("J1 seeks", "J1 to home"))), len(names))
            self._fivebar_walk = replace(sequence, steps=sequence.steps[cut:], name=sequence.name + " - its walk")
            self._fivebar_first = replace(sequence, steps=sequence.steps[:cut])
            if self.belt_clear:
                self._fivebar_first = self._after_probe(self._fivebar_first)
            return head if head is not None else self._fivebar_first
        if any(phase is None for phase in so_far):
            # a placeholder (routine_check.preplan, rack_plan): "phase 1 from the count alone" - the claw and the wrist
            return self._phase1_at_target(prior)
        fold = 1 if self.claw_fold else 0
        if self.belt_clear:
            # the probes' own checks (BELT_PROBE_WHY): the clearing moves only after a jam, the five-bar only once J2 runs free
            route, value = self._belt_route(so_far)
            if route == "plan":
                if value == "clear":
                    return self._clear_for(self._fivebar_clear, so_far)
                return self._fivebar_first if value == "plain" else None
            fold = value
        elif fold and len(so_far) == 1:
            # the fold's own check (CLAW_LIFT_CHECK's WHY): the rest of the five-bar runs only once J2 has carried the folded arm
            return self._fivebar_first if self._claw_lifted(so_far[0]) else None
        k = len(so_far) - fold
        if k == 1:
            if not self._fivebar_witness(prior, so_far[fold]):
                return None
            return self._fivebar_walk if self._fivebar_walk.steps else self._phase1_at_target(prior)
        if k == 2 and self._fivebar_walk.steps:
            return self._phase1_at_target(prior)
        return None

    def _first_phase(self, sequence: JointCommandSequence) -> JointCommandSequence:
        names = [st.name for st in sequence.steps]
        cut = next((i for i, n in enumerate(names) if i > names.index(FIVEBAR_C1_SEEK_STEP)
                    and not n.startswith(("J1 seeks", "J1 to home"))), len(names))
        return replace(sequence, steps=sequence.steps[:cut])

    def _after_probe(self, sequence: JointCommandSequence) -> JointCommandSequence:
        """A five-bar phase that follows the probe: its steps from the clearing moves or the J2 re-hold on. WHY (twin, the probe's
        first subset): the stock phase opens with 'J1 holds', J2 and C1 limp for 0.3 s - behind a probe that left J2 pressing its upper
        stop the arm fell from it and the re-hold caught it at 510 deg/s."""
        names = [st.name for st in sequence.steps]
        first = next(i for i, n in enumerate(names) if n == BELT_CLEAR_TILT_STEP or n.startswith("re-hold"))
        return replace(sequence, steps=sequence.steps[first:])

    def _belt_probe(self, sequence: JointCommandSequence) -> JointCommandSequence:
        """The probe (BELT_PROBE_WHY): the five-bar's steps up to its stock limp-crank J2 seek, that seek renamed, bounded, slower and
        softer (BELT_PROBE_DEG, _DEG_S, _CAP_NM), also ending where J2 presses its cap at under half its pace."""
        steps = list(sequence.steps)
        names = [st.name for st in steps]
        at = names.index(FIVEBAR_LIMP_SEEK_STEP)
        seek = steps[at]
        j2 = next(c for c in seek.commands if c.joint == J2)
        # WHY the PD's sag under the cap, not the stock stall's lead, and a 0.05 s dwell (twin, seed 20261207 start 9): the jammed J2
        # reached its 10 N.m cap with 26 deg of lead (the stock stall needs 28.4), crept at 2-7 deg/s while the lead grew, and broke
        # loose to 189 deg/s before a 0.2 s dwell under half pace held
        cap, pace, dist = BELT_PROBE_CAP_NM, math.radians(BELT_PROBE_DEG_S), math.radians(BELT_PROBE_DEG)
        j2p = replace(j2, max_effort=cap, speed=pace, distance=dist)
        jam = Stall(joint=J2, lead=cap / five.BOARD_KP_NM_PER_RAD[J2], speed=0.5 * pace, dwell=0.05)
        extra = (Elapsed(duration=dist / pace + BELT_CLEAR_SETTLE_S),)
        probe = replace(seek, name=BELT_PROBE_STEP, commands=tuple(j2p if c.joint == J2 else c for c in seek.commands),
                        done_when=(*seek.done_when, jam, *extra), define_position={})
        return replace(sequence, steps=tuple(steps[:at] + [probe]), name=sequence.name + " - its J2 probe")

    def _clear_phase(self, sequence: JointCommandSequence) -> JointCommandSequence:
        """After a jam: the clearing moves, the J2 re-hold with C1 held, the probe again - a bounded move, BELT_PROBE_AGAIN_DEG - and J1
        back to where it began (BELT_J1_BACK_WHY; its target is the probe phase's own J1 reading, set by ``_clear_for``)."""
        cleared = self._after_probe(self._clear_belt(sequence))
        names = [st.name for st in cleared.steps]
        at = names.index(FIVEBAR_LIMP_SEEK_STEP)
        probe = self._belt_probe(replace(cleared, steps=cleared.steps[:at + 1])).steps[-1]
        j2 = next(c for c in probe.commands if c.joint == J2)
        again = math.radians(BELT_PROBE_AGAIN_DEG)
        bounded = replace(j2, distance=again)
        probe = replace(probe, name=BELT_PROBE_AGAIN_STEP, commands=tuple(bounded if c.joint == J2 else c for c in probe.commands),
                        done_when=(*(d for d in probe.done_when if not isinstance(d, Elapsed)),
                                   Elapsed(duration=again / float(j2.speed) + BELT_CLEAR_SETTLE_S)))
        rehold = cleared.steps[at - 1]
        speed = math.radians(BELT_CLEAR_TILT_DEG_S)
        back_for = 2.0 * math.radians(BELT_CLEAR_TILT_DEG) / speed + BELT_CLEAR_SETTLE_S
        stall = Stall(joint=J1, lead=math.radians(BELT_CLEAR_TILT_STALL_LEAD_DEG), speed=math.radians(BELT_CLEAR_TILT_STALL_DEG_S), dwell=0.05)
        back = replace(rehold, name=BELT_J1_BACK_STEP, define_position={}, timeout=back_for + 2.0,
                       commands=tuple(JointCommand.to(J1, 0.0, speed=speed, max_effort=J1_HOLD_CAP_NM) if c.joint == J1 else
                                      JointCommand.hold(J2, max_effort=10.0) if c.joint == J2 else c for c in rehold.commands),
                       done_when=(stall, Reached(joints=(J1,), tolerance=math.radians(1.0), speed=0.02, dwell=0.2),
                                  Elapsed(duration=back_for)))
        return replace(cleared, steps=tuple(cleared.steps[:at]) + (probe, back), name=cleared.name + " - the belt cleared")

    def _clear_for(self, template: JointCommandSequence, so_far: Sequence[Phase]) -> JointCommandSequence:
        """The clear phase with J1's way back aimed at J1's reading when the probe phase began (raw: nothing is defined yet)."""
        start = float(so_far[0].log["position"][0][list(so_far[0].sequence.joint_names).index(J1)])
        steps = tuple(replace(st, commands=tuple(replace(c, position=start) if c.joint == J1 else c for c in st.commands))
                      if st.name == BELT_J1_BACK_STEP else st for st in template.steps)
        return replace(template, steps=steps)

    def _belt_route(self, so_far: Sequence[Phase]) -> tuple[str, object]:
        """Where a belt-clearing five-bar is after ``so_far`` (BELT_PROBE_WHY): ("plan", "plain" | "clear" | None) while its probe
        phases decide what runs next (None: refused, the belt still holds it), else ("past", how many probe phases ran)."""
        n = len(so_far)
        if n == 1:
            jammed = self._belt_jammed(so_far[0], BELT_PROBE_STEP)
            self._belt_pre = 2 if jammed else 1
            self.notes["belt_cleared"] = jammed
            return "plan", "clear" if jammed else "plain"
        if n == 2 and getattr(self, "_belt_pre", 1) == 2:
            if self._belt_jammed(so_far[1], BELT_PROBE_AGAIN_STEP):
                self.notes["belt_still_jammed"] = self.notes.get("belt_probe_again_travel_deg")
                return "plan", None
            return "plan", "plain"
        return "past", getattr(self, "_belt_pre", 1)

    def _jammed_travel(self, travel_rad: float) -> bool:
        return math.degrees(travel_rad) < BELT_JAM_TRAVEL_DEG

    def _belt_jammed(self, phase: Phase, step: str) -> bool:
        """Did the probe ``step`` carry J2 under BELT_JAM_TRAVEL_DEG (BELT_PROBE_WHY)? A note either way."""
        ends = five.step_ends(project(phase, FIVEBAR))
        names = list(ends)
        if step not in ends:
            return True  # the probe never ended (the phase aborted): nothing to read a free J2 from
        before = names[names.index(step) - 1]
        travel = ends[step].raw[J2] - ends[before].raw[J2]
        key = "belt_probe_travel_deg" if step == BELT_PROBE_STEP else "belt_probe_again_travel_deg"
        self.notes[key] = round(math.degrees(travel), 2)
        return self._jammed_travel(travel)

    def _claw_lifted(self, phase: Phase) -> bool:
        """Did J2 carry the folded arm off the belt (CLAW_LIFT_MIN_DEG's WHY)? A note either way."""
        ends = five.step_ends(project(phase, FIVEBAR))
        travel = math.degrees(ends[CLAW_FOLDED_LIFT_STEP].raw[J2] - ends[CLAW_FOLD_STEP].raw[J2])
        self.notes["claw_fold_lift_deg"] = round(travel, 2)
        if travel < CLAW_LIFT_MIN_DEG:
            self.notes["claw_fold_refused"] = round(travel, 2)
            return False
        return True

    def _fold_claw(self, sequence: JointCommandSequence) -> tuple[JointCommandSequence, JointCommandSequence]:
        """The five-bar's sequence with the claw folded off the belt (CLAW_FOLD_WHY), as two phases. The head, up to the stock J2 re-hold
        and then: W1's park touch (J2 held, the crank limp); J2's own seek with W1 held on that fold. The rest, run only once the folded
        seek carried J2 (``_claw_lifted``): J2 backs off CLAW_BACKOFF_DEG; W1 parks back 135 deg with J2 held; J2 re-held until still;
        then the stock 'J2 seeks (C1 unpowered)' with the wrist braked, and everything after it as the stock routine has it."""
        steps = list(sequence.steps)
        names = [st.name for st in steps]
        at = names.index(FIVEBAR_LIMP_SEEK_STEP)
        if at == 0 or not names[at - 1].startswith("re-hold"):
            raise RuntimeError(f"the five-bar sequence has no J2 re-hold right before {FIVEBAR_LIMP_SEEK_STEP!r}")
        rehold, seek_step = steps[at - 1], steps[at]

        def swap(step, name: str, done, **joints: JointCommand) -> JointCommandStep:
            commands = tuple(joints.get(c.joint, c) for c in step.commands)
            return replace(step, name=name, commands=commands, done_when=tuple(done), timeout=STEP_TIMEOUT_S, define_position={})

        j2_seek = next(c for c in seek_step.commands if c.joint == J2)
        back = math.radians(CLAW_BACKOFF_DEG)
        fold = swap(rehold, CLAW_FOLD_STEP, [park_stall(W1, self._seek_speed, self._kp)],
                    **{W1: self._seek_cmd(W1, PARK_SEEK_SIDE, self._seek_speed)})
        # the stock seek's own command and done-when (sag_proof's sag-aware stall); a plain Stall(J2) fires while J2 still takes up its
        # gravity load and read 0 deg of travel on starts 3 / 4 / 5 / 15 (sim). Nothing is defined on this stall.
        folded = swap(seek_step, CLAW_FOLDED_LIFT_STEP, seek_step.done_when, **{W1: _hold(W1)})
        backoff = swap(seek_step, CLAW_BACKOFF_STEP, [Elapsed(duration=back / float(j2_seek.speed) + 1.0)],
                       **{W1: _hold(W1), J2: replace(j2_seek, distance=-back)})
        untuck = swap(rehold, CLAW_UNTUCK_STEP, _reached(W1, WRIST_HOLD_CAP_NM),
                      **{W1: _by(W1, -PARK_SEEK_SIDE * PARK_BACK_RAD, WRIST_HOLD_CAP_NM, PARK_BACK_SPEED)})
        settle = replace(rehold, name=rehold.name.replace("before:", "after the untuck, before:"))
        head = replace(sequence, steps=tuple(steps[:at] + [fold, folded]), name=sequence.name + " - the claw folded off the belt")
        return head, replace(sequence, steps=tuple([backoff, untuck, settle] + steps[at:]))

    def _clear_belt(self, sequence: JointCommandSequence) -> JointCommandSequence:
        """The five-bar's sequence with the belt-clearing moves (BELT_CLEAR_WHY) right before the stock J2 re-hold, built on that
        re-hold's commands (J1 held, J2 held, C1 limp, the wrist and the claw braked), and C1 held through the re-hold that follows so
        the lifted L2 is set down only by the stock limp-crank seek."""
        steps = list(sequence.steps)
        names = [st.name for st in steps]
        at = names.index(FIVEBAR_LIMP_SEEK_STEP)
        if at == 0 or not names[at - 1].startswith("re-hold"):
            raise RuntimeError(f"the five-bar sequence has no J2 re-hold right before {FIVEBAR_LIMP_SEEK_STEP!r}")
        rehold = steps[at - 1]

        def step(name: str, duration: float, done=(), **joints: JointCommand) -> JointCommandStep:
            commands = tuple(joints.get(c.joint, c) for c in rehold.commands)
            return replace(rehold, name=name, commands=commands, done_when=(*done, Elapsed(duration=duration)), timeout=duration + 2.0,
                           define_position={})

        def lift_stall(joint: str, cap: float, speed_deg_s: float) -> Stall:
            # BELT_CLEAR_LIFT_STALL_WHY: half the PD's sag under its cap behind and slower than its own pace, the belt holds or drags it
            lead = BELT_CLEAR_LIFT_STALL_SAG_FRACTION * cap / five.BOARD_KP_NM_PER_RAD[joint]
            return Stall(joint=joint, lead=lead, speed=math.radians(speed_deg_s), dwell=0.05)

        tilt = math.radians(BELT_CLEAR_TILT_DEG)
        tilt_speed = math.radians(BELT_CLEAR_TILT_DEG_S)
        stall = Stall(joint=J1, lead=math.radians(BELT_CLEAR_TILT_STALL_LEAD_DEG), speed=math.radians(BELT_CLEAR_TILT_STALL_DEG_S), dwell=0.05)
        tilt_for = tilt / tilt_speed + BELT_CLEAR_SETTLE_S
        j1 = JointCommand.move_by(J1, self.j1_stop_side * tilt, speed=tilt_speed, max_effort=J1_HOLD_CAP_NM)
        # WHY C1 held in the second tilt (twin, the first full bench): limp there, a crank the lift had raised dropped L2 while the plane
        # tilted and yanked the held J2 past its runaway stop (89-119 deg/s on starts 12, 13, 30, 31, 81)
        j2_lift, c1_lift = math.radians(BELT_CLEAR_LIFT_J2_DEG), math.radians(BELT_CLEAR_LIFT_C1_DEG)
        lift_for = max(BELT_CLEAR_LIFT_J2_DEG / BELT_CLEAR_LIFT_J2_DEG_S, BELT_CLEAR_LIFT_C1_DEG / BELT_CLEAR_LIFT_C1_DEG_S) + BELT_CLEAR_SETTLE_S
        clear = [
            step(BELT_CLEAR_TILT_STEP, tilt_for, (stall,), **{J1: j1}),
            step(BELT_CLEAR_LIFT_STEP, lift_for, (lift_stall(J2, BELT_CLEAR_LIFT_J2_CAP_NM, BELT_CLEAR_LIFT_J2_DEG_S),
                                            lift_stall(C1, BELT_CLEAR_LIFT_C1_CAP_NM, BELT_CLEAR_LIFT_C1_DEG_S)),
                 **{J2: JointCommand.move_by(J2, -j2_lift, speed=math.radians(BELT_CLEAR_LIFT_J2_DEG_S), max_effort=BELT_CLEAR_LIFT_J2_CAP_NM),
                    C1: JointCommand.move_by(C1, -c1_lift, speed=math.radians(BELT_CLEAR_LIFT_C1_DEG_S), max_effort=BELT_CLEAR_LIFT_C1_CAP_NM)}),
            step(BELT_CLEAR_TILT_AGAIN_STEP, tilt_for, (stall,), **{J1: j1, C1: JointCommand.hold(C1, max_effort=BELT_CLEAR_LIFT_C1_CAP_NM)}),
        ]
        held = replace(rehold, commands=tuple(JointCommand.hold(C1, max_effort=BELT_CLEAR_LIFT_C1_CAP_NM) if c.joint == C1 else c
                                              for c in rehold.commands))
        return replace(sequence, steps=tuple(steps[:at - 1] + clear + [held] + steps[at:]))

    def _fivebar_witness(self, prior: ArmPrior, phase: Phase) -> bool:
        """The crank's travel from its limp rest to its stall against the stops' (FIVEBAR_WITNESS_TOL_DEG's WHY); a note either way."""
        ends = five.step_ends(project(phase, FIVEBAR))
        if FIVEBAR_LIMP_SEEK_STEP not in ends or FIVEBAR_C1_SEEK_STEP not in ends:
            self.notes["fivebar_witness"] = {"applies": False, "why": "no limp-crank J2 seek in this five-bar procedure"}
            return True
        error = fivebar_witness_error_deg(ends[FIVEBAR_LIMP_SEEK_STEP].raw[C1], ends[FIVEBAR_C1_SEEK_STEP].raw[C1], self.comp)
        self.notes["fivebar_witness"] = {"applies": True, "crank_travel_minus_stops_deg": round(error, 3),
                                         "tolerance_deg": FIVEBAR_WITNESS_TOL_DEG}
        if abs(error) > FIVEBAR_WITNESS_TOL_DEG:
            self.notes["fivebar_witness_refused"] = round(error, 3)
            return False
        return True

    def _phase1(self, prior: ArmPrior, fivebar_holds: dict | None = None, fivebar_target: dict | None = None) -> JointCommandSequence:
        self.evidence_plan = []
        holds = {**fivebar_holds, **{j: _hold(j) for j in (*WRIST, CLAW)}}
        side = {j: int(prior.seek_side[j]) for j in (*WRIST, CLAW)}
        steps = [full_step("phase 1: everything holds", [], [Elapsed(duration=0.3)], holds=holds, timeout=1.0)]
        if self.home_j1:
            j1_steps, holds = self._j1_home(prior, fivebar_target or ready_cad(), holds)
            steps += j1_steps
        claw_stop = prior.stops.q_rad(CLAW, side[CLAW])
        # the claw first (PEP 0047, 3): its zero is the closed fingers; seek side and stop from the prior (Zach re-mounts it reversed)
        steps.append(full_step("claw closes", [_seek(CLAW, side[CLAW], CLAW_CAP_NM)], [_stall(CLAW, CLAW_CAP_NM)], holds=holds,
                               define={CLAW: claw_stop}))
        self.evidence_plan.append(("claw closes", CLAW, side[CLAW], "define"))
        claw_rest = claw_stop - side[CLAW] * math.radians(5.0)
        steps.append(full_step("claw eases off", [_to(CLAW, claw_rest, CLAW_HOLD_CAP_NM, CLAW_SEEK_SPEED)], _reached(CLAW, CLAW_HOLD_CAP_NM),
                               holds=holds))
        holds = {**holds, CLAW: _to(CLAW, claw_rest, CLAW_HOLD_CAP_NM, CLAW_SEEK_SPEED)}
        plan = [(W1, True), (W2, True), (W3, True)] if self.order == "zach_v1" else [(W1, False), (W2, True), (W1, True), (W3, True)]
        for joint, defines in plan:
            role = ROLE[joint]
            if not defines:
                # park_first's parking touch (PEP 0047, 4): never a reference; it ends on the stop or on the forearm, 135 deg back is clear
                steps.append(full_step(f"{role} park touch", [self._seek_cmd(joint, PARK_SEEK_SIDE, self._seek_speed)],
                                       [park_stall(joint, self._seek_speed, self._kp)], holds=holds))
                # WHY the claw goes limp (braked) for the park back (homing-claw-down, 2026-12-07): a park touch on L2 with the moving
                # finger pries the 0.3 N.m claw ~7 deg open (park_stall's WHY); backing W1 off with the claw held at its eased-off angle
                # let its board snap it shut at its cap, 166 deg/s (ceiling 86) - re-capturing it where it is did the same, the board's
                # ramp still on its old setpoint. Braked, the unloaded finger settles on the brake's drag; the next step walks the claw
                # back to its rest at CLAW_SEEK_SPEED from wherever it is.
                recaptured = [_recapture(j) for j in WRIST if j != joint] + [JointCommand.limp(CLAW)]
                if self._fast:
                    # WHY two parts: the slow start is what unloads the contact (PARK_BACK_SPEED's WHY); the other 130 deg need not crawl
                    unload = math.radians(PARK_UNLOAD_DEG)
                    steps.append(full_step(f"{role} unloads its park", [_by(joint, -PARK_SEEK_SIDE * unload, WRIST_HOLD_CAP_NM, PARK_BACK_SPEED),
                                                                       *recaptured], _reached(joint, WRIST_HOLD_CAP_NM), holds=holds))
                    steps.append(full_step(f"{role} parks back 135 deg", [_by(joint, -PARK_SEEK_SIDE * (PARK_BACK_RAD - unload),
                                                                            WRIST_HOLD_CAP_NM, self._move_speed), JointCommand.limp(CLAW)],
                                           _reached(joint, WRIST_HOLD_CAP_NM), holds=holds))
                else:
                    steps.append(full_step(f"{role} parks back 135 deg", [_by(joint, -PARK_SEEK_SIDE * PARK_BACK_RAD, WRIST_HOLD_CAP_NM,
                                                                            PARK_BACK_SPEED), *recaptured],
                                           _reached(joint, WRIST_HOLD_CAP_NM), holds=holds))
                holds = {**holds, joint: _hold(joint)}
                # the claw, braked through the park back, walks back to its rest on its own (one joint at a time)
                steps.append(full_step("claw back to its rest", [_to(CLAW, claw_rest, CLAW_HOLD_CAP_NM, CLAW_SEEK_SPEED)],
                                       _reached(CLAW, CLAW_HOLD_CAP_NM), holds=holds))
                continue
            steps += self._wrist_touch(prior, joint, side[joint], holds)
            steps.append(full_step(f"{role} to 0", [_to(joint, 0.0, WRIST_HOLD_CAP_NM, self._move_speed)], _reached(joint, WRIST_HOLD_CAP_NM),
                                   holds=holds))
            holds = {**holds, joint: _to(joint, 0.0, WRIST_HOLD_CAP_NM)}
        if self.end == "td4":
            # the routine ends where the full arm waits: READY with the claw plumb (W2 +90 first: |W2| <= 95 is the CAD's proof)
            w1, w2, w3 = (math.radians(v) for v in READY_TD4_WRIST_DEG)
            steps.append(full_step("W2 to TD4", [_to(W2, w2, WRIST_HOLD_CAP_NM, self._move_speed)], _reached(W2, WRIST_HOLD_CAP_NM),
                                   holds=holds))
            holds = {**holds, W2: _to(W2, w2, WRIST_HOLD_CAP_NM)}
            steps.append(full_step("W1 to TD4", [_to(W1, w1, WRIST_HOLD_CAP_NM, self._move_speed)], _reached(W1, WRIST_HOLD_CAP_NM),
                                   holds=holds))
            if abs(w3) > 0.0:
                steps.append(full_step("W3 to TD4", [_to(W3, w3, WRIST_HOLD_CAP_NM)], _reached(W3, WRIST_HOLD_CAP_NM),
                                       holds={**holds, W1: _to(W1, w1, WRIST_HOLD_CAP_NM)}))
        self.notes["phase1_parked"] = self.order == "park_first"
        return JointCommandSequence(joint_names=JOINTS, steps=tuple(steps), name=f"claw + wrist ({self.name})")

    def _j1_home(self, prior: ArmPrior, target: dict, holds: dict) -> tuple[list, dict]:
        """J1 to its stop and back (module constants' WHY): one capped seek toward stops.json's side -1 from wherever J1 hangs, done on
        the effort stall and defining J1 there, then a move to READY's J1 - J1 on its gravity feed-forward, J2 / C1 held at ``target`` on
        their comp at that tilt. Returns the steps and the holds the rest of the phase keeps (J1 at READY's angle)."""
        stop = prior.stops.q_rad(J1, self.j1_stop_side)

        def at(j1_rad: float, j1: JointCommand) -> dict:
            five = fivebar_hold_at(target, self.comp, self.ff_scale, j1_rad=j1_rad)
            return {**holds, J2: five[J2], C1: five[C1], J1: j1}

        middle = 0.5 * (J1_READY_RAD + stop)
        # WHY j1_home's builders: the rack entry point (j1_rack) sends these same commands and done-whens (tests pin the bytes equal)
        seek = seek_command(self.j1_seek_cap_nm, j1_gravity_nm(middle), side=self.j1_stop_side)
        stall = (effort_stall() if self.j1_stall_rule == "effort"
                 else Stall(joint=J1, lead=stall_lead(J1, self.j1_seek_cap_nm, J1_KP_NM_PER_RAD)))
        steps = [full_step("J1 seeks its stop", [seek], [stall], holds=at(middle, seek), define={J1: stop})]
        self.evidence_plan.append(("J1 seeks its stop", J1, self.j1_stop_side, "define"))
        back = back_command(j1_gravity_nm(middle))
        steps.append(full_step("J1 back to READY's angle", [back], _reached_j1(), holds=at(middle, back)))
        held = back_command(j1_gravity_nm(J1_READY_RAD))
        return steps, at(J1_READY_RAD, held)

    def _seek_cmd(self, joint: str, side: int, speed: float, cap: float = WRIST_CAP_NM) -> JointCommand:
        return JointCommand.move_by(joint, side * wrist_seek_distance(self._kp), speed=speed, max_effort=cap)

    def _wrist_touch(self, prior: ArmPrior, joint: str, side: int, holds: dict) -> list:
        role = ROLE[joint]
        near = prior.stops.q_rad(joint, side)
        if self.touch == "single":
            self.evidence_plan.append((f"{role} seeks", joint, side, "define"))
            # WHY V1's W1 seek ends on park_stall too (homing-claw-down, 2026-12-07): it is the step routine_check.FALLBACK branches on, so
            # it must command exactly what park_first's park touch does (test_v1_and_park_first_move_identically_until_w1s_first_stall).
            # On a true stop both rules fire on the same pressed reading (the joint is stopped); on the pried-claw contact V1 now stalls
            # where the finger meets L2 - the rotor-phase witness the rack branches on refuses that stall - instead of springing off it.
            stall = park_stall(joint, self._seek_speed, self._kp) if self.order == "zach_v1" and joint == W1 else _stall(joint, WRIST_CAP_NM, self._kp)
            return [full_step(f"{role} seeks", [self._seek_cmd(joint, side, self._seek_speed)], [stall],
                              holds=holds, define={joint: near})]
        if self.touch == "multi":
            back = math.radians(self.backoff_deg)
            steps = [full_step(f"{role} locates", [self._seek_cmd(joint, side, self._seek_speed)], [_stall(joint, WRIST_CAP_NM, self._kp)],
                               holds=holds)]
            self.evidence_plan.append((f"{role} locates", joint, side, "locate"))
            for k in range(1, self.touches):
                steps.append(full_step(f"{role} backs off {k}", [_by(joint, -side * back, WRIST_HOLD_CAP_NM, self._move_speed)],
                                       _reached(joint, WRIST_HOLD_CAP_NM), holds=holds))
                last = k == self.touches - 1
                # WHY the seek's own long travel at the slow speed: a re-touch that runs out of setpoint before its stall builds is a
                # timeout, not a home (fullarm_procedures.wrist_seek_distance's WHY)
                steps.append(full_step(f"{role} re-touch {k}", [self._seek_cmd(joint, side, math.radians(self.slow_speed_deg_s))],
                                       [_stall(joint, WRIST_CAP_NM, self._kp)], holds=holds, define={joint: near} if last else None))
                self.evidence_plan.append((f"{role} re-touch {k}", joint, side, "define"))
            return steps
        # press_reverse: both stops at half and full cap (fullarm_procedures.FullArmHome._touch's identify branch)
        far = prior.stops.q_rad(joint, -side)
        ease = math.radians(3.0)
        steps = []
        for tag, s in (("near", side), ("far", -side)):
            if tag == "far":
                steps.append(full_step(f"{role} walks across", [_to(joint, far + side * ease, WRIST_HOLD_CAP_NM, self._move_speed)],
                                       _reached(joint, WRIST_HOLD_CAP_NM), holds=holds))
            steps += [full_step(f"{role} {tag} seek", [self._seek_cmd(joint, s, self._seek_speed, 0.5 * WRIST_CAP_NM)],
                                [_stall(joint, 0.5 * WRIST_CAP_NM, self._kp)], holds=holds),
                      full_step(f"{role} {tag} press half", [self._seek_cmd(joint, s, self._seek_speed, 0.5 * WRIST_CAP_NM)],
                                [Elapsed(duration=0.8)], holds=holds),
                      full_step(f"{role} {tag} press full", [self._seek_cmd(joint, s, self._seek_speed)], [Elapsed(duration=0.8)],
                                holds=holds, define={joint: near} if tag == "near" else None)]
            self.evidence_plan += [(f"{role} {tag} press half", joint, s, "press"), (f"{role} {tag} press full", joint, s, "press")]
        return steps

    # -- observe ---------------------------------------------------------------------------------------------------------------------

    def observe(self, prior: ArmPrior, phases: Sequence[Phase]) -> HomingResult:
        if self.wrist_only:
            raise NotImplementedError("FullArmRoutine runs both phases (the wrist-only replay is FullArmHome's)")
        if "claw_fold_refused" in self.notes:
            raise HomingRefused(f"claw fold: J2's folded seek carried the arm {self.notes['claw_fold_refused']:+.1f} deg (under "
                                f"{CLAW_LIFT_MIN_DEG:g}) - the claw is caught on the belt; held there, nothing defined, W1 not driven back over it")
        if "belt_still_jammed" in self.notes:
            raise HomingRefused(f"belt clear: after the clearing moves J2's probe still carried the arm {self.notes['belt_still_jammed']:+.1f} deg "
                                f"(under {BELT_JAM_TRAVEL_DEG:g}) - the belt holds it; held there, nothing defined")
        if "fivebar_witness_refused" in self.notes:
            raise HomingRefused(f"five-bar witness: the crank travelled {self.notes['fivebar_witness_refused']:+.1f} deg off what its stops give "
                                f"from its limp rest to its stall (tolerance {FIVEBAR_WITNESS_TOL_DEG:g}) - a stall short of the stops, "
                                "held there, not walked on")
        self.references = []
        five_prior = prior
        if not self.fivebar_table and prior.table is not None:
            kept = tuple(e for e in prior.table.entries if e.joint not in FIVEBAR)
            five_prior = replace(prior, table=BacklashTable(kept) if kept else None)
        fold = (getattr(self, "_belt_pre", 1) if self.belt_clear else 1 if self.claw_fold else 0) if not self.wrist_only else 0
        fivebar = self.fivebar.observe(five_prior, [project(phases[fold], FIVEBAR)])
        # the five-bar's stalls were read in its own phase (the second one when the claw was folded first)
        self.references = [(fold + r[0], *r[1:]) for r in self.fivebar.references]
        ends = step_readings(phases[-1])
        evidence, locates = [], {}
        for step, joint, side, use in self.evidence_plan:
            reading = ends[step]  # a KeyError is the harness's "no reading for step": the step never ended
            if use == "locate":
                locates[joint] = (side, reading.raw[joint])
                continue
            evidence.append(self._evidence(len(phases) - 1, reading, joint, side))  # the wrist phase is the last (two or three)
        self._witness(prior, evidence, locates)
        if self.touch == "multi":
            self._consistency(evidence, locates)
        if self.touch == "press_reverse":
            arm = fit(evidence, prior.stops, identify="B2", rung="mujoco")
            entries = [e for e in arm.backlash.entries if e.joint != CLAW]
            entries.append(JointBacklash(CLAW, BacklashModel("B0"), False, False, "one closed stop: no gap is observable"))
            table = BacklashTable(tuple(entries))
            self._span(prior, evidence, table)
            arm = fit(evidence, prior.stops, table=table, rung="mujoco")
        else:
            stored = prior.table if self.use_table else None
            table = BacklashTable(tuple((stored.get(j) if stored is not None and stored.get(j) is not None else
                                         JointBacklash(j, BacklashModel("B0"), source="no stored table")) for j in (*WRIST, CLAW)))
            arm = fit(evidence, prior.stops, table=table, rung="mujoco")
            table = BacklashTable(tuple(JointBacklash(e.joint, e.model, False, False, e.source) for e in table.entries))
        spread = {ROLE[z.joint]: round(math.degrees(z.spread_rad), 4) for z in arm.zeros if z.n_evidence > 1}
        if spread:
            self.notes["touch_spread_deg"] = spread
        zeros = tuple(fivebar.zeros) + tuple(arm.zeros)
        backlash = BacklashTable(tuple(e for e in fivebar.backlash.entries if e.joint in FIVEBAR) + tuple(table.entries))
        return HomingResult(zeros, backlash, prior.stops, tuple(fivebar.evidence) + tuple(evidence), "mujoco")

    def _witness(self, prior: ArmPrior, evidence: list, locates: dict) -> None:
        readings = [(s.joint, s.side, s.motor_raw_rad) for s in evidence] + [(j, side, raw) for j, (side, raw) in locates.items()]
        witness = {}
        for joint, side, raw in readings:
            error = witness_error(prior, joint, side, raw)
            if error is not None:
                witness.setdefault(ROLE[joint], []).append(round(math.degrees(error), 3))
        self.notes["witness_deg"] = witness
        if self.witness:
            bad = {role: errors for role, errors in witness.items() if any(abs(e) > self.witness_tol_deg for e in errors)}
            if bad:
                self.notes["witness_refused"] = bad
                raise HomingRefused(f"rotor-phase witness: {bad} deg off the stop's phase (tolerance {self.witness_tol_deg:.1f})")

    def _consistency(self, evidence: list, locates: dict) -> None:
        bad = {}
        for joint, (side, locate) in locates.items():
            touches = [s.motor_raw_rad for s in evidence if s.joint == joint]
            spread = math.degrees(max(touches) - min(touches)) if len(touches) > 1 else 0.0
            off = math.degrees(locate - sum(touches) / len(touches))
            if spread > self.consistency_tol_deg or abs(off) > self.locate_tol_deg:
                bad[ROLE[joint]] = {"retouch_spread_deg": round(spread, 3), "locate_minus_retouch_deg": round(off, 3)}
            self.notes.setdefault("locate_minus_retouch_deg", {})[ROLE[joint]] = round(off, 4)
        if bad:
            self.notes["consistency_refused"] = bad
            raise HomingRefused(f"touch consistency: {bad}")

    def _span(self, prior: ArmPrior, evidence: list, table: BacklashTable) -> None:
        """press_reverse's span witness: the two stops' compliance-free levels must be the CAD's span apart plus a plausible gap."""
        out, bad = {}, {}
        for joint in WRIST:
            entry = table.get(joint)
            compliance = entry.model.compliance_rad_per_nm if entry is not None else 0.0
            levels = {}
            for side in (-1, +1):
                items = [s for s in evidence if s.joint == joint and s.side == side]
                if items:
                    levels[side] = sum(s.motor_raw_rad - side * compliance * s.torque_nm for s in items) / len(items)
            if len(levels) < 2:
                continue
            gap = math.degrees(levels[+1] - levels[-1] - prior.stops.span_rad(joint))
            out[ROLE[joint]] = round(gap, 4)
            if not -self.span_tol_deg <= gap <= GAP_MAX_DEG + self.span_tol_deg:
                bad[ROLE[joint]] = round(gap, 3)
        self.notes["span_error_deg"] = out
        if bad:
            raise HomingRefused(f"span witness: measured stop span minus CAD {bad} deg (a gap is 0-{GAP_MAX_DEG:g})")


# ------------------------------------------------------------------------------------------------------------------------ the rows

# The ruler's rows (routine_ruler docstring). WHY each, in one line:
ROWS = {
    # Zach's V1 wrist order as wrist_home_v1 runs it (W1 +1, W2 -1, W3 +1; no witness), homed at READY - where the rack has to do it
    "zach_v1 @ READY": {"order": "zach_v1", "witness": False, "touch": "single"},
    # PEP 0047 as landed: park_first + witness, the wrist homed at the five-bar's home (the gravity bowl) - through the belt with the claw on
    "PEP 0047 (wrist at the five-bar's home)": {"class": "FullArmHome", "order": "park_first"},
    "park_first+witness @ READY": {"order": "park_first", "touch": "single"},
    # speed alone: every wrist seek and move at 60 deg/s, one touch - what going fast costs without a slow re-touch
    "fast single @ READY": {"order": "park_first", "touch": "single", "seek_speed_deg_s": MULTI_LOCATE_DEG_S,
                            "move_speed_deg_s": FAST_MOVE_DEG_S},
    # Zach's 3D-printer homing: the fast row's locate, back off, slow re-touch(es); the zero is the slow touches'
    "multi x2 (3D-printer) @ READY": {"order": "park_first", "touch": "multi", "touches": 2, "seek_speed_deg_s": MULTI_LOCATE_DEG_S,
                                      "move_speed_deg_s": FAST_MOVE_DEG_S},
    "multi x3 (3D-printer) @ READY": {"order": "park_first", "touch": "multi", "touches": 3, "seek_speed_deg_s": MULTI_LOCATE_DEG_S,
                                      "move_speed_deg_s": FAST_MOVE_DEG_S},
    "press_reverse (backlash every home) @ READY": {"order": "park_first", "touch": "press_reverse"},
    # option B: one touch, the wrist's gaps and compliance from a stored identify_backlash table (``needs_table``)
    "park_first+witness+table @ READY": {"order": "park_first", "touch": "single", "needs_table": True},
    # added after READY's nominal map (ruler amendment 2): V1's order with the stored table - V1 covered the most of READY, and the table
    # is what a single touch needs on a geared joint
    "zach_v1+table @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "needs_table": True},
    # added for Zach's J1 (ruler amendment 5): the recommended routine's two paths with J1 homed at READY before the claw and the wrist
    "zach_v1+J1 @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "home_j1": True, "fivebar_witness": True, "belt_clear": True},
    # the stock row (robot_skills' power-on). The four J1 rows read the five-bar's stall witness before its walk to READY
    # (FIVEBAR_WITNESS_TOL_DEG's WHY): one five-bar phase for all four, so V1 and park_first still command the same until W1's first stall
    "park_first+witness+J1 @ READY": {"order": "park_first", "touch": "single", "home_j1": True, "fivebar_witness": True, "belt_clear": True},
    "zach_v1+table+J1 @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "needs_table": True, "home_j1": True, "fivebar_witness": True, "belt_clear": True},
    "park_first+witness+table+J1 @ READY": {"order": "park_first", "touch": "single", "needs_table": True, "home_j1": True, "fivebar_witness": True, "belt_clear": True},
    # the adversarial J1 seeds (the dispatcher, 2026-11-14: "an FF-off or low-cap seed must refuse or flag, never record a stop"): the rack's
    # 22:54 gravity stall rebuilt - J1's feed-forward off, its cap under its load at the stop plus friction (5.5 < 5.2 + 0.74), or both - and
    # the same with the lead rule, which must record the gravity stall (the check that the seed bites: a silent wrong)
    "zach_v1+J1 FF off @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "home_j1": True, "plant": {"j1_ff": False}},
    "zach_v1+J1 cap 5.5 @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "home_j1": True, "j1_seek_cap_nm": 5.5},
    "zach_v1+J1 FF off, cap 5.5 @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "home_j1": True,
                                           "j1_seek_cap_nm": 5.5, "plant": {"j1_ff": False}},
    "zach_v1+J1 FF off, cap 5.5, lead rule @ READY": {"order": "zach_v1", "witness": False, "touch": "single", "home_j1": True,
                                                      "j1_seek_cap_nm": 5.5, "j1_stall_rule": "lead", "plant": {"j1_ff": False}},
}
J1_ADVERSARIAL_ROWS = ("zach_v1+J1 FF off @ READY", "zach_v1+J1 cap 5.5 @ READY", "zach_v1+J1 FF off, cap 5.5 @ READY",
                       "zach_v1+J1 FF off, cap 5.5, lead rule @ READY")


def row_plant(name: str) -> dict:
    """The plant a row needs: the rack's J1 for a row that homes J1 (fullarm_plant's j1_rack), plus the row's own knobs."""
    spec = ROWS.get(name.split(" · ")[0]) or EXPERIMENTAL_ROWS.get(name) or {}
    return {**({"j1_rack": True} if spec.get("home_j1") else {}), **spec.get("plant", {})}


# ------------------------------------------------------------------------------------------------------------------------ on the rack


def rotor_phase_from_homed(path) -> dict:
    """Each wrist / claw board's sub-turn phase (deg) from a bam-homed/1 file (the rack's full_arm/homed/latest.json): the witness's
    calibration. A board boots reading ``wrap(q + phase)`` and the file's ``zero_board_rad`` is its reading at joint 0, so the phase is
    that reading wrapped to one rotor turn - valid across power cycles while the gear train and the encoder calibration stay as they were.

    Take it only from a home you trust (camera-checked): a zero assigned on an obstacle calibrates the witness to that obstacle. The rack's
    trusted one (the Sim to Real Agent, 2026-11-13: Zach from video, the ArUco CAD check within 0.5 deg at W3 -90 / +120 / +150) is
    homed_2026-11-13T182448Z.json (11:24): W3's + stop at +2.78 deg mod 36. 10:24's W3 stall (+11.02 mod 36) stalled early.

    WHY no expected-travel check anywhere in this routine (Zach, 2026-11-13: "you don't actually know how far it should move before
    seeking"): a seek that ends short because the joint started near its stop is a valid home; only the rotor phase (and press_reverse's
    stop-to-stop span) can refuse a stall."""
    import json  # noqa: PLC0415

    from .fullarm_plant import TURN_RAD, wrap_turn  # noqa: PLC0415

    document = json.loads(Path(path).read_text())
    if document.get("schema") != "bam-homed/1":
        raise ValueError(f"{path} is not a bam-homed/1 file")
    out = {}
    for joint, entry in document["joints"].items():
        if joint not in TURN_RAD or not entry.get("homed"):
            continue
        if int(entry.get("sign", 1)) != 1:
            raise ValueError(f"{joint}: sign {entry.get('sign')} - the phase is derived for sign +1 boards only")
        out[joint] = math.degrees(wrap_turn(float(entry["zero_board_rad"]), TURN_RAD[joint]))
    return out


def rack_phase_spread(paths) -> dict:
    """Role -> {"phases_deg", "spread_deg", "files"}: each homed joint's seek-stop reading (``stops_board_rad[0]``) mod one rotor turn, over
    the rack's bam-homed/1 files - how tightly the real stall repeats its phase across homes and power cycles, i.e. what the rotor-phase
    witness's tolerance has to fit inside. The spread is taken around the first file's phase, so readings either side of the turn's wrap
    stay close. WHY (2026-11-13): RACK_WITNESS_TOL_DEG 0.5 rests on the twin's stalls (~0.003 deg); this is its check against the real ones."""
    import json  # noqa: PLC0415

    from .fullarm_plant import ROLE, TURN_RAD  # noqa: PLC0415

    out: dict = {}
    for path in paths:
        document = json.loads(Path(path).read_text())
        for joint, entry in (document.get("joints") or {}).items():
            stops = entry.get("stops_board_rad") or []
            if not entry.get("homed") or not stops or joint not in ROLE or joint not in TURN_RAD:
                continue
            turn = math.degrees(TURN_RAD[joint])
            row = out.setdefault(ROLE[joint], {"turn_deg": turn, "phases_deg": [], "files": []})
            row["phases_deg"].append(math.degrees(float(stops[0])) % turn)
            row["files"].append(Path(path).name)
    for row in out.values():
        turn, first = row["turn_deg"], row["phases_deg"][0]
        offsets = [((phase - first + turn / 2.0) % turn) - turn / 2.0 for phase in row["phases_deg"]]
        row["spread_deg"] = max(offsets) - min(offsets)
    return out


# Phase-0 variants tried on the grid's five-bar trips (routine_check's probe, not the ruler's rows): J2's first seek slower, and C1 seeking
# beside J2 (c1_seek) so the crank is never limp while L1 lifts the arm off the belt
EXPERIMENTAL_ROWS = {
    "park_first+witness @ READY, J2 first seek 0.025": {"order": "park_first", "touch": "single", "j2_first_seek_rev_s": 0.025},
    "park_first+witness @ READY, C1 seeks beside J2": {"order": "park_first", "touch": "single",
                                                       "fivebar_name": "single_touch_c1seek_ready+gff"},
    "park_first+witness @ READY, C1 beside J2, 0.025": {"order": "park_first", "touch": "single",
                                                        "fivebar_name": "single_touch_c1seek_ready+gff", "j2_first_seek_rev_s": 0.025},
    # homing-claw-down (2026-12-07), NOT the stock row: the stock row with the claw folded off the belt first (CLAW_FOLD_WHY). On the
    # lane's 100 seeded starts it homed 13 of the stock row's 17 failures but its W1 sweeps over the belt sprang W1 past its 86 deg/s
    # ceiling on 12 of the first 40 starts (5 of them starts the stock row homes cleanly) and lost start 13 - kept to reproduce that
    "park_first+witness+J1 @ READY, claw folded": {"order": "park_first", "touch": "single", "home_j1": True, "fivebar_witness": True,
                                                   "claw_fold": True},
}


def make_row(name: str, **overrides):
    """The procedure for row ``name`` (``ROWS``, or ``EXPERIMENTAL_ROWS``), ``overrides`` replacing its spec (tuning)."""
    spec = {**(ROWS.get(name) or EXPERIMENTAL_ROWS[name]), **overrides}
    spec.pop("needs_table", None)
    spec.pop("plant", None)
    cls = spec.pop("class", "FullArmRoutine")
    if cls == "FullArmHome":
        return FullArmHome(name=name, **spec)
    return FullArmRoutine(name=name, **spec)


# ------------------------------------------------------------------------------------------------------------------------ the rack's plan

RACK_HOMED_TRUSTED = _paths.RIG_DATA / "full_arm" / "homed" / "homed_2026-11-13T182448Z.json"  # the ArUco-checked 11:24 home
RACK_WITNESS_TOL_DEG = 0.5


def rack_plan(row: str, homed: Path = RACK_HOMED_TRUSTED, *, witness_tol_deg: float = RACK_WITNESS_TOL_DEG) -> dict:
    """What the Sim to Real Agent runs on the rack for ``row``, as JSON: phase 1's robot_msgs JointCommandSequence (the claw and the wrist at
    READY; phase 0, the five-bar, is the rack's own staged home), the witness's calibration and tolerance, and which step's stall defines
    which joint. Every angle in the sequence is SI (rad), in the URDF joint frame.

    The witness is checked ONLINE: after each step that defines a joint, read that joint's power-up reading at the step's end and refuse
    (hold everything, end the run) when ``witness_error`` is past the tolerance - before the zero moves anything."""
    from .fullarm_plant import ROLE, arm_prior  # noqa: PLC0415

    procedure = make_row(row)
    procedure.witness, procedure.witness_tol_deg = True, witness_tol_deg  # the rack always runs the witness, whichever order
    phases = rotor_phase_from_homed(homed)
    prior = arm_prior(rotor_phase_deg=phases)
    sequence = procedure.plan(prior, [None])
    stops = {ROLE[j]: {"upper_deg": math.degrees(prior.stops.q_rad(j, +1)), "lower_deg": math.degrees(prior.stops.q_rad(j, -1)),
                       "seek_side": int(prior.seek_side[j])} for j in (*WRIST, CLAW)}
    j1 = {}
    if getattr(procedure, "home_j1", False):
        stops["J1"] = {"upper_deg": math.degrees(prior.stops.q_rad(J1, +1)), "lower_deg": math.degrees(prior.stops.q_rad(J1, -1)),
                       "seek_side": J1_STOP_SIDE}
        j1 = {"j1": {
            "order": "after the five-bar's home at READY, before the claw: one seek to the -89.972 deg stop, then back to READY's J1 (-12.7 deg)",
            "side": "-1, the stop the rack homed J1 on (2026-11-14 05:41Z / 05:56Z: board -1.31529 / -1.31654, 0.07 deg apart; zero_board 0.25439, "
                    "sign +1, the hand-eye's -11.0 deg agreeing); it swings the lower end away from the D435",
            "seek": {"speed_rev_s": J1_SEEK_SPEED / TAU, "travel_deg": math.degrees(J1_SEEK_TRAVEL_RAD), "cap_nm": procedure.j1_seek_cap_nm,
                     "stall_rule": f"EffortStall: J1 slower than 0.01 rad/s for 0.2 s while its measured effort pushes the way it seeks past "
                                   f"{J1_STALL_EFFORT_NM} N.m - then ease off at once (the next step moves it back)",
                     "why": f"a plain cap or lead stall reads gravity as the stop (22:54: board -1.282, 2 deg short, 7 N.m, no feed-forward); "
                            f"the load peaks at the stop at {J1_GRAVITY_WORST_NM} N.m (j1_gravity_nm), friction <= {J1_FRICTION_MAX_NM}: "
                            f"{J1_STALL_EFFORT_NM} - {J1_GRAVITY_WORST_NM} - {J1_FRICTION_MAX_NM} = "
                            f"{J1_STALL_EFFORT_NM - J1_GRAVITY_WORST_NM - J1_FRICTION_MAX_NM:.2f} N.m of margin; a cap or FF fault times out"},
            "joint_cap_nm": J1_JOINT_CAP_NM, "joint_cap_source": "torque_caps: JMC 60ASM400 3.8 N.m peak x 10 through AD60-G10-D14 (18 N.m)",
            "gains": "bam_rack_twin.hardware.j1_gains: kp x14 / kd x16.8, PD + j1_gravity_nm feed-forward every tick, no integrator - not ours",
            "ready_deg": math.degrees(J1_READY_RAD), "envelope_max_deg": math.degrees(J1_ENVELOPE_MAX_RAD),
            "ready_why": "J1 = 0 is blocked at READY (contact at homed -7 deg, full_arm/obstacles/j1_contact_20261114T0711Z.json)",
            "one_process": "phase 0's READY hold and this phase run in ONE process, J1's feed-forward on from the first tick: hand-offs "
                           "between processes sagged J1 15-30 deg before its feed-forward was on",
            "zero_write": "J1's new zero goes through bam_rack_twin.hardware.zero_writer shift --joint J1 (it moves zero_board_rad on every map "
                          "and backs latest.json up) - never a write of latest.json by hand",
            "witness": {"reference": "the 05:41Z / 05:56Z stalls' readings mod 36 (board -1.31529 / -1.31654)",
                        "later_homes": f"wrap36(reading - the reference stall's reading), refuse past {witness_tol_deg} deg",
                        "first_home_lesson": "the gravity-rest frame was 10.93 deg off (0.0636 -> 0.25439); only the camera (hand-eye "
                                             "-11.0 +- 0.5) could vouch for the first stall - a check against that frame would have refused it",
                        "blind_spot": "the two stops are 179.95 deg apart = 5 rotor turns within 0.05 deg: the witness cannot tell them "
                                      "apart, so a sign error or a seek the wrong way passes it - check the direction from the motion"}}}
    return {"schema": "sim2real.homing_rack_plan/1", "row": row,
            "phase": "1 (J1, then claw + wrist at READY)" if j1 else "1 (claw + wrist at READY)", **j1,
            "sequence": sequence.to_dict(), "evidence_plan": [{"step": step, "joint": joint, "role": ROLE[joint], "side": side, "use": use}
                                                              for step, joint, side, use in procedure.evidence_plan],
            "witness": {"tolerance_deg": witness_tol_deg, "rotor_phase_deg": {ROLE[j]: v for j, v in phases.items()},
                        "calibrated_from": str(homed), "turn_deg": 36.0,
                        "rule": "error = wrap36(reading - stop - phase); refuse when |error| > tolerance, checked as each defining step ends"},
            "stops": stops, "ready_craig_deg": list(READY_CRAIG_DEG), "td4_wrist_deg": list(READY_TD4_WRIST_DEG),
            "table": "apply the stored identify_backlash table (wrist B2 rows) in observe; none = B0 (zeros 0.46-0.50 deg off on a geared joint)"}


RECOMMENDED = "V1+table+J1, park_first on a W1 refusal @ READY"
RECOMMENDED_NO_J1 = "V1+table, park_first on a W1 refusal @ READY"  # the routine before Zach's J1 ask (2026-11-13 night)


def rack_plan_fallback(homed: Path = RACK_HOMED_TRUSTED, *, witness_tol_deg: float = RACK_WITNESS_TOL_DEG) -> dict:
    """The recommended routine for the rack: V1's order, and park_first's path when the witness refuses W1's first stall (routine_check's
    FALLBACK: the two share every step up to and including that seek). Both continuations, the branch rule, the witness, the stops."""
    v1 = rack_plan("zach_v1+table+J1 @ READY", homed, witness_tol_deg=witness_tol_deg)
    park = rack_plan("park_first+witness+table+J1 @ READY", homed, witness_tol_deg=witness_tol_deg)
    v1_names, park_names = [s["name"] for s in v1["sequence"]["steps"]], [s["name"] for s in park["sequence"]["steps"]]
    at = v1_names.index("W1 seeks")
    shared = v1_names[:at + 1]
    if park_names[at] != "W1 park touch" or park_names[:at] != v1_names[:at]:
        raise RuntimeError("V1's W1 seek and park_first's park touch no longer follow the same steps")
    return {**v1, "row": RECOMMENDED, "sequence_park_first": park["sequence"], "evidence_plan_park_first": park["evidence_plan"],
            "branch": {"after_step": "W1 seeks (V1) == W1 park touch (park_first): the same command and stall",
                       "rule": "witness W1's stall as that step ends: within tolerance -> carry on with V1's sequence ('W1 to 0', W2, W3, TD4); "
                               "past it -> carry on with park_first's from 'W1 parks back 135 deg' (W2, W1 again, W3, TD4) and do NOT assign "
                               "the refused stall",
                       "shared_steps": shared}}


def main(argv=None) -> int:
    import argparse  # noqa: PLC0415
    import json  # noqa: PLC0415

    parser = argparse.ArgumentParser(description="the rack's homing plan for one routine row (JSON)")
    parser.add_argument("--row", default=RECOMMENDED, help=f"a row of ROWS, or {RECOMMENDED!r} (the default: both paths and the branch)")
    parser.add_argument("--homed", type=Path, default=RACK_HOMED_TRUSTED)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    plan = rack_plan_fallback(args.homed) if args.row == RECOMMENDED else rack_plan(args.row, args.homed)
    args.out.write_text(json.dumps(plan, indent=1, default=str))
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ["CRAIG_OFFSET_DEG", "READY_CRAIG_DEG", "READY_TD4_WRIST_DEG", "ROWS", "FullArmRoutine", "SingleTouchReady", "craig_to_cad",
           "fivebar_hold_at", "make_row", "rack_plan", "rack_plan_fallback", "ready_cad", "rotor_phase_from_homed", "RECOMMENDED"]
