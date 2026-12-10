"""The full-arm homing routine's ruler (sim2real.sim.homing.routine_ruler, frozen 2026-11-13 before any routine ran) and the routine
itself (fullarm_routine). Sim only.

    systemd-run --user --scope -q -p MemoryMax=8G -p OOMPolicy=continue -- env -u VIRTUAL_ENV OPENBLAS_NUM_THREADS=1 /home/bam/sim2real/.venv/bin/python -m pytest -q /home/bam/sim2real/tests/test_homing_routine.py

The ruler tests are pure (no simulator). The episode tests need bam_ws's twin and the bam_fb_v2 bundle and skip without them.
"""

from __future__ import annotations

import json
import math
import subprocess
from collections import Counter
from pathlib import Path

import pytest

from sim2real.sim.homing import routine_ruler as ruler

BAM_RACK_TWIN_PY = Path("/home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python")


def report(**overrides) -> dict:
    """A finished, homed episode on the nominal environment; ``overrides`` replace fields."""
    base = {"procedure": "r", "environment": "nominal", "start": "s", "finished": True, "outcome": "done", "time_s": 50.0,
            "zero_error_deg": {"J1": None, "J2": 0.01, "C1": -0.02, "W1": 0.003, "W2": 0.0, "W3": -0.004, "CLAW": 0.001},
            "gap_identified_deg": {r: None for r in ("J1", "J2", "C1", "W1", "W2", "W3", "CLAW")},
            "gap_truth_deg": {r: 0.0 for r in ("J1", "J2", "C1", "W1", "W2", "W3", "CLAW")},
            "stalls": [{"joint": "revolute_11", "side": 1, "link_deg": 169.86, "cad_deg": 169.85}],
            "belt_after_liftoff_ticks": 0, "belt_start_bodies": ["hard_stop_3"], "self_contact_ticks": 0,
            "peak_speed_deg_s": {"J1": 0.0, "J2": 50.0, "W1": 40.0}, "speed_ceiling_deg_s": {"J1": 85.9, "J2": 85.9, "W1": 85.9}}
    base.update(overrides)
    return base


# ---------------------------------------------------------------------------------------------------------------- the grid


def test_the_grid_is_144_cells_over_all_seven_joints_with_every_level_equally_often():
    cells = ruler.grid_cells()
    assert len(cells) == 144
    assert len({c["name"] for c in cells}) == 144
    assert cells == ruler.grid_cells()  # deterministic
    assert Counter(c["family"] for c in cells) == {level: 36 for level in ruler.FIVEBAR_LEVELS}
    assert Counter(c["wrist_deg"][2] for c in cells) == {v: 48 for v in ruler.W3_LEVELS_DEG}
    assert Counter(c["claw_deg"] for c in cells) == {v: 48 for v in ruler.CLAW_LEVELS_DEG}
    assert Counter(c["j1_deg"] for c in cells) == {v: 72 for v in ruler.J1_LEVELS_DEG}
    # the forearm band (|W2| 150) and both W1 extremes are on the grid
    assert any(abs(c["wrist_deg"][1]) == 150.0 and abs(c["wrist_deg"][0]) == 150.0 for c in cells)


def test_no_wrist_level_is_tied_to_one_w3_claw_or_j1_level():
    cells = ruler.grid_cells()
    for axis in (0, 1):
        for value in ruler.WRIST_LEVELS_DEG:
            row = [c for c in cells if c["wrist_deg"][axis] == value]
            assert len({c["wrist_deg"][2] for c in row}) == 3
            assert len({c["claw_deg"] for c in row}) == 3
            assert len({c["j1_deg"] for c in row}) == 2


def test_the_subset_and_the_tuning_starts():
    subset = ruler.subset_cells()
    assert len(subset) == 24
    # amendment 3: every W1 and every W2 level in each pose's subset - "every 6th cell" had been W2 -150 only
    for level in ruler.FIVEBAR_LEVELS:
        mine = [c for c in subset if c["family"] == level]
        assert sorted(c["cell"]["i"] for c in mine) == list(range(6)) and sorted(c["cell"]["j"] for c in mine) == list(range(6))
    assert {c["wrist_deg"][1] for c in ruler.folded_subset_cells()} == {-150.0}
    names = {c["name"] for c in ruler.grid_cells()}
    assert not names & {c["name"] for c in ruler.tuning_cells()}


@pytest.mark.skipif(not BAM_RACK_TWIN_PY.exists(), reason="bam_rack_twin's venv is not here")
def test_the_fivebar_levels_are_what_bam_rack_twin_says_today():
    """READY is full_arm.ready_motors; PICK / LIFT / UP are tool_ik of their TCPs (the ruler's comments)."""
    script = """
import json, math
from bam_rack_twin.hardware.full_arm import ready_motors, full_arm_cell, full_arm_tool
from bam_rack_twin.hardware.fivebar_run import bench_real
from bam_fivebar.kinematics import inverse_pose, tool_ik
b = bench_real(); cell = full_arm_cell('cap', 0); tool = full_arm_tool(0)
out = {'READY': [math.degrees(v) for v in ready_motors(b, cell, tool)]}
for name, tcp in (('PICK', (0.434, 0.575)), ('LIFT', (0.434, 0.455)), ('UP', (0.30, 0.30))):
    p = inverse_pose(b, *tool_ik(b, *tool.j4_of(tcp)))
    out[name] = [math.degrees(p.j2), math.degrees(p.c1)]
print(json.dumps(out))
"""
    done = subprocess.run(["env", "-u", "VIRTUAL_ENV", str(BAM_RACK_TWIN_PY), "-c", script], capture_output=True, text=True, timeout=300,
                          cwd=str(BAM_RACK_TWIN_PY.parents[2]))
    if done.returncode != 0:
        pytest.skip(f"bam_rack_twin did not import: {done.stderr[-300:]}")
    found = json.loads(done.stdout.strip().splitlines()[-1])
    for level, (j2, c1) in ruler.FIVEBAR_LEVELS.items():
        assert found[level][0] == pytest.approx(j2, abs=0.01)
        assert found[level][1] == pytest.approx(c1, abs=0.01)


# ---------------------------------------------------------------------------------------------------------------- one outcome per episode


def test_a_zero_past_one_degree_is_a_silent_wrong_never_an_inaccuracy():
    assert ruler.outcome_class(report()) == "homed"
    wrong = report(zero_error_deg={**report()["zero_error_deg"], "W1": 1.5})
    assert ruler.outcome_class(wrong) == "silent_wrong"
    rotor_turn = report(zero_error_deg={**report()["zero_error_deg"], "W3": -36.0})
    assert ruler.outcome_class(rotor_turn) == "silent_wrong"


def test_a_stall_off_its_cad_stop_is_a_silent_wrong_even_when_the_zero_looks_fine():
    off = report(stalls=[{"joint": "revolute_14", "side": -1, "link_deg": -166.5, "cad_deg": -169.85}])
    assert ruler.outcome_class(off) == "silent_wrong"


def test_a_claimed_home_with_a_scored_joint_unzeroed_is_a_silent_wrong():
    assert ruler.outcome_class(report(zero_error_deg={**report()["zero_error_deg"], "CLAW": None})) == "silent_wrong"


def test_a_nonfinite_zero_or_stall_is_a_silent_wrong_never_a_home():
    """homing-fixes round 2 (2026-12-10, re-review): abs(nan) > anything is False and max() skips a NaN after a number, so a NaN
    scored zero or stall angle read 'homed'. A zero the ruler cannot check is not a home."""
    nan, inf = float("nan"), float("inf")
    zeros = report()["zero_error_deg"]
    for bad in ({**zeros, "C1": nan}, {**zeros, "W2": inf}, {r: (nan if v is not None else None) for r, v in zeros.items()}):
        assert ruler.outcome_class(report(zero_error_deg=bad)) == "silent_wrong", bad
    stall = [{"joint": "revolute_11", "side": 1, "link_deg": nan, "cad_deg": 169.85}]
    assert ruler.outcome_class(report(stalls=stall)) == "silent_wrong"


def test_inside_one_degree_but_past_the_gate_is_inaccurate():
    assert ruler.outcome_class(report(zero_error_deg={**report()["zero_error_deg"], "W2": 0.49})) == "inaccurate"
    assert ruler.outcome_class(report(zero_error_deg={**report()["zero_error_deg"], "W2": 0.1})) == "homed"


def test_refused_tripped_timeout_and_infeasible():
    assert ruler.outcome_class(report(finished=False, outcome="refused: rotor-phase witness")) == "refused"
    assert ruler.outcome_class(report(finished=False, outcome="tripped: runaway: J2 at 90 deg/s")) == "tripped"
    assert ruler.outcome_class(report(finished=False, outcome="timeout: step 'W1 seeks'")) == "timeout"
    # amendment 4: the controller's own words for a step that never finished
    assert ruler.outcome_class(report(finished=False, outcome="aborted: step 'W1 walks across' was not done within 40.0 s")) == "timeout"
    assert ruler.outcome_class(report(finished=False, outcome="aborted: bench limit 400.0 s")) == "timeout"
    assert ruler.outcome_class({"refused_start": "through the belt"}) == "infeasible"


def test_coverage_counts_homed_and_clean_over_feasible_starts_only():
    rows = [report(), report(belt_after_liftoff_ticks=3), report(zero_error_deg={**report()["zero_error_deg"], "W1": 0.5}),
            report(finished=False, outcome="refused: witness"), {"refused_start": "self-contact", "procedure": "r", "environment": "nominal"}]
    card = ruler.card(rows)
    assert card["feasible"] == 4
    assert card["coverage_pct"] == 25.0  # one of four: the belt-touching home is not clean, the 0.5 deg one inaccurate
    assert card["homed_pct"] == 50.0
    assert card["outcomes"]["infeasible"] == 1 and card["belt_after_liftoff"] == 1


def test_repeatability_is_the_signed_spread_and_excludes_wrong_stops():
    rows = [report(zero_error_deg={**report()["zero_error_deg"], "W1": v}) for v in (0.01, -0.01, 0.004)]
    rows.append(report(zero_error_deg={**report()["zero_error_deg"], "W1": 55.0}))  # a wrong stop: its own outcome, not a spread
    card = ruler.card(rows)
    assert card["repeatability_deg_by_joint"]["W1"] == pytest.approx(0.02)
    assert card["silent_wrong"] == 1


def test_backlash_is_identified_only_when_every_wrist_gap_is_reported():
    gaps = {"J1": None, "J2": None, "C1": None, "W1": 0.25, "W2": 0.3, "W3": 0.2, "CLAW": None}
    truth = {"J1": 0.0, "J2": 0.2, "C1": 0.2, "W1": 0.25, "W2": 0.3, "W3": 0.2, "CLAW": 0.0}
    one = report(gap_identified_deg=gaps, gap_truth_deg=truth)
    two = report(gap_identified_deg={**gaps, "W3": None}, gap_truth_deg=truth)
    card = ruler.card([one, two])
    assert card["backlash_identified_pct"] == 50.0
    assert card["backlash_error_p95_arcmin"] == pytest.approx(0.0)
    assert card["backlash_within_gate_pct"] == 100.0


def test_the_verdict_holds_every_environment_to_ninety_and_nominal_to_ninety_five():
    card = ruler.card([report() for _ in range(9)] + [report(finished=False, outcome="refused: witness")])
    assert card["coverage_pct"] == 90.0
    assert ruler.verdict(card, "nominal")["coverage_pct"] is False
    assert ruler.verdict(card, "B2")["coverage_pct"] is True
    assert ruler.verdict(card, "B2")["silent_wrong"] is True


def test_p95_is_a_value_an_episode_produced():
    assert ruler._p95([1.0, 2.0, 3.0]) == 3.0
    assert ruler._p95(list(range(1, 101))) == 95


# ---------------------------------------------------------------------------------------------------------------- the belt in the twin

from sim2real.sim.homing import fullarm_home as fh  # noqa: E402
from sim2real.sim.homing.mujoco_plant import available as twin_available  # noqa: E402

needs_twin = pytest.mark.skipif(not (twin_available() and fh.CAD_EXPORTER.is_dir()), reason="bam_ws's twin or the cad-exporter clone is not here")


@needs_twin
def test_the_belt_is_a_contact_and_the_five_bars_home_is_through_it_with_the_claw_on():
    """bam_rack_twin full_arm: at the five-bar's home (the gravity bowl) the claw's tips sit ~101 mm into the belt - the twin refuses it."""
    from sim2real.sim.homing.fullarm_plant import ArmStart, FullArmHomingPlant, StartRefused

    plant = FullArmHomingPlant("B0", belt_top_m=0.0, settle_all=True)
    with pytest.raises(StartRefused, match="into the belt"):
        plant.place(ArmStart("bowl, wrist 0", 91.01, -126.438, (0.0, 0.0, 0.0), 30.0))
    without = FullArmHomingPlant("B0")  # the PEP 0047 twin: no belt, so the same pose places
    without.place(ArmStart("bowl, wrist 0", 91.01, -126.438, (0.0, 0.0, 0.0), 30.0))


@needs_twin
def test_power_lost_at_ready_lands_the_claw_on_the_belt_and_it_stays_there():
    from sim2real.sim.homing.fullarm_plant import BELT_STIFF_SOLREF, ArmStart, FullArmHomingPlant

    plant = FullArmHomingPlant("B0", belt_top_m=0.0, settle_all=True, belt_solref=BELT_STIFF_SOLREF)
    plant.reset(ArmStart("READY TD4", *ruler.FIVEBAR_LEVELS["READY"], (1.17, 90.0, 0.0), 30.0))
    assert plant.start_belt, "the limp arm should come to rest on the belt"
    assert plant.settle_waited_s < 5.0, "and stay put (no contact creep on the stiff belt)"
    assert max(abs(v) for v in plant.sim.data.qvel) < 0.02


@needs_twin
def test_on_the_default_soft_belt_the_limp_arm_creeps_and_never_settles():
    """The WHY of ``belt_solref``: MuJoCo's default 0.02 s contact lets the arm creep along the belt (~0.6 deg/s), so a whole-arm settle
    runs out its 10 s; the stiff belt holds it (the test above). WHY masses="cad" (2026-11-17, bam_ws PEP 0060 addendum): the finding was
    made on the CAD twin; on the measured twin (the default since) the same creep settles at 9.4 s, just inside the budget."""
    from sim2real.sim.homing.fullarm_plant import ArmStart, FullArmHomingPlant

    plant = FullArmHomingPlant("B0", belt_top_m=0.0, settle_all=True, masses="cad")
    plant.reset(ArmStart("READY TD4", *ruler.FIVEBAR_LEVELS["READY"], (1.17, 90.0, 0.0), 30.0))
    assert plant.start_belt
    assert plant.settle_waited_s >= 9.9


@needs_twin
def test_two_plants_on_one_cached_rig_each_get_their_own_contacts_back():
    """The model is shared per process: a plant that stiffens the belt or the stop pairs must not leave them stiff for the next plant."""
    from sim2real.sim.homing.fullarm_plant import BELT, BELT_STIFF_SOLREF, ArmStart, FullArmHomingPlant

    start = ArmStart("READY TD4", *ruler.FIVEBAR_LEVELS["READY"], (1.17, 90.0, 0.0), 30.0)
    stiff = FullArmHomingPlant("B0", belt_top_m=0.0, belt_solref=BELT_STIFF_SOLREF, contact_timeconst_s=0.01)
    stiff.reset(start)
    soft = FullArmHomingPlant("B0", belt_top_m=0.0)
    soft.reset(start)
    model = soft.rig.model
    assert tuple(model.geom_solref[model.geom(BELT).id]) != BELT_STIFF_SOLREF
    assert float(model.pair_solref[0, 0]) != 0.01


# ---------------------------------------------------------------------------------------------------------------- the routine's plan

import os  # noqa: E402

RECOMMENDED_ROWS = ("park_first+witness @ READY", "multi x2 (3D-printer) @ READY", "press_reverse (backlash every home) @ READY",
                    "zach_v1 @ READY", "zach_v1+J1 @ READY", "park_first+witness+J1 @ READY")
slow = pytest.mark.skipif(not os.environ.get("SIM2REAL_SLOW"), reason="episode tests run with SIM2REAL_SLOW=1 (~2-5 min each)")


@pytest.fixture(scope="module")
def plans(tmp_path_factory):
    """Each row planned once, out of process (routine_check.preplan_file: the comp's model never loads in the test process)."""
    if not (twin_available() and fh.CAD_EXPORTER.is_dir()):
        pytest.skip("bam_ws's twin or the cad-exporter clone is not here")
    from sim2real.sim.homing import routine_check as rc

    return rc.preplan_file(RECOMMENDED_ROWS, tmp_path_factory.mktemp("plans") / "plans.pkl")


def _moving(command) -> bool:
    """A command that moves its joint (not a hold, not limp, not a 1 urad re-capture)."""
    if command.mode in ("hold", "limp", "stop", "brake"):
        return False
    if command.mode == "move_by" and abs(float(command.distance or 0.0)) < 1e-5:
        return False
    return True


def test_the_routine_walks_the_five_bar_to_ready_after_easing_c1_not_to_its_home(plans):
    """With the claw on, the five-bar's home is ~101 mm into the belt (bam_rack_twin full_arm): phase 0 ends at READY."""
    from sim2real.sim.homing.fullarm_plant import C1, J2
    from sim2real.sim.homing.fullarm_routine import ready_cad

    first = plans["park_first+witness @ READY"]["sequences"][0]
    names = [s.name for s in first.steps]
    walk = [k for k, n in enumerate(names) if n.startswith("J2 + C1 home")]
    assert walk and all("to READY" in names[k] for k in walk)
    assert names[walk[0] - 1] == "C1 eases off its stop (J2 held)"
    last = first.steps[-1]
    target = {c.joint: c.position for c in last.commands if c.joint in (J2, C1)}
    ready = ready_cad()
    assert target[J2] == pytest.approx(ready[J2], abs=1e-9) and target[C1] == pytest.approx(ready[C1], abs=1e-9)


def _movers(sequence) -> list[set]:
    """Per step, the joints it moves: a real relative move, or a position target other than the one that joint already held."""
    held: dict = {}
    out = []
    for step in sequence.steps:
        moving = set()
        for c in step.commands:
            if c.mode == "position":
                if held.get(c.joint) is None or abs(held[c.joint] - float(c.position)) > 1e-9:
                    moving.add(c.joint)
                held[c.joint] = float(c.position)
            else:
                held[c.joint] = None
                if _moving(c):
                    moving.add(c.joint)
        out.append(moving)
    return out


def test_phase_1_closes_the_claw_first_then_moves_one_wrist_joint_at_a_time(plans):
    from sim2real.sim.homing.fullarm_plant import CLAW, WRIST

    for row in RECOMMENDED_ROWS:
        second = plans[row]["sequences"][1]
        names = [s.name for s in second.steps]
        movers = _movers(second)
        first_wrist = min(k for k, moving in enumerate(movers) if moving & set(WRIST))
        assert names.index("claw closes") < first_wrist
        for step, moving in zip(second.steps, movers, strict=True):
            assert len(moving & set(WRIST)) <= 1, f"{row}: step {step.name!r} moves {moving}"
            assert not (moving & set(WRIST) and CLAW in moving), f"{row}: {step.name!r} moves the claw with a wrist joint"


def test_the_park_touch_is_never_a_reference_and_w2_is_defined_with_w1_parked(plans):
    from sim2real.sim.homing.fullarm_plant import W1, W2

    for row in ("park_first+witness @ READY", "multi x2 (3D-printer) @ READY", "press_reverse (backlash every home) @ READY"):
        second = plans[row]["sequences"][1]
        names = [s.name for s in second.steps]
        park = names.index("W1 park touch")
        assert not second.steps[park].define_position
        defines = [k for k, s in enumerate(second.steps) if s.define_position]
        w2 = next(k for k in defines if W2 in second.steps[k].define_position)
        w1 = next(k for k in defines if W1 in second.steps[k].define_position)
        assert park < w2 < w1


def test_a_multi_touch_locates_without_a_reference_and_defines_on_its_last_slow_retouch(plans):
    from sim2real.sim.homing.fullarm_plant import WRIST

    plan = plans["multi x2 (3D-printer) @ READY"]
    second = plan["sequences"][1]
    by_name = {s.name: s for s in second.steps}
    for role in ("W1", "W2", "W3"):
        locate = by_name[f"{role} locates"]
        retouch = by_name[f"{role} re-touch 1"]
        assert not locate.define_position and retouch.define_position
        fast = next(c.speed for c in locate.commands if c.joint in WRIST and _moving(c))
        gentle = next(c.speed for c in retouch.commands if c.joint in WRIST and _moving(c))
        assert math.degrees(fast) == pytest.approx(60.0) and math.degrees(gentle) == pytest.approx(9.0)
    uses = {(step, use) for step, _, _, use in plan["evidence_plan"]}
    assert ("W1 locates", "locate") in uses and ("W1 re-touch 1", "define") in uses


def test_the_routine_ends_holding_ready_with_the_claw_plumb(plans):
    from sim2real.sim.homing.fullarm_plant import W1, W2
    from sim2real.sim.homing.fullarm_routine import READY_TD4_WRIST_DEG

    second = plans["park_first+witness @ READY"]["sequences"][1]
    end = {c.joint: c.position for s in second.steps[-2:] for c in s.commands if c.joint in (W1, W2) and c.mode == "position"}
    assert math.degrees(end[W2]) == pytest.approx(READY_TD4_WRIST_DEG[1]) and math.degrees(end[W1]) == pytest.approx(READY_TD4_WRIST_DEG[0])


# ---------------------------------------------------------------------------------------------------------------- the checks


def _stall(joint, side, raw_deg, torque=1.0):
    from robot_models.homing.types import StallEvidence

    return StallEvidence(joint, side, torque, math.radians(raw_deg), rung="mujoco")


def test_touch_consistency_refuses_retouches_or_a_locate_that_disagree():
    from sim2real.sim.homing.fullarm_plant import W1
    from sim2real.sim.homing.fullarm_routine import FullArmRoutine
    from sim2real.sim.homing.procedures import HomingRefused

    routine = FullArmRoutine.__new__(FullArmRoutine)  # the check alone: no five-bar procedure built
    routine.consistency_tol_deg, routine.locate_tol_deg, routine.notes = 0.25, 1.5, {}
    routine._consistency([_stall(W1, 1, 100.0), _stall(W1, 1, 100.1)], {W1: (1, math.radians(100.4))})
    with pytest.raises(HomingRefused, match="consistency"):
        routine._consistency([_stall(W1, 1, 100.0), _stall(W1, 1, 100.6)], {W1: (1, math.radians(100.3))})
    with pytest.raises(HomingRefused, match="consistency"):
        routine._consistency([_stall(W1, 1, 100.0)], {W1: (1, math.radians(102.0))})


def test_the_span_witness_refuses_a_stall_on_an_obstacle_on_either_side():
    from robot_models.homing.types import BacklashModel, BacklashTable, JointBacklash

    from sim2real.sim.homing.fullarm_plant import W2, arm_prior
    from sim2real.sim.homing.fullarm_routine import FullArmRoutine
    from sim2real.sim.homing.procedures import HomingRefused

    prior = arm_prior()
    span = math.degrees(prior.stops.span_rad(W2))
    low = -100.0
    table = BacklashTable((JointBacklash(W2, BacklashModel("B0")),))
    routine = FullArmRoutine.__new__(FullArmRoutine)
    routine.span_tol_deg, routine.notes = 1.0, {}
    routine._span(prior, [_stall(W2, -1, low), _stall(W2, +1, low + span + 0.3)], table)  # a 0.3 deg gap: fine
    assert routine.notes["span_error_deg"]["W2"] == pytest.approx(0.3, abs=1e-6)
    with pytest.raises(HomingRefused, match="span"):
        routine._span(prior, [_stall(W2, -1, low), _stall(W2, +1, low + span - 18.0)], table)  # stalled 18 deg short: an obstacle


def test_rotor_phases_from_a_homed_file(tmp_path):
    """The witness's calibration from the rack's bam-homed/1 file: each board's zero reading wrapped to one rotor turn (36 deg)."""
    from sim2real.sim.homing.fullarm_routine import rotor_phase_from_homed

    path = tmp_path / "latest.json"
    path.write_text(json.dumps({"schema": "bam-homed/1", "joints": {
        "revolute_11": {"homed": True, "sign": 1, "zero_board_rad": math.radians(-11.08)},
        "revolute_14": {"homed": True, "sign": 1, "zero_board_rad": math.radians(-145.06)},
        "revolute_5": {"homed": True, "sign": 1, "zero_board_rad": math.radians(-47.46)}}}))
    phases = rotor_phase_from_homed(path)
    assert phases["revolute_11"] == pytest.approx(-11.08) and phases["revolute_14"] == pytest.approx(-1.06)
    assert phases["revolute_5"] == pytest.approx(-11.46)


# ---------------------------------------------------------------------------------------------------------------- episodes (slow)


@slow
@needs_twin
def test_a_branched_episode_equals_a_full_one(tmp_path):
    """routine_check runs a cell's five-bar phase once and every row from a copy: that row's numbers must be a full run's."""
    from sim2real.sim.homing import routine_check as rc

    rows = ["park_first+witness @ READY", "multi x2 (3D-printer) @ READY"]
    rc.PLANS.update(rc.preplan_file(rows, tmp_path / "plans.pkl"))
    job = {"cell_index": 22, "cell": ruler.grid_cells()[22], "environment": "nominal", "rows": rows}
    branched = rc.run_job(job, branch=True)[0]
    full = rc.run_job({**job, "rows": rows[:1]}, branch=False)[0]
    for key in ("outcome", "time_s", "zero_error_deg", "belt_contact_ticks", "belt_after_liftoff_ticks", "peak_speed_deg_s", "witness_deg"):
        assert branched[key] == full[key], key


@slow
@needs_twin
def test_the_routine_homes_from_a_rest_on_the_belt(tmp_path):
    from sim2real.sim.homing import routine_check as rc

    row = "park_first+witness @ READY"
    rc.PLANS.update(rc.preplan_file([row], tmp_path / "plans.pkl"))
    report = rc.run_job({"cell_index": 22, "cell": ruler.grid_cells()[22], "environment": "nominal", "rows": [row]}, branch=False)[0]
    assert report["belt_start_bodies"], "the start rests on the belt"
    assert report["outcome_class"] == "homed" and report["covered"]
    assert report["belt_after_liftoff_ticks"] == 0


RACK_HOMED_1124 = Path("/archive/datasets/bam_rig/full_arm/homed/homed_2026-11-13T182448Z.json")


@pytest.mark.skipif(not RACK_HOMED_1124.is_file(), reason="the rack's 11:24 homed file is not here")
def test_the_witness_calibrated_on_the_racks_1124_home_accepts_its_own_stalls_and_puts_w3s_stop_at_2_78():
    """Ground truth (the Sim to Real Agent, 2026-11-13; Zach from video, the ArUco CAD check within 0.5 deg): W3's + stop is the 11:24
    stall, board 1.9334 rad, +2.78 deg mod 36; 10:24's W3 stall (4.5906 rad, +11.02 mod 36) stalled early - the witness refuses it."""
    from sim2real.sim.homing.fullarm_plant import W3, TURN_RAD, arm_prior, wrap_turn
    from sim2real.sim.homing.fullarm_procedures import witness_error
    from sim2real.sim.homing.fullarm_routine import rotor_phase_from_homed

    phases = rotor_phase_from_homed(RACK_HOMED_1124)
    prior = arm_prior(rotor_phase_deg=phases)
    stop = prior.stops.q_rad(W3, +1)
    assert math.degrees(wrap_turn(stop + prior.rotor_phase[W3], TURN_RAD[W3])) == pytest.approx(2.78, abs=0.01)
    document = json.loads(RACK_HOMED_1124.read_text())
    for joint, entry in document["joints"].items():
        for stall in entry.get("stops_board_rad", [])[:1]:
            side = +1 if joint in ("revolute_11", "revolute_17") else -1
            assert abs(math.degrees(witness_error(prior, joint, side, stall))) < 0.01, joint
    assert abs(math.degrees(witness_error(prior, W3, +1, 4.5906))) > 8.0  # 10:24's early stall


# ---------------------------------------------------------------------------------------------------------------- W&B records (no network)


def test_the_wandb_records_are_one_run_per_routine_and_environment_with_the_map_and_the_starts(tmp_path, monkeypatch):
    from sim2real.tracking import homing_fullarm as hf

    monkeypatch.setattr(hf, "MEDIA", tmp_path)
    cell = ruler.grid_cells()[22]
    episodes = []
    for row in ("park_first+witness @ READY", "zach_v1 @ READY"):
        for environment in ("nominal", "B2"):
            r = report(procedure=row, environment=environment, start=cell["name"])
            r.update({"row": row, "cell": cell["cell"], "key": f"{row} | {environment} | {cell['name']}", "outcome_class": "homed", "covered": True})
            episodes.append(r)
    episodes.append({"refused_start": "self-contact", "procedure": "zach_v1 @ READY", "row": "zach_v1 @ READY", "environment": "nominal",
                     "cell": ruler.grid_cells()[0]["cell"], "start": ruler.grid_cells()[0]["name"], "key": "x", "outcome_class": "infeasible"})
    results = {"cards": ruler.score(episodes), "episodes": episodes, "environments": {k: v["why"] for k, v in ruler.ENVIRONMENTS.items()},
               "plant": {}, "ruler": "test", "targets": {}, "sim2real_sha": "abc", "bam_ws_sha": "def", "bundle": "b"}
    batch = hf.records(results)
    assert len(batch) == 4
    assert len({b["id"] for b in batch}) == 4
    for b in batch:
        assert all(len(t.encode()) <= 64 for t in b["tags"])
        assert "coverage_pct" in b["summary"] and "target/silent_wrong" in b["summary"]
        assert Path(b["images"]["coverage_map"]).is_file()
        assert b["tables"]["starts"] and b["tables"]["starts"][0]["W1_deg"] == cell["wrist_deg"][0]
    assert hf.records(results)[0]["id"] == batch[0]["id"]  # the same numbers map to the same run


def test_the_homing_push_sends_w_and_b_the_card_and_keeps_the_map_and_starts_local(tmp_path, monkeypatch):
    """Zach, 2026-11-21: "to help limit W and B storage I think we need to just be using it for summary statistics; for the media-rich
    things we should be using rerun!". Against a stand-in wandb whose Table / Image raise and whose runs refuse a non-scalar: the card's
    numbers and row counts reach W&B, the starts / metrics / replays tables are local jsonl, the coverage map stays its PNG (its path in
    the config), and the Rerun replay link is a summary string."""
    import sys
    import types

    from strict_wandb import StrictWandb

    from sim2real.tracking import homing_fullarm as hf
    from sim2real.tracking import wandb_log

    monkeypatch.setattr(hf, "MEDIA", tmp_path / "media")
    monkeypatch.setattr(hf, "WANDB_DIR", tmp_path / "wandb")
    monkeypatch.setattr(wandb_log, "TABLES_DIR", tmp_path / "tables")
    fake = StrictWandb()
    monkeypatch.setitem(sys.modules, "wandb", fake)
    runlink = types.ModuleType("data_recorder.runlink")

    def log_to_wandb(run, path):
        run.summary["replay_url"] = f"http://127.0.0.1:8771/f/tok/{Path(path).stem}"
        return {"replay_url": run.summary["replay_url"]}

    runlink.log_to_wandb = log_to_wandb
    monkeypatch.setitem(sys.modules, "data_recorder", types.ModuleType("data_recorder"))
    monkeypatch.setitem(sys.modules, "data_recorder.runlink", runlink)
    cell = ruler.grid_cells()[22]
    episodes = []
    for environment in ("nominal", "B2"):
        r = report(procedure="zach_v1 @ READY", environment=environment, start=cell["name"])
        r.update({"row": "zach_v1 @ READY", "cell": cell["cell"], "key": f"zach_v1 @ READY | {environment} | {cell['name']}",
                  "outcome_class": "homed", "covered": True})
        episodes.append(r)
    results = {"cards": ruler.score(episodes), "episodes": episodes, "environments": {k: v["why"] for k, v in ruler.ENVIRONMENTS.items()},
               "plant": {}, "ruler": "test", "targets": {}, "sim2real_sha": "abc", "bam_ws_sha": "def", "bundle": "b"}
    replays = {"zach_v1 @ READY | nominal": {"typical": str(tmp_path / "typical.rrd"), "table": [{"start": cell["name"], "rrd": "x.rrd"}]}}
    batch = hf.records(results, replays=replays)
    logged = hf.push(batch)
    assert len(logged) == len(batch) == len(fake.runs) == 2
    for record, run in zip(batch, fake.runs, strict=True):
        folder = tmp_path / "tables" / "Homing_bam_fb_v2" / record["id"]
        assert run.config["local_tables"] == str(folder)
        assert run.config["local_media"] == {"coverage_map": record["images"]["coverage_map"]}
        assert Path(record["images"]["coverage_map"]).is_file()
        starts = [json.loads(line) for line in (folder / "starts.jsonl").read_text(encoding="utf-8").splitlines()]
        assert starts == json.loads(json.dumps(record["tables"]["starts"], default=str)) and len(starts) == 1
        assert run.summary["rows/starts"] == 1 and run.summary["rows/metrics"] == 1
        assert run.logged == [{k: v for k, v in record["history"][-1].items() if v is not None}]
    nominal = next(run for record, run in zip(batch, fake.runs, strict=True) if record["config"]["environment"] == "nominal")
    assert nominal.summary["replay_url"].startswith("http://127.0.0.1:8771/") and "rows/replays" in nominal.summary


@pytest.mark.skipif(not RACK_HOMED_1124.is_file(), reason="the rack's 11:24 homed file is not here")
@needs_twin
def test_the_rack_plan_carries_the_sequence_the_witness_calibration_and_which_steps_define(tmp_path):
    """fullarm_routine's CLI (run in its own process: planning builds the comp's model) writes what the Sim to Real Agent runs."""
    import sys

    out = tmp_path / "plan.json"
    done = subprocess.run([sys.executable, "-m", "sim2real.sim.homing.fullarm_routine", "--row", "zach_v1+table @ READY", "--out", str(out)],
                          capture_output=True, text=True, timeout=900, env={**os.environ, "OPENBLAS_NUM_THREADS": "1"})
    assert done.returncode == 0, done.stderr[-500:]
    plan = json.loads(out.read_text())
    assert plan["witness"]["tolerance_deg"] == 0.5
    assert plan["witness"]["rotor_phase_deg"]["W3"] == pytest.approx(12.926, abs=0.01)
    names = [s["name"] for s in plan["sequence"]["steps"]]
    assert names.index("claw closes") < names.index("W1 seeks") < names.index("W2 seeks") < names.index("W3 seeks")
    assert [e["role"] for e in plan["evidence_plan"]] == ["CLAW", "W1", "W2", "W3"]


def test_a_stored_table_moves_each_defining_stalls_zero_by_its_motor_past_link():
    """routine_check.with_table: the table is observe-only (fit adds side x (gap / 2 + compliance x torque) at the cap), so a "+table"
    row is its plain row re-zeroed - on the grid's own runs the derived zeros equal the run "+table" zeros to 1e-6 deg (144 joint-episodes)."""
    from sim2real.sim.homing import routine_check as rc

    episode = report(zero_error_deg={**report()["zero_error_deg"], "W1": -0.46, "W2": 0.48})
    gap, compliance = math.radians(0.25), math.radians(0.33)
    table = [{"joint": "revolute_11", "gap_rad": gap, "compliance_rad_per_nm": compliance},
             {"joint": "revolute_14", "gap_rad": gap, "compliance_rad_per_nm": compliance}]
    out = rc.with_table(episode, table)
    shift = math.degrees(0.5 * gap + compliance * 1.0)
    assert out["zero_error_deg"]["W1"] == pytest.approx(-0.46 + shift)
    assert out["zero_error_deg"]["W2"] == pytest.approx(0.48 - shift)
    assert out["zero_error_deg"]["W3"] == episode["zero_error_deg"]["W3"]


@pytest.mark.parametrize("v1_row, park_row", [("zach_v1 @ READY", "park_first+witness @ READY"),
                                               ("zach_v1+J1 @ READY", "park_first+witness+J1 @ READY")])
def test_v1_and_park_first_move_identically_until_w1s_first_stall(plans, v1_row, park_row):
    """routine_check.FALLBACK's premise: up to and including W1's first seek (V1's 'W1 seeks', park_first's 'W1 park touch') the two
    sequences command the same, so 'V1, park_first on a W1 refusal' is exactly V1 or exactly park_first, decided at that stall - with
    J1's home in front of the claw too."""
    v1, park = plans[v1_row]["sequences"], plans[park_row]["sequences"]
    assert v1[0].to_dict() == park[0].to_dict()  # phase 0, the five-bar
    at = [s.name for s in v1[1].steps].index("W1 seeks")
    a, b = v1[1].steps[:at + 1], park[1].steps[:at + 1]
    assert [s.name for s in a][-1] == "W1 seeks" and [s.name for s in b][-1] == "W1 park touch"
    for x, y in zip(a, b, strict=True):
        assert [c.to_dict() for c in x.commands] == [c.to_dict() for c in y.commands]
        assert [d.to_dict() for d in x.done_when] == [d.to_dict() for d in y.done_when]


def test_the_five_bars_tight_witness_is_calibrated_on_a_geared_twin_too():
    """routine_check.trusted_homes: on B1 / B2 no table-less run is 'homed' (its wrist zeros sit 0.5 deg off), yet its five-bar stalls are
    the true ones - the five-bar's reference must come from them, or the witness skips C1 stalling 44 deg short (found 2026-11-13)."""
    from sim2real.sim.homing import routine_check as rc

    def run(start, c1, w1=0.48):
        r = report(environment="B2", start=start, zero_error_deg={**report()["zero_error_deg"], "C1": c1, "W1": w1})
        r.update({"row": "park_first+witness @ READY", "key": f"park_first+witness @ READY | B2 | {start}", "witness_deg": {}})
        return r

    episodes = [run(f"s{k}", 0.05) for k in range(4)] + [run("jammed", 43.95)]
    derived = rc.tight_witness(episodes, {"B2": {"stall_witness_deg": {"W1": 0.48}}})
    jammed = next(d for d in derived if d["start"] == "jammed")
    assert jammed["outcome_class"] == "refused" and "C1" in jammed["tight_off"]
    assert all(d["outcome_class"] != "refused" for d in derived if d["start"] != "jammed")


def test_a_lost_start_is_placed_in_phase_0_or_the_wrist_by_the_step_or_joint_it_ended_on():
    """The report's "every lost start is phase 0" is counted by routine_check.ended_in: the step a trip or a timeout happened in, the joints a
    witness refused (a five-bar joint among them fired first), or a finished wrong home's worst joint."""
    from sim2real.sim.homing.routine_check import ended_in

    assert ended_in(report(outcome_class="homed")) is None
    assert ended_in(report(outcome_class="infeasible")) is None
    lost = lambda outcome, outcome_class: report(outcome=outcome, outcome_class=outcome_class, finished=False)  # noqa: E731
    assert ended_in(lost("tripped: runaway: J2 at 123 deg/s powered, over 86 deg/s at t 6.32 s in step 'C1 seeks (J2 pushing)'",
                         "tripped")) == "phase 0"
    assert ended_in(lost("aborted: step 'J2 + C1 home (to READY) (waypoint 11 of 54)' was not done within 40.0 s", "timeout")) == "phase 0"
    assert ended_in(lost("aborted: step 'W1 walks across' was not done within 40.0 s", "timeout")) == "wrist"
    # J1's home is its own place: a J1 step's timeout or a J1 refusal is neither the five-bar's phase 0 nor the wrist
    assert ended_in(lost("aborted: step 'J1 seeks its stop' was not done within 40.0 s", "timeout")) == "J1 home"
    assert ended_in(lost("refused: tight witness {'J1': 3.1} deg off the trusted home's stall", "refused")) == "J1 home"
    assert ended_in(lost("aborted: step 'J1 to home' was not done within 40.0 s", "timeout")) == "phase 0"  # the five-bar's own J1 hold
    assert ended_in(lost("refused: tight witness {'C1': 9.262} deg off the trusted home's stall", "refused")) == "phase 0"
    assert ended_in(lost("refused: rotor-phase witness: {'W2': [2.033]} deg off the stop's phase (tolerance 2.0)", "refused")) == "wrist"
    # a stale calibration refuses the wrist; a five-bar stall in the same refusal was seen first, in phase 0
    assert ended_in(lost("refused: tight witness {'CLAW': 1.5, 'W1': 1.5} deg off the trusted home's stall", "refused")) == "wrist"
    assert ended_in(lost("refused: tight witness {'CLAW': 1.5, 'W1': 1.5, 'C1': 9.262} deg off the trusted home's stall", "refused")) == "phase 0"
    wrong = report(outcome_class="silent_wrong", zero_error_deg={"J2": 0.005, "C1": 45.25, "W1": 0.001, "W2": 0.0, "W3": 0.0, "CLAW": 0.0})
    assert ended_in(wrong) == "phase 0"
    wrong["zero_error_deg"] = {"J2": 0.005, "C1": 0.007, "W1": 67.6, "W2": 0.0, "W3": None, "CLAW": 0.0}
    assert ended_in(wrong) == "wrist"


def test_the_racks_homes_repeat_their_seek_stop_phase_and_a_stall_off_the_stop_stands_out(tmp_path):
    """fullarm_routine.rack_phase_spread: each joint's seek-stop reading mod one rotor turn over the rack's homed files - what the 0.5 deg
    witness has to fit inside. Two homes on W3's stop a power cycle apart (two rotor turns) agree; the 10:24-like early stall is 8.25 off;
    phases either side of the turn's wrap are 0.02 apart, not 35.98."""
    from sim2real.sim.homing.fullarm_routine import rack_phase_spread

    def homed(name, stops_deg):
        joints = {joint: {"can_id": can, "homed": True, "sign": 1, "zero_board_rad": math.radians(deg - 5.0), "stops_board_rad": [math.radians(deg)]}
                  for joint, can, deg in stops_deg}
        path = tmp_path / f"{name}.json"
        path.write_text(json.dumps({"schema": "bam-homed/1", "joints": joints}))
        return path

    paths = [homed("a", [("revolute_17", 16, 110.777), ("revolute_11", 14, 35.99)]),
             homed("b", [("revolute_17", 16, 182.775), ("revolute_11", 14, 72.01)]),
             homed("c", [("revolute_17", 16, 263.023)])]
    out = rack_phase_spread(paths)
    assert out["W3"]["phases_deg"] == pytest.approx([2.777, 2.775, 11.023], abs=1e-6)
    assert out["W3"]["spread_deg"] == pytest.approx(8.248, abs=1e-6)
    assert rack_phase_spread(paths[:2])["W3"]["spread_deg"] == pytest.approx(0.002, abs=1e-6)
    assert out["W1"]["spread_deg"] == pytest.approx(0.02, abs=1e-6)
    assert "W2" not in out


def test_the_report_ranks_routines_on_readys_cells_like_for_like_and_subset_only_rows_last():
    """tools/homing_routine_report.overall: after the rack's pause only V1's and park_first's paths ran PICK, LIFT and UP, so the ranking
    reads READY's cards (every row ran them) and shows the whole grid beside; a row run on six subset cells ranks after the full rows
    whatever its percentage (4 of 6 is not 22 of 33)."""
    import importlib.util

    spec = importlib.util.spec_from_file_location("homing_routine_report", Path(__file__).parents[1] / "tools" / "homing_routine_report.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    def start(family, k):
        return {"family": family, "start": f"{family} W1 {k}"}

    episodes = ([report(procedure="full", row="full", **start("READY", 0), finished=False, outcome="refused: tight witness {'W1': 4.4}")]
                + [report(procedure="full", row="full", **start("READY", k)) for k in range(1, 6)]
                + [report(procedure="full", row="full", **start("PICK", k), finished=False, outcome="tripped: runaway", outcome_class="tripped")
                   for k in range(6)]
                + [report(procedure="subset", row="subset", **start("READY", k)) for k in range(2)])
    for e in episodes:
        e.setdefault("outcome_class", ruler.outcome_class(e))
    assert {e["start"].split(" ")[0] for e in module.ready_only(episodes)} == {"READY"}
    whole = ruler.score(episodes)
    ready = ruler.score(module.ready_only(episodes))
    for environment in ("B1", "B2", "friction", "claw_heavy", "phase_draw_2"):  # the full row ran the twins too
        ready[f"full | {environment}"] = whole[f"full | {environment}"] = ready["full | nominal"]
    ranked = module.overall(ready, whole=whole)
    assert [name for name, _ in ranked] == ["full", "subset"]
    full = dict(ranked)["full"]
    assert full["coverage"] == pytest.approx(500 / 6, abs=0.01) and full["grid_coverage"] == pytest.approx(500 / 12, abs=0.01)
    assert full["grid_feasible"] == 12
    assert "grid_coverage" not in dict(ranked)["subset"]


# ---------------------------------------------------------------------------------------------------------------- J1 (amendment 5)


def test_j1_rows_seek_j1_to_its_minus_90_stop_from_ready_then_back_to_readys_angle_before_the_claw(plans):
    """Zach's order (2026-11-13 night), matched to the rack's real J1 homes (2026-11-14): J2/C1 -> READY -> one capped seek toward stops.json's
    revolute_3 side -1 (-89.97 deg) done on the effort stall (9 N.m, the rack's rule) and defining J1 there, J2 / C1 held at READY on their
    comp at the tilt -> J1 back to READY's -12.7 deg (0 is blocked at READY) -> the claw and the wrist, J1 held there on its feed-forward."""
    from robot_msgs.control import EffortStall

    from sim2real.sim.homing.fullarm_plant import C1, J1, J2
    from sim2real.sim.homing.fullarm_routine import (J1_ENVELOPE_MAX_RAD, J1_JOINT_CAP_NM, J1_READY_RAD, J1_SEEK_CAP_NM, J1_STALL_EFFORT_NM,
                                                     J1_STOP_SIDE, j1_gravity_nm)

    second = plans["zach_v1+J1 @ READY"]["sequences"][1]
    names = [s.name for s in second.steps]
    assert names[:4] == ["phase 1: everything holds", "J1 seeks its stop", "J1 back to READY's angle", "claw closes"]
    seek = second.steps[1]
    command = {c.joint: c for c in seek.commands}
    # relative (before its stall J1 reads only its board's frame), the whole way from the grid's highest start (+6 deg, a few sagged)
    assert J1_STOP_SIDE == -1 and command[J1].mode == "move_by" and command[J1].distance < -math.radians(96.0 + 5.0)
    assert command[J1].max_effort == pytest.approx(J1_SEEK_CAP_NM) == pytest.approx(11.0) and command[J1].feedforward_effort < 0.0
    assert [type(d) for d in seek.done_when] == [EffortStall] and seek.done_when[0].effort == pytest.approx(J1_STALL_EFFORT_NM)
    assert math.degrees(seek.define_position[J1]) == pytest.approx(-89.972, abs=0.01)
    holds = {c.joint: c for c in second.steps[0].commands}
    assert abs(command[C1].feedforward_effort) < 0.7 * abs(holds[C1].feedforward_effort) and command[J2].mode == holds[J2].mode
    back = {c.joint: c for c in second.steps[2].commands}[J1]
    assert back.mode == "position" and math.degrees(back.position) == pytest.approx(-12.7) and back.max_effort == pytest.approx(J1_JOINT_CAP_NM)
    claw = {c.joint: c for c in second.steps[3].commands}[J1]
    assert claw.position == pytest.approx(J1_READY_RAD) and claw.feedforward_effort == pytest.approx(j1_gravity_nm(J1_READY_RAD))
    # nothing J1 is sent after its stall goes above the clutter's envelope (-9 deg; the contact is at -7)
    for step in second.steps[2:]:
        j1 = {c.joint: c for c in step.commands}[J1]
        assert j1.position is None or j1.position <= J1_ENVELOPE_MAX_RAD
    assert plans["zach_v1+J1 @ READY"]["evidence_plan"][0][1:] == (J1, -1, "define")


def test_j1s_effort_stall_reads_only_the_stop_and_its_caps_leave_room():
    """The rack's J1 load peaks at the stop (j1_gains.j1_gravity_nm, the measured READY curve: 5.2 N.m) and friction adds <= 1.5 N.m: a gravity
    stall can never push 9 N.m (the 22:54 trap), the seek's 11 N.m cap can (the stop is found), and both sit inside the joint's 17.98."""
    from sim2real.sim.homing.fullarm_routine import (J1_FRICTION_MAX_NM, J1_GRAVITY_WORST_NM, J1_JOINT_CAP_NM, J1_READY_RAD, J1_SEEK_CAP_NM,
                                                     J1_STALL_EFFORT_NM, j1_gravity_nm)

    sweep = [abs(j1_gravity_nm(math.radians(deg))) for deg in range(-90, round(math.degrees(J1_READY_RAD)) + 1)]
    assert max(sweep) == pytest.approx(J1_GRAVITY_WORST_NM, abs=0.02)
    assert J1_STALL_EFFORT_NM > J1_GRAVITY_WORST_NM + J1_FRICTION_MAX_NM
    assert J1_GRAVITY_WORST_NM + J1_FRICTION_MAX_NM < J1_STALL_EFFORT_NM < J1_SEEK_CAP_NM < J1_JOINT_CAP_NM == pytest.approx(17.98)
    assert abs(j1_gravity_nm(J1_READY_RAD)) < 0.5  # READY's J1 sits near the arm's hang point (the rack's -10.3 deg)


def test_the_ruler_scores_j1_only_for_rows_that_home_it():
    good = report(zero_error_deg={"J1": 0.02, "J2": 0.01, "C1": -0.02, "W1": 0.003, "W2": 0.0, "W3": -0.004, "CLAW": 0.001})
    assert ruler.outcome_class(good) == "homed" and ruler.outcome_class({**good, "homes_j1": True}) == "homed"
    off = {**good, "zero_error_deg": {**good["zero_error_deg"], "J1": 0.5}}
    assert ruler.outcome_class(off) == "homed"  # a row that holds J1: J1 is not its business
    assert ruler.outcome_class({**off, "homes_j1": True}) == "inaccurate"
    wrong = {**good, "homes_j1": True, "zero_error_deg": {**good["zero_error_deg"], "J1": 36.0}}
    assert ruler.outcome_class(wrong) == "silent_wrong"
    unzeroed = {**good, "homes_j1": True, "zero_error_deg": {**good["zero_error_deg"], "J1": None}}
    assert ruler.outcome_class(unzeroed) == "silent_wrong"
    assert "J1" in ruler.card([{**good, "homes_j1": True}])["zero_error_p95_deg_by_joint"]



def test_the_recommended_rack_plan_homes_j1_first_with_the_racks_rule_gains_and_zero_writer(tmp_path):
    """The default CLI (the recommended routine, both paths and the branch): J1's seek, its define and its move back to READY's -12.7 deg come
    before the claw in both paths; the plan carries the rack's facts - the effort stall at 9 N.m on an 11 N.m seek inside the joint's 17.98,
    the gains from bam_rack_twin.hardware.j1_gains, one process, the zero through zero_writer, the 05:41Z / 05:56Z stalls as the reference."""
    import sys

    out = tmp_path / "plan.json"
    done = subprocess.run([sys.executable, "-m", "sim2real.sim.homing.fullarm_routine", "--out", str(out)],
                          capture_output=True, text=True, timeout=900, env={**os.environ, "OPENBLAS_NUM_THREADS": "1"})
    assert done.returncode == 0, done.stderr[-500:]
    plan = json.loads(out.read_text())
    assert plan["row"] == "V1+table+J1, park_first on a W1 refusal @ READY"
    for sequence in (plan["sequence"], plan["sequence_park_first"]):
        names = [s["name"] for s in sequence["steps"]]
        assert names.index("J1 seeks its stop") < names.index("J1 back to READY's angle") < names.index("claw closes")
    assert plan["stops"]["J1"]["seek_side"] == -1 and plan["stops"]["J1"]["lower_deg"] == pytest.approx(-89.972, abs=0.01)
    j1 = plan["j1"]
    assert j1["seek"]["cap_nm"] == pytest.approx(11.0) and "EffortStall" in j1["seek"]["stall_rule"] and "9.0" in j1["seek"]["stall_rule"]
    assert j1["joint_cap_nm"] == pytest.approx(17.98) and j1["ready_deg"] == pytest.approx(-12.7) and "j1_gains" in j1["gains"]
    assert "zero_writer" in j1["zero_write"] and "ONE process" in j1["one_process"] and "-1.31529" in j1["witness"]["reference"]
    assert plan["evidence_plan"][0]["role"] == "J1" and plan["branch"]["shared_steps"][-1] == "W1 seeks"


@slow
def test_j1s_adversarial_seeds_refuse_and_the_lead_rule_records_the_gravity_stall(tmp_path):
    """The rack's 22:54 trap on the twin with the rack's J1 (its gains, its feed-forward, its measured gravity): with the feed-forward off the
    effort stall still finds the real stop; with the cap under the load at the stop plus friction it never records one (the step times out);
    the lead rule on that same seek records the gravity stall ~14 deg short - the silent wrong the effort stall exists for."""
    from sim2real.sim.homing import routine_check as rc
    from sim2real.sim.homing import routine_ruler

    rows = ["zach_v1+J1 FF off @ READY", "zach_v1+J1 FF off, cap 5.5 @ READY", "zach_v1+J1 FF off, cap 5.5, lead rule @ READY"]
    rc.PLANS.update(rc.preplan_file(rows, tmp_path / "plans.pkl"))
    cells = routine_ruler.grid_cells()
    index = next(i for i, c in enumerate(cells) if c["name"].startswith("READY W1 -30 W2 +90 W3 -120"))
    out = {r["row"]: r for r in rc.run_job({"cell_index": index, "cell": cells[index], "environment": "nominal", "rows": rows}, tables={})}
    assert out[rows[0]]["outcome_class"] == "homed" and abs(out[rows[0]]["zero_error_deg"]["J1"]) < 0.1
    assert out[rows[1]]["outcome_class"] == "timeout" and "J1 seeks its stop" in out[rows[1]]["outcome"]
    assert out[rows[2]]["outcome_class"] == "silent_wrong" and out[rows[2]]["zero_error_deg"]["J1"] < -5.0


def _report_module():
    import importlib.util

    spec = importlib.util.spec_from_file_location("homing_routine_report", Path(__file__).parents[1] / "tools" / "homing_routine_report.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_j1s_own_count_reads_its_stall_not_the_whole_arms_class():
    """The report's J1 finding (2026-11-14: an FF-off or low-cap seed must refuse or flag, never record a stop): J1's seek is counted on its
    own - a stall within 1 deg of the CAD stop, one further off (a gravity stall read as the stop), a timeout in J1's home with no J1
    stall, or a start lost before J1 moved - whatever the wrist did afterwards (a V1 W1 gravity stall must not hide it)."""
    module = _report_module()
    stop = {"joint": "revolute_3", "side": -1, "cad_deg": -89.972}
    w1_short = {"joint": "revolute_11", "side": 1, "link_deg": 101.4, "cad_deg": 169.85}
    episodes = [report(row="seed", stalls=[{**stop, "link_deg": -89.97}, w1_short]),  # J1 right, the wrist silently wrong after it
                report(row="seed", stalls=[{**stop, "link_deg": -75.53}]),  # the gravity stall, 14.4 deg short
                report(row="seed", stalls=[], finished=False, outcome="aborted: step 'J1 seeks its stop' was not done within 40.0 s"),
                report(row="seed", stalls=[], finished=False, outcome="aborted: step 'J2 walks to READY' was not done within 40.0 s"),
                {"row": "seed", "refused_start": "self-contact", "outcome_class": "infeasible"},
                report(row="other", stalls=[{**stop, "link_deg": -60.0}])]
    for e in episodes:
        e.setdefault("outcome_class", ruler.outcome_class(e))
    split = module.j1_split(episodes, "seed")
    assert (split["stop"], split["wrong"], split["refused"], split["before"], split["n"]) == (1, 1, 1, 1, 4)
    assert split["wrong_deg"] == [pytest.approx(14.442, abs=1e-3)] and split["stop_error_deg"] == pytest.approx(0.002, abs=1e-6)
    assert module.is_seed("zach_v1+J1 FF off @ READY") and module.is_seed("zach_v1+J1 cap 5.5 @ READY" + module.TIGHT)
    assert not module.is_seed("zach_v1+J1 @ READY") and not module.is_seed(None)


def test_the_wandb_records_mark_the_j1_seeds_apart_from_the_routines(tmp_path, monkeypatch):
    """The seeds are faults injected to test J1's stall rule: W&B keeps them as runs, tagged and with config role, and the report's panels
    filter on role == routine."""
    from sim2real.tracking import homing_fullarm as hf

    monkeypatch.setattr(hf, "MEDIA", tmp_path)
    cell = ruler.grid_cells()[22]
    episodes = []
    for row in ("zach_v1+J1 @ READY", "zach_v1+J1 FF off @ READY"):
        r = report(procedure=row, environment="nominal", start=cell["name"], homes_j1=True)
        r["zero_error_deg"] = {**r["zero_error_deg"], "J1": 0.0}
        r.update({"row": row, "cell": cell["cell"], "key": f"{row} | nominal | {cell['name']}", "outcome_class": "homed", "covered": True})
        episodes.append(r)
    results = {"cards": ruler.score(episodes), "episodes": episodes, "environments": {k: v["why"] for k, v in ruler.ENVIRONMENTS.items()},
               "plant": {}, "ruler": "test", "targets": {}, "sim2real_sha": "abc", "bam_ws_sha": "def", "bundle": "b"}
    roles = {b["config"]["routine"]: (b["config"]["role"], "adversarial" in b["tags"]) for b in hf.records(results)}
    assert roles == {"zach_v1+J1 @ READY": ("routine", False), "zach_v1+J1 FF off @ READY": ("adversarial J1 seed", True)}


def test_a_filmed_j1_home_reports_where_j1_went_from_its_seek_on():
    """routine_media.j1_path: the seek's start, its lowest angle, the highest after the return began (READY's J1 must not overshoot toward
    the clutter's -9 deg envelope), and the peak effort - from the trace's own steps."""
    from sim2real.sim.homing.fullarm_plant import J1, J2
    from sim2real.sim.homing.routine_media import j1_path

    trace = {"joints": [J1, J2], "t": [0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
             "step": ["phase 0", "J1 seeks its stop", "J1 seeks its stop", "J1 back to READY's angle", "J1 back to READY's angle", "claw closes"],
             "link_deg": [[6.0, 0.0], [5.0, 0.0], [-89.97, 0.0], [-40.0, 0.0], [-12.4, 0.0], [-12.7, 0.0]],
             "effort_nm": [[0.0, 0.0], [-2.0, 0.0], [-10.2, 0.0], [3.0, 0.0], [1.0, 0.0], [-1.0, 0.0]]}
    path = j1_path(trace)
    assert path == {"seek_from_deg": 5.0, "lowest_deg": -89.97, "highest_after_return_deg": -12.4, "peak_effort_nm": 10.2, "seek_t_s": 1.0,
                    "back_t_s": 3.0}
    assert j1_path({**trace, "step": ["phase 0"] * 6}) is None


def test_the_rack_entry_point_runs_the_twins_j1_steps_byte_for_byte(plans):
    """j1_rack sends j1_home_sequence's steps; the twin's J1 rows plan the same J1 commands, done-whens, defines, timeouts and names (each twin
    step also holds the other six joints, which on the rack the bus holds), under the same sequence guard - one J1 home, two runners."""
    from sim2real.sim.homing.fullarm_plant import J1
    from sim2real.sim.homing.j1_home import J1_HOME_STEPS, j1_home_sequence

    twin = plans["zach_v1+J1 @ READY"]["sequences"][1]
    steps = {s.name: s for s in twin.steps if s.name in J1_HOME_STEPS}
    seek_ff = next(c for c in steps[J1_HOME_STEPS[0]].commands if c.joint == J1).feedforward_effort
    stop = steps[J1_HOME_STEPS[0]].define_position[J1]
    rack = j1_home_sequence(stop, feedforward_nm=seek_ff)
    assert rack.max_speed == twin.max_speed
    for mine in rack.steps:
        theirs = steps[mine.name]
        assert [c.to_dict() for c in mine.commands] == [c.to_dict() for c in theirs.commands if c.joint == J1]
        assert [d.to_dict() for d in mine.done_when] == [d.to_dict() for d in theirs.done_when]
        assert dict(mine.define_position) == dict(theirs.define_position) and mine.timeout == theirs.timeout


# ---- setup-routines-fixes (2026-12-06): the stock row from READY must not run away ----
# robot_skills' power-on sim, seed 11 (setup-routines-sim run3): from grid cell 19 (READY, W1 +30, W2 -90, W3 0, claw 75, J1 0) the
# stock row tripped the plant's runaway stop - J2 at 91 deg/s in "C1 seeks (J2 pushing)" - with the plant's own offsets too.

STOCK_ROW = "park_first+witness+J1 @ READY"


@slow
@needs_twin
def test_the_stock_row_homes_from_ready_cell_19_without_a_runaway():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 19, "cell": ruler.grid_cells()[19], "environment": "nominal", "rows": [STOCK_ROW]},
                        branch=False)[0]
    assert report["outcome_class"] != "tripped", report["outcome"]
    assert report["outcome_class"] == "homed", report["outcome"]
    ceilings = report["speed_ceiling_deg_s"]
    assert all(report["peak_speed_deg_s"][r] <= ceilings[r] for r in ceilings if ceilings[r]), report["peak_speed_deg_s"]


# ---- homing-from-ready (2026-12-07): a five-bar stall that is not the stops must be refused before the walk, never walked on ----
# Bench start 4 of the lane's 100 READY-neighbourhood starts (seed 20261206): the arm falls onto the belt standing on its claw; J2's first
# seek stalls at J2 -2.7 deg (true) with the limp crank at 111, C1's at 128 - both read as the upper stops (125 / 197.77) - and the walk to
# READY from that frame trips C1 at 90 deg/s at waypoint 6. On its stops the limp crank rests 45.47 deg under C1's stop (the comp's
# limp_rest at J2's stop; 45.45-45.65 measured on six homed starts); here it travelled 17 deg.

BELT_PROP_START = {"name": "READY nbhd 4 (claw props the arm on the belt)", "j2_deg": 68.11437814062758, "c1_deg": 120.78232554572826,
                   "wrist_deg": (63.38, -56.92, -70.92), "claw_deg": 53.48, "knee": -1, "j1_deg": 0.81, "family": "READY nbhd"}


def test_the_five_bar_witness_reads_the_crank_travel_from_its_limp_rest_to_its_stall():
    from sim2real.sim.homing.fullarm_routine import fivebar_witness_error_deg, fivebar_witness_travel_deg

    expected = fivebar_witness_travel_deg()
    assert 45.0 < expected < 46.0
    assert abs(fivebar_witness_error_deg(math.radians(152.31), math.radians(197.77))) < 0.1
    assert abs(fivebar_witness_error_deg(math.radians(111.06), math.radians(128.19)) + 28.3) < 0.2  # the belt-prop start's 17 deg


@slow
@needs_twin
def test_a_five_bar_stall_on_the_belt_is_refused_before_the_walk_not_tripped():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 4, "cell": BELT_PROP_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] in ("homed", "refused"), report["outcome"]
    if report["outcome_class"] == "refused":
        assert "five-bar witness" in report["outcome"], report["outcome"]
    ceilings = report["speed_ceiling_deg_s"]
    assert all(report["peak_speed_deg_s"][r] <= ceilings[r] for r in ceilings if ceilings[r]), report["peak_speed_deg_s"]


HANGING_START = {"name": "READY nbhd 7 (hangs onto the belt, homes)", "j2_deg": 62.68120500643775, "c1_deg": 122.65162397368046,
                 "wrist_deg": (71.1, 43.47, 39.86), "claw_deg": 43.32, "knee": -1, "j1_deg": 4.65, "family": "READY nbhd"}


@slow
@needs_twin
def test_the_witnessed_stock_row_still_homes_a_start_whose_stalls_are_the_stops():
    """The witness adds a phase (the walk to READY); every stall the result relies on must still be found in the phase it was read in
    (the wrist's are in the LAST phase now), so a start the stock row homed stays homed - within the gate, no stall off its stop."""
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 7, "cell": HANGING_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] == "homed", (report["outcome"], report.get("zero_error_deg"))
    assert max(abs(v) for v in report["zero_error_deg"].values() if v is not None) <= ruler.GATE_DEG


# ---- homing-claw-down (2026-12-07): the wrist's park touch and the claw-down starts ----
# The verifier's fresh start 10 (seed 8675309): the arm falls to J2 11 / C1 75, the five-bar homes and walks to READY, then W1's park
# touch (W2 -100, W3 -41) brings the moving finger onto L2 at W1 +121; W1 presses at its 1 N.m cap and pries the 0.3 N.m claw open, so
# it keeps creeping (6-30 deg/s, never under the stall's 0.01 rad/s) until the finger slips off L2 at +143 and W1 springs to 247 deg/s
# (the claw 173, W3 127), past the controller's 3 rad/s guard: an abort, three times the wrist's 86 deg/s ceiling.
PRIED_PARK_START = {"name": "nbhd 10 seed 8675309 (W1's park touch pries the claw open on L2)", "j2_deg": 63.5821251301136,
                    "c1_deg": 123.32787626948613, "wrist_deg": (-60.61, -99.94, -45.91), "claw_deg": 19.89, "knee": -1, "j1_deg": 5.71,
                    "family": "READY nbhd"}
# Bench start 2 (seed 20261206), class X: the arm falls to J2 -26 / C1 43 with L2 hanging plumb and the W2 housing on the belt (claw
# down). J2's + seek swings L1 through straight down, lowering the elbow ~28 mm into the belt: J2 sticks at its cap and the stall fires
# there (J2 -24.6), and in C1's seek the wrist frees and J2 lurches to 176 deg/s.
CLAW_DOWN_START = {"name": "nbhd 2 seed 20261206 (claw down on the belt, class X)", "j2_deg": 67.15803917450272,
                   "c1_deg": 120.14394363496885, "wrist_deg": (-33.58, -76.44, -10.98), "claw_deg": 39.99, "knee": -1, "j1_deg": 1.93,
                   "family": "READY nbhd"}


def _no_joint_over_its_ceiling(report) -> None:
    ceilings = report["speed_ceiling_deg_s"]
    assert all((report["peak_speed_deg_s"][r] or 0.0) <= ceilings[r] for r in ceilings if ceilings[r]), report["peak_speed_deg_s"]


@slow
@needs_twin
def test_a_park_touch_that_pries_the_claw_open_ends_there_and_never_springs_the_wrist():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 10, "cell": PRIED_PARK_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] != "tripped", report["outcome"]
    _no_joint_over_its_ceiling(report)
    assert report["outcome_class"] == "homed", report["outcome"]


@slow
@needs_twin
@pytest.mark.xfail(strict=True, reason="homing lane (2026-12-09): the probe finds the jam and the clearing moves run, but the lift stops "
                                       "on its stall before this housing comes free; the second probe refuses it by name (no trip) - "
                                       "test_a_claw_down_start_the_clearing_frees_homes covers a class-X start the moves free")
def test_a_claw_down_start_homes_without_defining_anything_on_the_belt():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 2, "cell": CLAW_DOWN_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] != "tripped", report["outcome"]
    _no_joint_over_its_ceiling(report)
    assert report["outcome_class"] == "homed", (report["outcome"], report.get("zero_error_deg"))
    assert max(abs(v) for v in report["zero_error_deg"].values() if v is not None) <= ruler.GATE_DEG


def test_the_claw_folded_row_folds_the_claw_off_the_belt_before_l1_passes_straight_down():
    """CLAW_FOLD_WHY: the claw-folded row's five-bar starts with W1's park touch (J2 held, the crank limp), then J2's own seek with W1
    held on the fold, and that is a phase of its own - the rest (J2 backs off its stop, W1 back 135 deg with J2 held, J2's stock seek with
    the wrist braked, C1's seek) runs only after the folded seek's check. Nothing is defined before C1's seek, and the stock seek and its witness are
    unchanged."""
    from sim2real.sim.homing import fullarm_routine as fr
    from sim2real.sim.homing.fullarm_plant import C1, J2, W1, WRIST, arm_prior

    prior = arm_prior()
    for row in ("park_first+witness+J1 @ READY", "zach_v1+J1 @ READY", "zach_v1+table+J1 @ READY", "park_first+witness+table+J1 @ READY"):
        assert not fr.make_row(row).claw_fold, row  # measured worse than the stock five-bar (EXPERIMENTAL_ROWS' note): not the stock rows
    for row in ("park_first+witness+J1 @ READY, claw folded",):
        procedure = fr.make_row(row)
        assert procedure.claw_fold, row
        head = procedure.plan(prior, [])
        names = [s.name for s in head.steps]
        assert names[-2:] == [fr.CLAW_FOLD_STEP, fr.CLAW_FOLDED_LIFT_STEP], names
        by = {s.name: {c.joint: c for c in s.commands} for s in head.steps}
        fold, lift = by[fr.CLAW_FOLD_STEP], by[fr.CLAW_FOLDED_LIFT_STEP]
        assert fold[W1].mode == "move_by" and float(fold[W1].distance) > 0 and fold[J2].mode == "hold" and fold[C1].mode == "limp"
        stock_seek = next(s for s in procedure._fivebar_first.steps if s.name == fr.FIVEBAR_LIMP_SEEK_STEP)
        assert lift[J2].to_dict() == {c.joint: c for c in stock_seek.commands}[J2].to_dict()  # the stock seek, the claw folded
        assert lift[W1].mode == "hold" and lift[C1].mode == "limp"
        assert not any(s.define_position for s in head.steps)
        rest = procedure._fivebar_first
        rest_names = [s.name for s in rest.steps]
        assert rest_names[:2] == [fr.CLAW_BACKOFF_STEP, fr.CLAW_UNTUCK_STEP]
        backoff = {c.joint: c for c in rest.steps[0].commands}
        assert math.degrees(float(backoff[J2].distance)) == pytest.approx(-fr.CLAW_BACKOFF_DEG) and backoff[W1].mode == "hold"
        untuck = {c.joint: c for c in rest.steps[1].commands}
        assert math.degrees(float(untuck[W1].distance)) == pytest.approx(-135.0) and untuck[J2].mode == "hold"
        seek = rest.steps[rest_names.index(fr.FIVEBAR_LIMP_SEEK_STEP)]
        assert all(c.mode == "limp" for c in seek.commands if c.joint in (*WRIST, C1))
        first_define = next(k for k, s in enumerate(rest.steps) if s.define_position)
        assert rest_names[first_define] == fr.FIVEBAR_C1_SEEK_STEP


def test_a_lift_the_claw_holds_back_is_a_named_refusal():
    from sim2real.sim.homing import fullarm_routine as fr
    from sim2real.sim.homing.procedures import HomingRefused

    procedure = fr.make_row("park_first+witness+J1 @ READY, claw folded")
    procedure.notes["claw_fold_refused"] = 1.5
    with pytest.raises(HomingRefused, match="claw fold"):
        procedure.observe(None, [])


# ---- homing (2026-12-08): the five-bar clears the belt before J2's first seek ----
# Seed 20261206's last 17 failures are two rests: class X (claw down, J2 -32..-20, C1 30-46: the W2 housing flat on the belt, J2's seek
# lowers the elbow into it and the jam springs J2 at 91-176 deg/s) and class Y (J2 -6..-3, C1 88-121: the wrist hooked on the belt's near
# edge with the five-bar at its toggle; every five-bar move binds and the witness refuses). Bench start 3 is a class-Y rest.
HOOKED_START = {"name": "nbhd 3 seed 20261206 (wrist hooked on the belt edge, class Y)", "j2_deg": 67.65575361914742,
                "c1_deg": 125.69344076804548, "wrist_deg": (39.66, -104.57, -23.37), "claw_deg": 55.24, "knee": -1, "j1_deg": 3.05,
                "family": "READY nbhd"}


def test_the_stock_j1_rows_clear_the_belt_only_when_j2s_first_seek_jams():
    """BELT_CLEAR_WHY / BELT_PROBE_WHY (review 2026-12-09: clearing on every start flung the braked wrist on starts the stock row
    homed cleanly): phase 0 of the four J1 @ READY rows is first only the stock limp-crank J2 seek as a probe, ending also where J2
    presses its cap and cannot keep half its pace (a jam ends there, never springs), nothing defined. Then, when the probe carried J2
    BELT_JAM_TRAVEL_DEG or more, the stock five-bar exactly as before; when it carried J2 less (the belt holds the arm), the
    belt-clearing moves first - J1 tilts toward its seek side ending on a J1 stall, J2 -20 deg at 4 N.m with C1 -50, J1 tilts again
    with C1 held - and then the stock five-bar. The witness's limp-crank seek and the C1 seek are unchanged in both."""
    from robot_msgs.control import Stall

    from sim2real.sim.homing import fullarm_routine as fr
    from sim2real.sim.homing.fullarm_plant import C1, J1, J2, arm_prior
    from sim2real.sim.homing.j1_home import J1_STOP_SIDE

    prior = arm_prior()
    stock = fr.make_row("park_first+witness+J1 @ READY", belt_clear=False)
    stock_first = stock.plan(prior, [])
    for row in ("park_first+witness+J1 @ READY", "zach_v1+J1 @ READY", "zach_v1+table+J1 @ READY", "park_first+witness+table+J1 @ READY"):
        procedure = fr.make_row(row)
        probe = procedure.plan(prior, [])
        names = [s.name for s in probe.steps]
        assert names[-1] == fr.BELT_PROBE_STEP, (row, names)
        assert not any(s.define_position for s in probe.steps)
        probe_seek = probe.steps[-1]
        stock_seek = next(s for s in stock_first.steps if s.name == fr.FIVEBAR_LIMP_SEEK_STEP)
        stock_cmds = {c.joint: c.to_dict() for c in stock_seek.commands}
        probe_cmds = {c.joint: c.to_dict() for c in probe_seek.commands}
        assert probe_cmds[J2] == {**stock_cmds[J2], "max_effort": fr.BELT_PROBE_CAP_NM}
        assert {j: v for j, v in probe_cmds.items() if j != J2} == {j: v for j, v in stock_cmds.items() if j != J2}
        jam = [d for d in probe_seek.done_when if isinstance(d, Stall) and d.joint == J2 and d.speed > 0.01]
        assert jam and jam[0].speed == pytest.approx(0.5 * float({c.joint: c for c in stock_seek.commands}[J2].speed))
        plain, cleared = procedure._fivebar_first, procedure._fivebar_clear
        assert [s.name for s in cleared.steps][-2:] == [fr.BELT_PROBE_AGAIN_STEP, fr.BELT_J1_BACK_STEP]
        again = {c.joint: c for c in cleared.steps[-2].commands}[J2]
        assert math.degrees(float(again.distance)) == pytest.approx(fr.BELT_PROBE_AGAIN_DEG)  # bounded: past straight down, no further
        assert {c.joint: c for c in cleared.steps[-1].commands}[J1].mode == "position"
        stock_names = [s.name for s in stock_first.steps]
        # not jammed: the stock five-bar from its J2 re-hold on ('J1 holds' lets J2 go limp: off the stop the probe reached)
        assert [s.name for s in plain.steps] == stock_names[stock_names.index(fr.FIVEBAR_LIMP_SEEK_STEP) - 1:]
        assert all(c.mode != "limp" for s in (plain.steps[0], cleared.steps[0]) for c in s.commands if c.joint == J2)
        cnames = [s.name for s in cleared.steps]
        at = cnames.index(fr.BELT_CLEAR_TILT_STEP)
        assert cnames[at:at + 3] == [fr.BELT_CLEAR_TILT_STEP, fr.BELT_CLEAR_LIFT_STEP, fr.BELT_CLEAR_TILT_AGAIN_STEP], cnames
        by = {s.name: {c.joint: c for c in s.commands} for s in cleared.steps}
        for tilt in (fr.BELT_CLEAR_TILT_STEP, fr.BELT_CLEAR_TILT_AGAIN_STEP):
            j1 = by[tilt][J1]
            assert j1.mode == "move_by" and math.copysign(1, float(j1.distance)) == J1_STOP_SIDE, row
            step = next(s for s in cleared.steps if s.name == tilt)
            assert any(isinstance(d, Stall) and d.joint == J1 for d in step.done_when), "a J1 tilt the belt holds must end, never spring"
        assert by[fr.BELT_CLEAR_TILT_AGAIN_STEP][C1].mode == "hold"
        lift = by[fr.BELT_CLEAR_LIFT_STEP]
        assert math.degrees(float(lift[J2].distance)) == pytest.approx(-fr.BELT_CLEAR_LIFT_J2_DEG)
        assert math.degrees(float(lift[C1].distance)) == pytest.approx(-fr.BELT_CLEAR_LIFT_C1_DEG)
        assert float(lift[J2].max_effort) == pytest.approx(fr.BELT_CLEAR_LIFT_J2_CAP_NM)
        assert not any(s.define_position for s in cleared.steps)
        plain_names = [s.name for s in plain.steps]
        assert not any(s.define_position for s in plain.steps[:plain_names.index(fr.FIVEBAR_C1_SEEK_STEP)])
        assert {c.joint: c for c in plain.steps[plain_names.index(fr.FIVEBAR_LIMP_SEEK_STEP)].commands}[C1].mode == "limp"
    assert not fr.make_row("park_first+witness+J1 @ READY, claw folded").belt_clear


def test_the_probe_reads_a_jam_from_how_far_it_carried_j2():
    from sim2real.sim.homing import fullarm_routine as fr

    procedure = fr.make_row("park_first+witness+J1 @ READY")
    assert procedure._jammed_travel(math.radians(fr.BELT_JAM_TRAVEL_DEG - 1.0)) is True
    assert procedure._jammed_travel(math.radians(fr.BELT_JAM_TRAVEL_DEG + 1.0)) is False


@slow
@needs_twin
def test_a_start_hooked_on_the_belt_edge_homes_and_nothing_springs():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 3, "cell": HOOKED_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] != "tripped", report["outcome"]
    _no_joint_over_its_ceiling(report)
    assert report["outcome_class"] == "homed", (report["outcome"], report.get("zero_error_deg"))
    assert max(abs(v) for v in report["zero_error_deg"].values() if v is not None) <= ruler.GATE_DEG


def test_an_arm_the_belt_still_holds_after_the_clearing_moves_is_a_named_refusal():
    from sim2real.sim.homing import fullarm_routine as fr
    from sim2real.sim.homing.procedures import HomingRefused

    procedure = fr.make_row("park_first+witness+J1 @ READY")
    procedure.notes["belt_still_jammed"] = 2.5
    with pytest.raises(HomingRefused, match="belt clear"):
        procedure.observe(None, [])


# Bench start 1 (seed 20261206), class X: claw down at J2 -25.5 / C1 41.7 with the W3 housing on the belt; the stock row sprang J2 to
# 121 deg/s in its first seek. The probe stops on the jam, the clearing moves free it, and it homes.
CLAW_DOWN_FREED_START = {"name": "nbhd 1 seed 20261206 (claw down on the belt, class X, freed)", "j2_deg": 66.1723611823117,
                         "c1_deg": 121.6992696532234, "wrist_deg": (28.4, -129.1, 61.83), "claw_deg": 61.65, "knee": -1, "j1_deg": 5.41,
                         "family": "READY nbhd"}


@slow
@needs_twin
def test_a_claw_down_start_the_clearing_frees_homes():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 1, "cell": CLAW_DOWN_FREED_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] != "tripped", report["outcome"]
    _no_joint_over_its_ceiling(report)
    assert report["outcome_class"] == "homed", (report["outcome"], report.get("zero_error_deg"))
    assert max(abs(v) for v in report["zero_error_deg"].values() if v is not None) <= ruler.GATE_DEG


# ---- homing (2026-12-09): the twin's stop boxes are never coplanar with their partner ----
# Seed 20261207 start 48: the claw rested on its open stop (77.09 deg) and, one physics substep into phase 1's hold, MuJoCo's box-box
# collider reported the claw's stop pair 6 mm deep (a 3 x 3 x 1.5 mm pair: an impossible depth) and pushed the 37 g finger with 2087 N -
# 510 deg/s, the controller's guard aborted. The pair's two boxes sat face-to-face with their edges aligned, the collider's degenerate case.
# The same holds for every stop pair the cad2robot export writes (all boxes, moving and fixed in the same orientation).


@needs_twin
def test_no_stop_box_sits_in_its_partners_orientation():
    """Two frames that differ only by a turn about the hinge give the hinge axis the same coordinates; every moving stop box must be
    skewed off that by STOP_BOX_SKEW_DEG, so its faces are never coplanar with its partner's when the joint reaches the stop."""
    import mujoco
    import numpy as np

    from sim2real.sim.homing import fullarm_plant as fp
    from sim2real.sim.homing import routine_check as rc

    plant = fp.FullArmHomingPlant(**rc.plant_kwargs("nominal"))
    model = plant.rig.model
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    names = [model.geom(g).name or "" for g in range(model.ngeom)]
    pairs = [(g, names.index(n.replace("_moving", "_fixed"))) for g, n in enumerate(names)
             if n.startswith("stopprim_") and n.endswith("_moving") and n.replace("_moving", "_fixed") in names]
    assert len(pairs) >= 12, pairs
    for moving, fixed in pairs:
        joint = model.joint(names[moving][len("stopprim_"):].rsplit("_", 2)[0]).id
        hinge = data.xaxis[joint]
        in_moving = data.geom_xmat[moving].reshape(3, 3).T @ hinge
        in_fixed = data.geom_xmat[fixed].reshape(3, 3).T @ hinge
        skew = math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(in_moving, in_fixed))))))
        assert skew == pytest.approx(fp.STOP_BOX_SKEW_DEG, abs=0.05), (names[moving], skew)


@needs_twin
def test_construction_order_never_changes_the_twins_stop_geometry():
    """homing-fixes (2026-12-09, adversarial review): the skew was applied inside FullArmHomingPlant's constructor to the per-process
    cached rig, so ``fullarm_plant.build_rig().model`` - the nominal copy conveyor_cell_sim.py and test_belt_plane.py read - had
    unskewed stop boxes when read before any plant was built and skewed ones after. Every build of the contact twin is skewed, so the
    geometry is the same whichever comes first."""
    import numpy as np

    from sim2real.sim.homing import fullarm_plant as fp
    from sim2real.sim.homing import routine_check as rc

    def fresh():
        fp._RIGS.clear()

    def stops(model):
        return np.array([model.geom_quat[g] for g in range(model.ngeom) if (model.geom(g).name or "").startswith("stopprim_")])

    fresh()
    copy_first = stops(fp.build_rig().model).copy()       # the conveyor sims' nominal copy, read before any plant
    plant = fp.FullArmHomingPlant(**rc.plant_kwargs("nominal"))
    copy_after = stops(fp.build_rig().model).copy()
    fresh()
    plant_first = stops(fp.FullArmHomingPlant(**rc.plant_kwargs("nominal")).rig.model).copy()
    fresh()
    assert np.array_equal(copy_first, copy_after), "building a plant changed the nominal copy's stop boxes"
    assert np.array_equal(copy_first, plant_first), "the nominal copy read first differs from a plant's"
    assert np.array_equal(copy_first, stops(plant.rig.model))


@needs_twin
def test_skewing_the_stop_boxes_twice_is_refused_and_changes_nothing():
    """homing-fixes round 2: build_rig skews its model once; a second skew_stop_boxes on the same model would turn every box
    another degree (2 deg, the stops moved) - it must refuse, before touching anything."""
    import numpy as np

    from sim2real.sim.homing import fullarm_plant as fp

    model = fp.build_rig().model
    before = model.geom_quat.copy()
    with pytest.raises(ValueError, match="already"):
        fp.skew_stop_boxes(model)
    assert np.array_equal(model.geom_quat, before)


CLAW_AT_OPEN_STOP_START = {"name": "nbhd 48 seed 20261207 (the claw rests on its open stop into phase 1)", "j2_deg": 62.88728137996111,
                           "c1_deg": 121.77892700048442, "wrist_deg": (-137.99, -39.6, 42.95), "claw_deg": 43.57, "knee": -1, "j1_deg": 3.05,
                           "family": "READY nbhd"}


@slow
@needs_twin
def test_a_claw_held_on_its_open_stop_never_pops():
    from sim2real.sim.homing import routine_check as rc

    report = rc.run_job({"cell_index": 48, "cell": CLAW_AT_OPEN_STOP_START, "environment": "nominal", "rows": [STOCK_ROW]}, branch=False)[0]
    assert report["outcome_class"] != "tripped", report["outcome"]
    _no_joint_over_its_ceiling(report)
    assert report["outcome_class"] == "homed", (report["outcome"], report.get("zero_error_deg"))
    assert max(abs(v) for v in report["zero_error_deg"].values() if v is not None) <= ruler.GATE_DEG
