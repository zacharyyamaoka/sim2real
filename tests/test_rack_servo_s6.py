"""S6 (T1 T2 T5 T6) on the rack's four servo slots by the fixture-free encoder replay (rack lane rack-s6, 2026-12-12).

What it must prove (the coordinator's brief):
- wiring: only when pinned ($SIM2REAL_REPLAY_TWIN), each slot's S6 is answered by the replay runner on that slot's OWN station()
  (its CAN id, unit, gains, drive, stops), credited to the deployment-db roster's unit; without the pin nothing changes;
- every seed run is scored and reported, and every seed counts (one seed's T2 fail fails S6, never the best seed);
- T5 reads not_run "no gear stiffness on record; the D405 can't resolve it (sim2real 2eeead4)", T6 not_run unless a non-fixture
  drive-gain measurement exists: S6 is partial at best;
- the must-fail control: the slot's S6 fault (the twin's friction x4) turns that slot's S6 red, and only that slot's (isolation);
- the slot's own servo deployment (one-dof-test-rack/<slot>) routes S6 to the slot and files under the slot's unit, never a pendulum's;
- the replay module: the procedure is used only when every SHA256 matches; the feed-forward folds into the PD exactly; repeat groups
  recorded before the twin's adoption are never scored.
"""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from sim2real.hardware import pendulum_acceptance as PA
from sim2real.hardware import rack_servo_replay as R
from sim2real.hardware.rack_slot_twins import SLOT_TWINS

SLOTS = {"shoulder_free": (12, "3beb3655"), "shoulder_hardstop": (13, "2c4971e7"), "wrist_free": (14, "c3414184"),
         "wrist_hardstop": (1, "32bb145a")}
PROVISIONAL = "replay procedure bench-recorded-pid-0xCAlj (archive, sha256-verified), not on a public branch"


def _facts(floor=0.5, twin=0.6, repeats=5):
    return {"floor": {"kind": "repeats", "repeats": repeats, "mrad": floor, "groups": 3}, "twin_mrad": twin,
            "class_ratio": {"f0.2": twin / floor, "f1": twin / floor}, "groups": []}


def _raw(slot, ratios=(1.2, 1.2), x4=4.0, *, friction_scale=1.0):
    """unit_s6's shape for a stub: one row per seed; friction x4 multiplies the twin error by `x4`."""
    per_seed = []
    for seed, ratio in enumerate(ratios):
        twin = 0.5 * ratio * (x4 if friction_scale == 4.0 else 1.0)
        per_seed.append({"seed": seed, "facts": _facts(0.5, twin), "ratio": twin / 0.5, "friction_x4_ratio": ratio * x4,
                         "training": [f"play{seed}"], "training_rms_mrad": 0.3, "twin": {"source": "stub"}})
    return {"procedure": {"folder": "/stub", "sha256": dict(R.PROCEDURE_SHA256)}, "station": slot, "per_seed": per_seed,
            "excluded": {}, "plays": 100, "repeat_groups": 3, "limits": list(R.LIMITS), "friction_scale": friction_scale}


def _pinned(monkeypatch, raw=_raw, seeds=(0, 1)):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.setenv("SIM2REAL_REPLAY_TWIN", json.dumps({"seeds": list(seeds), "provisional": PROVISIONAL}))
    calls = []

    def run(slot, st, *, friction_scale=1.0):
        calls.append((slot, st, friction_scale))
        return raw(slot, friction_scale=friction_scale)
    monkeypatch.setattr(PA, "replay_s6_runner", lambda pin: run)
    return calls


def test_without_the_replay_pin_s6_stays_no_fitted_mechanical_twin(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.delenv("SIM2REAL_REPLAY_TWIN", raising=False)
    monkeypatch.setattr(PA, "replay_s6_runner", lambda pin: pytest.fail("no pin: the replay must not run"))
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in SLOTS:
        out = robot.run_gate(f"{slot}.S6")
        assert out["status"] == "not_run" and PA.NO_MECHANICAL_TWIN in out["evidence"]["reason"]


def test_a_pinned_replay_answers_each_slot_on_its_own_station_partial_at_best(monkeypatch):
    calls = _pinned(monkeypatch)
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot, (can_id, uuid) in SLOTS.items():
        out = robot.run_gate(f"{slot}.S6")
        assert out["status"] == "partial", (slot, out)
        ev = out["evidence"]
        assert ev["provisional"] == PROVISIONAL and ev["roster_unit"] == f"moteus:{uuid}"
        assert [r["seed"] for r in ev["per_seed"]] == [0, 1]
        assert all(r["T1"] == "pass" and r["T2"] == "pass" and r["T5"] == "not_run" and r["T6"] == "not_run" for r in ev["per_seed"])
        assert ev["T5"] == R.T5_NOT_RUN == "no gear stiffness on record; the D405 can't resolve it (sim2real 2eeead4)"
        assert "non-fixture" in ev["T6"] and ev["fixture_credit"] is False
        named = {m["name"]: m["outcome"] for m in out["measurements"]}
        assert named[f"{slot}: station unit == deployment-db roster"] == "pass"
        assert named["T5 encoder-blind terms"] == "not_run" and named["T6 drive gain"] == "not_run"
        assert named["seed 0: T1 floor"] == "pass" and named["seed 1: T2 fidelity"] == "pass"
    # each slot's own station(): its CAN id, unit, gains, drive and stops, never another station's
    assert [c[0] for c in calls] == list(SLOTS) and all(f == 1.0 for *_, f in calls)
    for slot, st, _ in calls:
        own = PA.station(slot)
        assert st == own and st.can_id == SLOTS[slot][0] and st.unit == f"moteus:{SLOTS[slot][1]}"
        assert st.torque_scale == SLOT_TWINS[slot]["torque_scale"] and st.kp == SLOT_TWINS[slot]["board"]["kp"]


def test_every_seed_counts_one_seeds_t2_fail_fails_s6(monkeypatch):
    _pinned(monkeypatch, raw=lambda slot, friction_scale=1.0: _raw(slot, ratios=(1.2, 1.6, 1.1), friction_scale=friction_scale),
            seeds=(0, 1, 2))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_free.S6")
    assert out["status"] == "fail"
    assert [(r["seed"], r["T2"]) for r in out["evidence"]["per_seed"]] == [(0, "pass"), (1, "fail"), (2, "pass")]


def test_a_class_over_two_fails_t2_even_when_the_pooled_ratio_passes(monkeypatch):
    def raw(slot, friction_scale=1.0):
        out = _raw(slot, ratios=(1.2,))
        out["per_seed"][0]["facts"]["class_ratio"] = {"f0.2": 0.8, "f1": 2.4}
        return out
    _pinned(monkeypatch, raw=raw, seeds=(0,))
    assert PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_free.S6")["status"] == "fail"


def test_fewer_than_five_repeats_fails_t1(monkeypatch):
    def raw(slot, friction_scale=1.0):
        out = _raw(slot, ratios=(1.2,))
        out["per_seed"][0]["facts"]["floor"]["repeats"] = 4
        return out
    _pinned(monkeypatch, raw=raw, seeds=(0,))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_hardstop.S6")
    assert out["status"] == "fail" and out["evidence"]["per_seed"][0]["T1"] == "fail"


@pytest.mark.parametrize("faulted", list(SLOTS))
def test_friction_x4_turns_only_that_slots_s6_red(faulted, monkeypatch):
    calls = _pinned(monkeypatch)
    robot = PA.driver("one-dof-test-rack", "twin", faults=[f"{faulted}.S6"])
    for slot in SLOTS:
        out = robot.run_gate(f"{slot}.S6")
        assert out["status"] == ("fail" if slot == faulted else "partial"), (slot, out)
        assert out["evidence"]["friction_scale"] == (4.0 if slot == faulted else 1.0)
    assert [(c[0], c[2]) for c in calls] == [(s, 4.0 if s == faulted else 1.0) for s in SLOTS]


def test_the_runner_without_data_or_a_failing_procedure_reads_not_run(monkeypatch):
    def raw(slot, friction_scale=1.0):
        return {**_raw(slot), "per_seed": [], "reason": "no same-input repeat group recorded after the twin's adoption"}
    _pinned(monkeypatch, raw=raw)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_hardstop.S6")
    assert out["status"] == "not_run" and "after the twin's adoption" in out["evidence"]["reason"]

    def broken(slot, friction_scale=1.0):
        raise R.ProcedureMismatch("motion_fit.py: sha256 0000, not the procedure's 345e")
    _pinned(monkeypatch, raw=broken)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_hardstop.S6")
    assert out["status"] == "not_run" and "ProcedureMismatch" in out["evidence"]["reason"]


@pytest.mark.parametrize("slot", list(SLOTS))
def test_the_slots_own_servo_deployment_routes_s6_to_the_slot_and_files_under_its_unit(slot, monkeypatch):
    calls = _pinned(monkeypatch)
    robot = PA.driver(f"one-dof-test-rack/{slot}", "twin")
    out = robot.run_gate("S6")
    assert out["status"] == "partial" and calls[0][0] == slot and calls[0][1] == PA.station(slot)
    assert robot.unit()["serial"] == f"moteus:{SLOTS[slot][1]}"
    assert PA.default_model(f"one-dof-test-rack/{slot}") == "servo"
    assert PA.default_model("one-dof-test-rack") == "pendulum_rack" and PA.default_model("pendulum_can11/servo") == "servo"
    assert PA.default_model("pendulum_can11") == "pendulum"


def test_judge_servo_gates_reads_not_run_only_where_the_evaluator_did_not_run():
    facts = _facts(0.5, 0.6)
    out = PA.judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), 3.6, not_run={"T5": R.T5_NOT_RUN, "T6": R.T6_NOT_RUN, "T2": "never"})
    named = {m["name"]: m["outcome"] for m in out["measurements"]}
    assert named["T5 encoder-blind terms"] == "not_run" and named["T6 drive gain"] == "not_run"
    assert named["T2 fidelity"] == "pass"  # a gate the evaluator did score keeps its outcome
    assert out["status"] == "partial" and out["evidence"]["T5"]["not_run"] == R.T5_NOT_RUN
    assert PA.judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), 3.6)["status"] == "fail"  # unchanged without the mapping


# ---- the replay module -----------------------------------------------------------------------------------------------------------
def test_the_procedure_is_used_only_when_every_sha256_matches(tmp_path):
    for name in R.PROCEDURE_SHA256:
        (tmp_path / name).write_text("not the procedure")
    with pytest.raises(R.ProcedureMismatch):
        R.verify_procedure(tmp_path)
    with pytest.raises(R.ProcedureMismatch):
        R.verify_procedure(tmp_path / "missing")


def _play(**kw):
    n = 50
    t = np.arange(n) * 0.01
    plan = dict(q_target=np.linspace(0.1, 0.25, n), qd_target=np.full(n, 0.15 / 0.49), ff_nm=np.linspace(-0.05, 0.05, n))
    # the sent command differs from the plan (a send-time run): the replay must play what was sent
    sent = dict(t_cmd=t - 0.00025, q_cmd=plan["q_target"] + 0.004, qd_cmd=plan["qd_target"] * 1.1, ff_cmd=plan["ff_nm"] + 0.01)
    base = dict(round=7, session="s", file="f.npz", split="repeat", trajectory="can14_f0.2_repeat", rung="f0.2", start_utc=2e9, t=t,
                q=np.linspace(0.1, 0.2, n), **plan, **sent, as_sent=True, kp_scale=2.0, kd_scale=0.744, cap_nm=2.7, tape_tick=10)
    base.update(kw)
    return R.Play(**base)


def test_the_sent_command_and_its_feed_forward_fold_into_the_pd_exactly():
    # changed after it first ran (2026-12-12): the runs from round 4 on log their sent commands (t_cmd q_cmd qd_cmd ff_cmd), which
    # differ from the plan columns by up to 7 mrad; the replay plays those (pendulum_twin.as_sent), so the check is on them
    play = _play()
    drive = R.Drive(75 / math.tau, 1 / math.tau, 1.17)
    cmd = R.commands(play, drive)
    origin = play.t_cmd[0]
    i = 200  # a control step between sends 4 and 5
    tick = int(np.searchsorted(play.t_cmd - origin, i * R.CONTROL_DT, side="right") - 1)
    x, v = 0.03, 0.2  # any encoder state (play frame)
    target = play.q_cmd[tick] + play.qd_cmd[tick] * (i * R.CONTROL_DT - (play.t_cmd[tick] - origin)) - play.q[0]
    board = drive.kp_nm_rad * play.kp_scale * (target - x) + drive.kd_nm_s_rad * play.kd_scale * (play.qd_cmd[tick] - v) + play.ff_cmd[tick]
    replayed = cmd.kp * (cmd.position[i] - x) + cmd.kd * (cmd.velocity[i] - v)
    assert replayed == pytest.approx(drive.torque_scale * board, rel=1e-12)
    assert cmd.cap == pytest.approx(2.7 * 1.17) and cmd.rows[0] == 1 and cmd.rows[-1] == round((0.49 + 0.00025) / R.CONTROL_DT)


def test_repeat_groups_before_the_twins_adoption_are_never_scored():
    early = [_play(session="r5", start_utc=100.0) for _ in range(5)]
    late = [_play(session="r7", start_utc=300.0) for _ in range(5)]
    lone = [_play(session="r8", start_utc=400.0)] + [_play(session="r9", start_utc=500.0) for _ in range(4)]  # under T1's 5
    held = [_play(session="r7", start_utc=300.0, split="held_out", trajectory="can14_f0.2_held_out_7000")]
    groups, before = R.repeat_groups(early + late + lone + held, after_utc=200.0)
    assert before == 1 and len(groups) == 1 and all(p.session == "r7" and p.split == "repeat" for p in groups[0])


def test_friction_x4_scales_every_friction_term_and_nothing_else():
    twin = R.ReplayTwin(1e-3, 1e-4, 0.05, 0.005, 0.001, 0.004, 64.0, source="x")
    x4 = twin.with_friction(4.0)
    assert (x4.rotor_coulomb_nm, x4.output_coulomb_nm, x4.viscous_nm_s_rad) == (0.2, 0.02, 0.004)
    assert (x4.rotor_inertia_kg_m2, x4.output_inertia_kg_m2, x4.gap_rad, x4.stiffness_nm_rad) == (1e-3, 1e-4, 0.004, 64.0)


def test_the_prior_is_the_stations_november_twin_never_can16s():
    for slot in SLOTS:
        st = PA.station(slot)
        prior = R.prior_of(st)
        assert prior.rotor_inertia_kg_m2 + prior.output_inertia_kg_m2 == pytest.approx(st.inertia_kg_m2)
        assert prior.rotor_coulomb_nm + prior.output_coulomb_nm == pytest.approx(st.coulomb_nm)
        assert st.twin_json.split("/")[-1].removesuffix(".json") in prior.source


def test_a_slots_filed_s6_is_read_by_the_rack_through_the_slots_unit(tmp_path, monkeypatch):
    """The filing path end to end: `run one-dof-test-rack/<slot> --only S6` saves the unit's result (mode twin, the slot's serial),
    and the rack's own run reads each servo slot's S6 from it (robot_skills' isolated read through the slot's installed unit)."""
    from robot_skills.tasks.acceptance import run_acceptance_test

    import robot_bt.session as session

    _pinned(monkeypatch)
    monkeypatch.setenv("ROBOT_ACCEPTANCE", str(tmp_path / "acceptance"))
    monkeypatch.setattr(session, "STATE_ROOT", tmp_path / "bt")
    for slot in SLOTS:
        result = run_acceptance_test((f"one-dof-test-rack/{slot}", "servo"), robot=PA.driver(f"one-dof-test-rack/{slot}", "twin"),
                                     only=("S6",))
        s6, = [g for g in result.gates if g.id == "S6"]
        assert s6.status == "partial" and result.unit["serial"] == f"moteus:{SLOTS[slot][1]}" and result.mode == "twin"
        saved = json.loads((tmp_path / "acceptance" / "one-dof-test-rack" / slot / "latest.json").read_text())
        assert saved["unit"]["serial"] == f"moteus:{SLOTS[slot][1]}"
    # the rack's tree has no S6 of its own to tick (every slot's S6 is isolated: read from the unit's result in any rack run)
    rack = run_acceptance_test(("one-dof-test-rack", "pendulum_rack"), robot=PA.driver("one-dof-test-rack", "twin"), only=("S1",), save=False)
    for slot in SLOTS:
        gate, = [g for g in rack.gates if g.id == f"{slot}.S6"]
        assert gate.status == "partial", (slot, gate.evidence)
        assert gate.evidence["from"] == f"one-dof-test-rack/{slot}" and gate.evidence["serial"] == f"moteus:{SLOTS[slot][1]}"


@pytest.mark.parametrize("slot, board", [("shoulder_free", [None, None]), ("shoulder_hardstop", [-0.2185, 5.7854]),
                                         ("wrist_free", [None, None]), ("wrist_hardstop", [-3.1166, 2.7374])])
def test_the_runner_checks_stop_clearance_in_the_board_frame_with_the_origin(slot, board, monkeypatch):
    """The recorded encoder is the BOARD frame; CAN 13's joint frame has an origin (-0.2185 rad), so its joint stops (-6.0039, 0.0) times
    the sign are not where the bolt is. A first real run excluded 259 of CAN 13's plays as 'at the stop' at board 0.0 for that."""
    seen = {}

    def unit_s6(st, seeds, **kw):
        seen.update(kw, st=st)
        return {"per_seed": []}
    monkeypatch.setattr(R, "unit_s6", unit_s6)
    PA.replay_s6_runner(PA.ReplayTwinPin((0,)))(slot, PA.station(slot))
    assert seen["stops_board_rad"] == board == SLOT_TWINS[slot]["stops_board_rad"]


def test_load_plays_refuses_to_guess_a_board_frame_stop():
    st = PA.station("shoulder_hardstop")
    with pytest.raises(ValueError):
        R.load_plays_uncached(st, root=R.DATA_ROOT, rounds=(), stops_board_rad=None)
