"""The five-bar pilot boards' unit-twin S6: each board on its own record, bench_rotor_m2's recipe rebound per board, controls per drive.

The end-to-end draw needs bam_rack_twin (drive_gain, backlash): run it from that venv, as bench_rotor_m2's own tests are.
"""

from __future__ import annotations

import importlib.util
import json
import math

import pytest

from sim2real.hardware import fivebar_unit_s6 as s6

RECORD = {
    "bam-fb-arm": {"components": [{"id": "can14", "can_id": 14, "moteus_config": {
        "kp": 75.0, "ki": 0.0, "kd": 0.75, "rotor_to_output_ratio": 0.1, "max_current_A": 2.0, "Kv": 157.474, "source": "test"}}]},
    "fivebar-bench": {"components": [{"id": "can12", "can_id": 12, "moteus_config": {
        "kp": 144.0, "ki": 0.0, "kd": 8.0, "rotor_to_output_ratio": 0.1, "max_current_A": 22.768, "Kv": 104.607, "source": "test"}}]},
}
HARDWARE = {
    "w1": 'PartUse("steadywin-gim4305-10", "motor")\nJOINT = ComponentSpec("w1", can_id=14)\nsettings={"period_s": 0.02, "cap_nm": 3.47},',
    "j2": 'PartUse("jmc-60asm400-5-1024c", "motor")\nJOINT = ComponentSpec("j2", can_id=12)\nsettings={"period_s": 0.02, "cap_nm": 18.0},',
}


def fake_show(path: str) -> str:
    for unit, record_path in s6.RECORDS.items():
        if path == record_path:
            return json.dumps(RECORD[unit])
    for joint, text in HARDWARE.items():
        if path == s6.HARDWARE.format(joint=joint):
            return text
    raise FileNotFoundError(path)


def test_a_board_is_read_from_its_own_record():
    w1, j2 = s6.board("w1", show=fake_show), s6.board("j2", show=fake_show)
    assert (w1.unit, w1.can_id, w1.servo_type) == ("bam-fb-arm", 14, s6.GIM4305)
    assert w1.kp_nm_rad == pytest.approx(75.0 / (2 * math.pi)) and w1.kd_nm_s_rad == pytest.approx(0.75 / (2 * math.pi))
    # the c1's 2 A x 8.27 / Kv x 10 binds under the GIM's 3.47 N.m cap of record
    assert w1.drive_cap_nm == pytest.approx(2.0 * 8.27 / 157.474 * 10.0) and w1.drive_cap_nm < w1.cap_nm
    assert (j2.unit, j2.can_id, j2.servo_type) == ("fivebar-bench", 12, s6.JMC60_AD60)
    assert j2.kp_nm_rad == pytest.approx(144.0 / (2 * math.pi)) and j2.kd_nm_s_rad == pytest.approx(8.0 / (2 * math.pi))
    assert j2.drive_cap_nm == pytest.approx(min(18.0, 22.768 * 8.27 / 104.607 * 10.0))


def test_a_board_whose_folder_and_record_disagree_on_the_can_id_is_refused():
    def wrong(path):
        return fake_show(path).replace("can_id=14", "can_id=15") if path.endswith("w1/hardware.py") else fake_show(path)

    with pytest.raises(ValueError, match="CAN"):
        s6.board("w1", show=wrong)


def test_the_recipe_copy_runs_the_boards_loop_and_leaves_the_shared_recipe_alone():
    shared = pytest.importorskip("sim2real.hardware.bench_rotor_m2")
    j2 = s6.board("j2", show=fake_show)
    copy = s6.recipe_for(j2)
    assert copy is not shared
    # WHY this test: Plant.run binds kp / kd as keyword defaults; a copy that rebinds only the constants runs the bench's PD
    assert copy.Plant.run.__kwdefaults__["kp"] == pytest.approx(j2.kp_nm_rad)
    assert copy.Plant.run.__kwdefaults__["kd"] == pytest.approx(j2.kd_nm_s_rad)
    assert (copy.KP, copy.CAP_NM, copy.RATIO, copy.MASS_KG) == (j2.kp_nm_rad, j2.drive_cap_nm, 10.0, s6.JMC60_AD60.mass_kg)
    assert shared.KP == 2.0 and shared.Plant.run.__kwdefaults__["kp"] == 2.0 and shared.CAP_NM == 0.25
    truth = copy.draw_truth(0)
    lo, hi = s6.JMC60_AD60.draws["stiffness_nm_rad"]
    assert lo <= truth.stiffness_nm_rad <= hi and truth == copy.draw_truth(0) and truth != copy.draw_truth(1)


def _row(board, seed, status="pass", t2_caught=True, t5_caught=True):
    gates = {g: {"status": "pass" if status in ("pass", "partial") else "fail"} for g in ("T1", "T2")}
    for gid in ("T5", "T6"):
        gates[gid] = {"status": "pass" if status == "pass" else "not_run" if status == "partial" else "fail"}
    return {"board": board, "seed": seed, "status": status, "unit_gates": gates,
            "controls": {"T2-friction-x4": {"drives": [board], "caught": t2_caught}},
            "stiffness_study": {"truth_check": {"planted_inside_ci": True, "error_pct": 1.0},
                                "T5-no-load": {"caught": t5_caught, "T5": "pass" if not t5_caught else "partial",
                                               "stiffness_nm_rad": 50.0, "stiffness_ci95_nm_rad": [10.0, 90.0]}}}


def test_a_blind_required_control_fails_the_board_and_the_stiffness_study_is_reported_apart():
    w1 = s6.board("w1", show=fake_show)
    partial = s6.board_answer("w1", [_row("w1", 0, "partial"), _row("w1", 1, "partial", t5_caught=False)], w1)
    assert partial["status"] == "partial"
    assert partial["stiffness_study"]["no_load_caught"] == {"caught_draws": 1, "draws": 2, "missed": [
        {"seed": 1, "T5": "pass", "stiffness_nm_rad": 50.0, "stiffness_ci95_nm_rad": [10.0, 90.0]}]}
    assert partial["stiffness_study"]["planted_inside_ci"] == 2
    assert s6.board_answer("w1", [_row("w1", 0), _row("w1", 1)], w1)["status"] == "pass"
    blind = s6.board_answer("w1", [_row("w1", 0, "partial"), _row("w1", 1, "partial", t2_caught=False)], w1)
    assert blind["status"] == "fail" and blind["controls_not_caught"] == ["T2-friction-x4"]
    assert s6.board_answer("w1", [_row("w1", 0, "partial"), _row("w1", 1, status="fail")], w1)["status"] == "fail"
    with pytest.raises(ValueError):
        s6.board_answer("w1", [], w1)


def test_the_gate_answer_names_its_drives_and_a_control_on_each():
    w1 = s6.board("w1", show=fake_show)
    boards = {d: {**s6.board_answer(d, [_row(d, 0), _row(d, 1)], w1), "board": d} for d in ("w1", "w2", "w3")}
    answer = s6.s6_answer(boards, ("w1", "w2", "w3"))
    assert answer["status"] == "pass"
    partial = {d: {**b, "status": "partial"} for d, b in boards.items()}
    assert s6.s6_answer(partial, ("w1", "w2", "w3"))["status"] == "partial"
    assert answer["evidence"]["measured_drives"] == ["w1", "w2", "w3"]
    for drive in ("w1", "w2", "w3"):
        control = answer["evidence"]["controls"][f"{drive}:T2-friction-x4"]
        assert control["drives"] == [drive] and control["caught"]
        assert f"{drive}:T5-no-load" not in answer["evidence"]["controls"]  # a study statistic, never a must-fail control
    assert "stiffness_power" not in answer["evidence"]  # the stiffness work is a study, never gate evidence
    assert answer["evidence"]["T5"] == s6.NO_REAL_T5 and answer["evidence"]["T6"] == s6.NO_REAL_T6
    boards["w2"] = {**boards["w2"], "status": "fail"}
    assert s6.s6_answer(boards, ("w1", "w2", "w3"))["status"] == "fail"
    some = s6.s6_answer({"w1": boards["w1"]}, ("w1", "w2"))  # a drive with no evidence cannot settle the gate
    assert some["status"] == "partial" and some["evidence"]["unmeasured_drives"] == ["w2"]
    assert s6.s6_answer({}, ("w1", "w2"))["status"] == "not_run"


def test_the_real_cells_have_no_output_observation_or_load_fixture_so_t5_is_not_run():
    """The roadmap coordinator's ruling (2026-12-12, the pendulum's option b): T5 is judged only against what the REAL cell
    can measure; neither the pilot cell nor North Shore's design has an output-observing camera per joint or a weighed load."""
    for cell in ("bam_fb_pilot_nov_28_2026", "north_shore_transfer_station"):
        fixtures = s6.REAL_CELL_FIXTURES[cell]
        assert fixtures["output_observation"] is None and fixtures["load_fixture"] is None and fixtures["checked"]
    gates = s6.gate_unit_gates({"floor": {"kind": "repeats", "repeats": 40, "mrad": 1.0}, "twin_mrad": 1.1,
                                "encoder_blind": {"ratio_verified": True, "gap_ci_half_arcmin": 0.4, "stiffness_measured": True},
                                "drive_gain_error_pct": 0.1})
    assert gates["T5"]["status"] == "not_run" and gates["T5"]["detail"] == s6.NO_REAL_T5
    # T6's known-mass drive gain goes through the same virtual weighed mass (the coordinator, 2026-12-12)
    assert gates["T6"]["status"] == "not_run" and gates["T6"]["detail"] == s6.NO_REAL_T6
    assert all(gates[g]["status"] == "pass" for g in ("T1", "T2"))
    assert s6.s6_status(gates) == "partial"  # never pass while T5 / T6 are not_run, and not a fault
    assert s6.s6_status({**gates, "T2": {"status": "fail"}}) == "fail"
    assert s6.s6_status({**gates, "T1": {"status": "not_run"}}) == "fail"  # only T5 / T6 may be excused


def test_a_saved_receipt_answers_each_unit_without_measuring_again(tmp_path, monkeypatch):
    monkeypatch.setattr(s6, "dev_commit", lambda *a, **k: "abc123")
    w1 = s6.board("w1", show=fake_show)
    boards = {d: {**s6.board_answer(d, [_row(d, 0)], w1), "board": d} for d in ("w1", "w2", "w3", "j1")}
    path = s6.save_receipt(boards, [0], tmp_path)
    answer = s6.answer_from(path, ("w1", "w2", "w3"))
    assert answer["status"] == "pass" and answer["evidence"]["receipt"] == str(path)
    assert answer["evidence"]["dev_pkgs_commit"] == "abc123" and answer["evidence"]["measured_drives"] == ["w1", "w2", "w3"]
    assert s6.answer_from(path, ("j2", "c1"))["status"] == "not_run"
    assert s6.save_receipt(boards, [0], tmp_path) != path  # versioned, never overwritten


def test_every_board_has_its_verified_estimator_and_a_board_without_one_would_read_not_run():
    """The coordinator (2026-12-12): j1 / j2 / c1 keep the encoder-split estimator over seeds 0-13; the GIM wrists and the claw
    use the position-tapes method (motion_fit.py 345ee128..., replacing gim_encoder_fit.py) over seeds 0-17."""
    assert s6.ESTIMATOR_OF == {"j1": "encoder-split", "j2": "encoder-split", "c1": "encoder-split",
                               "w1": "position-tapes", "w2": "position-tapes", "w3": "position-tapes", "claw": "position-tapes"}
    assert tuple(s6.seeds_for("j1")) == tuple(range(14)) and tuple(s6.seeds_for("w3")) == tuple(range(18))
    gates = s6.not_run_unit_gates("w1")
    assert {g: v["status"] for g, v in gates.items()} == {"T1": "not_run", "T2": "not_run", "T5": "not_run", "T6": "not_run"}
    assert gates["T2"]["detail"] == s6.NO_ESTIMATOR and s6.s6_status(gates) == "not_run"


def test_the_position_tapes_are_one_smooth_and_one_stepped_tape_and_the_integrator_is_built_from_its_hashed_source(tmp_path):
    import hashlib
    from types import SimpleNamespace

    import numpy as np

    smooth, stepped = s6.motion_targets(SimpleNamespace(CONTROL_DT=1e-3), 8)
    assert np.all(smooth[:200] == 0.0) and np.max(np.abs(smooth)) <= 0.8 and np.max(np.abs(np.diff(smooth))) < 0.05
    assert np.max(np.abs(np.diff(stepped))) > 0.05  # the stepped tape's command jumps
    again = s6.motion_targets(SimpleNamespace(CONTROL_DT=1e-3), 8)
    assert np.array_equal(smooth, again[0]) and np.array_equal(stepped, again[1])
    source = s6.INTEGRATOR_SOURCE.read_bytes()
    assert hashlib.sha256(source).hexdigest() == s6.INTEGRATOR_SHA256 == (
        "ecf87529a1f388486cf8f49a3de05a685ec493f3d00578662bfbfbd7c8ce26cb")
    built = s6.build_integrator(tmp_path)
    assert built.is_file() and s6.INTEGRATOR_SHA256[:12] in built.name
    bad = tmp_path / "edited.c"
    bad.write_bytes(source + b"\n")
    with pytest.raises(ValueError, match="sha256"):
        s6.build_integrator(tmp_path, source=bad)


def test_a_board_with_not_run_draws_is_not_run_and_a_mixed_unit_is_partial_naming_the_unmeasured_drives():
    w1 = s6.board("w1", show=fake_show)
    idle = {**_row("w1", 0, "partial"), "status": "not_run", "controls": {}}
    assert s6.board_answer("w1", [idle, {**idle, "seed": 1}], w1)["status"] == "not_run"
    boards = {"j1": {**s6.board_answer("j1", [_row("j1", 0, "partial")], w1), "board": "j1"},
              "w1": {**s6.board_answer("w1", [idle], w1), "board": "w1"}}
    assert s6.s6_answer({"w1": boards["w1"]}, ("w1",))["status"] == "not_run"
    mixed = s6.s6_answer(boards, ("j1", "w1"))
    assert mixed["status"] == "partial" and mixed["evidence"]["measured_drives"] == ["j1"]
    assert mixed["evidence"]["unmeasured_drives"] == ["w1"]


def test_the_estimator_resets_the_output_inertia_before_identify_and_replays_on_the_selected_one():
    """Integration rule: per draw, the module-private REPLAY_OUTPUT_INERTIA is reset before identify(), then set to the selected
    output before both the replay and the negative control."""
    from types import SimpleNamespace

    j2 = s6.board("j2", show=fake_show)
    seen = {}

    def identify(runs, gain):
        seen["identify"] = module.REPLAY_OUTPUT_INERTIA
        return SimpleNamespace(inertia_kg_m2=0.02, coulomb_nm=0.4), {}

    def twin_replay(params, targets, **kw):
        seen.setdefault("replays", set()).add(module.REPLAY_OUTPUT_INERTIA)
        return targets * (1.0 if params.stiffness_nm_rad == 6000 and params.backlash_rad == 0 else 2.0)

    module = SimpleNamespace(REPLAY_OUTPUT_INERTIA=123.0, identify=identify, twin_replay=twin_replay)
    import numpy as np
    runs = [{"q_target": np.ones(4), "q": np.ones(4)}]
    s6_params = s6.encoder_only_estimate(module, j2, runs, replace=lambda p, **kw: SimpleNamespace(**{**vars(p), **kw}))
    assert seen["identify"] == j2.servo_type.replay_output_inertia
    assert s6_params["stiffness_nm_rad"] == 6000 and s6_params["gap_arcmin"] == 0
    assert module.REPLAY_OUTPUT_INERTIA == s6_params["output_inertia_kg_m2"]  # left set for the replay and the control
    assert s6_params["predictive_only"] is True


@pytest.mark.skipif(importlib.util.find_spec("bam_rack_twin") is None, reason="needs bam_rack_twin (drive_gain, backlash)")
def test_j2_draw_0_on_the_board_only_reference_matches_the_peers_cross_check():
    """Independent oracle: the peer's board-zero-encoder-j2-0.json, j2 seed 0: board ratio 0.7305, friction x4 58.23."""
    row = s6.run_seed("j2", 0, show=fake_show)
    assert row["status"] == "partial", row["unit_gates"]
    assert row["unit_gates"]["T1"]["status"] == "pass" and row["unit_gates"]["T2"]["status"] == "pass"
    assert row["unit_gates"]["T2"]["value"] == pytest.approx(0.7305, abs=0.01)
    assert row["unit_gates"]["T5"]["status"] == "not_run" and row["unit_gates"]["T6"]["status"] == "not_run"
    control = row["controls"]["T2-friction-x4"]
    assert control["caught"] and control["x_floor"] == pytest.approx(58.23, rel=0.02) and control["reference"] == "board-only"
    assert row["predictive_parameters"]["predictive_only"] and "stiffness_study" in row


@pytest.mark.skipif(importlib.util.find_spec("bam_rack_twin") is None, reason="needs bam_rack_twin (drive_gain, backlash)")
def test_w3_draw_8_passes_on_the_board_only_reference_as_the_peers_motion_result_says():
    """Independent oracle: the peer's motion-w3-0.json, seed 8: 0.676x (it failed at 1.936x under gim_encoder_fit)."""
    row = s6.run_seed("w3", 8)
    assert row["unit_gates"]["T2"]["status"] == "pass" and row["status"] == "partial"
    assert row["unit_gates"]["T2"]["value"] == pytest.approx(0.676, abs=0.01)
    assert row["controls"]["T2-friction-x4"]["caught"] and row["controls"]["T2-friction-x4"]["reference"] == "board-only"
    parameters = row["predictive_parameters"]
    assert parameters["estimator"] == "position-tapes" and parameters["predictive_only"]
    assert parameters["output_friction_nm"] > 0 and parameters["stock_replay_matched"] is True
