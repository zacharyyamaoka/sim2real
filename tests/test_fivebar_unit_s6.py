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
    assert s6.s6_answer({"w1": boards["w1"]}, ("w1", "w2"))["status"] == "not_run"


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


@pytest.mark.skipif(importlib.util.find_spec("bam_rack_twin") is None, reason="needs bam_rack_twin (drive_gain, backlash)")
def test_one_wrist_draw_end_to_end_is_partial_with_its_friction_control_caught_and_stiffness_kept_as_a_study():
    row = s6.run_seed("w1", 0, show=fake_show)
    assert row["status"] == "partial", row["unit_gates"]
    assert row["unit_gates"]["T5"]["status"] == "not_run" and row["unit_gates"]["T2"]["status"] == "pass"
    assert row["unit_gates"]["T6"]["status"] == "not_run" and abs(row["t6_study"]["drive_gain_error_pct"]) < 5.0
    assert row["torque_scale"]["used"] == 1.0 and row["torque_scale"]["virtual_mass"] != 1.0
    assert row["twin_inputs"]["backlash_arcmin"] == 15.0 and row["twin_inputs"]["stiffness_nm_rad"] == 1.0e3
    assert row["virtual_calibration_study"]["unit_gates"]["T2"]["status"] == "pass"
    assert list(row["controls"]) == ["T2-friction-x4"] and row["controls"]["T2-friction-x4"]["caught"]
    study = row["stiffness_study"]
    assert study["T5-no-load"]["caught"] and study["truth_check"]["planted_inside_ci"]
    assert abs(study["truth_check"]["error_pct"]) < 10.0


def test_a_saved_receipt_answers_each_unit_without_measuring_again(tmp_path, monkeypatch):
    monkeypatch.setattr(s6, "dev_commit", lambda *a, **k: "abc123")
    w1 = s6.board("w1", show=fake_show)
    boards = {d: {**s6.board_answer(d, [_row(d, 0)], w1), "board": d} for d in ("w1", "w2", "w3", "j1")}
    path = s6.save_receipt(boards, [0], tmp_path)
    answer = s6.answer_from(path, ("w1", "w2", "w3"))
    assert answer["status"] == "pass" and answer["evidence"]["receipt"] == str(path)
    assert answer["evidence"]["dev_pkgs_commit"] == "abc123" and answer["evidence"]["measured_drives"] == ["w1", "w2", "w3"]
    assert s6.answer_from(path, ("j1", "j2"))["status"] == "not_run"
    assert s6.save_receipt(boards, [0], tmp_path) != path  # versioned, never overwritten


def test_t1_t2_run_on_the_boards_nominal_kt_never_on_the_virtual_mass_calibration():
    """The coordinator (2026-12-12): T1 / T2's replays may use only the torque scale the real cell can know without a load
    fixture: the board's own Kt (8.27 / Kv, written by its calibration), i.e. scale 1.0; the virtual-mass fit is a study."""
    from types import SimpleNamespace

    calls = []

    def measure_t6(truth, seed, *, correct=True):
        calls.append((truth, seed, correct))
        return {"written_torque_scale": 1.07, "drive_gain_error_pct": 0.1, "raw": {"rack_error_pct": 7.0}}

    module = SimpleNamespace(measure_t6=measure_t6)
    s6.use_nominal_kt(module)
    t6 = module.measure_t6("truth", 3)
    assert t6["written_torque_scale"] == s6.NOMINAL_TORQUE_SCALE == 1.0
    assert t6["virtual_mass_torque_scale"] == 1.07 and t6["drive_gain_error_pct"] == 0.1 and calls == [("truth", 3, True)]


def test_t1_t2_use_no_t5_fixture_output_only_the_datasheet_gap_and_the_recipes_unmeasured_stiffness():
    """The coordinator (2026-12-12): T1 / T2 may consume no fixture-derived input. T5's windup (gap, stiffness) went through the
    virtual camera and weighed mass, so the twin's gap is the part's DATASHEET backlash (cited) and its stiffness the recipe's
    own 'not measured' default; the windup's values stay a study."""
    from types import SimpleNamespace

    def measure_t5(truth, seed, torque_scale):
        return {"backlash_rad": 0.004, "stiffness_measured": True, "stiffness_nm_rad": 77.0, "ratio_verified": True}

    w1, j2 = s6.board("w1", show=fake_show), s6.board("j2", show=fake_show)
    assert w1.servo_type.datasheet_backlash_arcmin == 15.0 and j2.servo_type.datasheet_backlash_arcmin == 3.0
    assert "steadywin_page" in w1.servo_type.sources["datasheet_backlash"]
    module = SimpleNamespace(measure_t5=measure_t5)
    s6.use_fixture_free_t5(module, w1)
    t5 = module.measure_t5("truth", 0, 1.0)
    assert t5["backlash_rad"] == pytest.approx(15.0 * s6.ARCMIN) and t5["stiffness_measured"] is False
    assert t5["stiffness_nm_rad"] is None and t5["virtual_windup"]["stiffness_nm_rad"] == 77.0
