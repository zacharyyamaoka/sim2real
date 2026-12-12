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
    gates = {g: {"status": "pass" if status == "pass" else "fail"} for g in ("T1", "T2", "T5", "T6")}
    return {"board": board, "seed": seed, "status": status, "unit_gates": gates,
            "truth_check": {"stiffness_nm_rad": {"planted_inside_ci": True, "error_pct": 1.0}},
            "controls": {"T2-friction-x4": {"drives": [board], "caught": t2_caught},
                         "T5-no-load": {"drives": [board], "caught": t5_caught, "T5": "pass" if not t5_caught else "partial",
                                        "stiffness_nm_rad": 50.0, "stiffness_ci95_nm_rad": [10.0, 90.0]}}}


def test_a_blind_required_control_fails_the_board_and_a_no_load_miss_is_reported_not_hidden():
    w1 = s6.board("w1", show=fake_show)
    green = s6.board_answer("w1", [_row("w1", 0), _row("w1", 1, t5_caught=False)], w1)
    assert green["status"] == "pass"
    assert green["control_power"]["T5-no-load"] == {"caught_draws": 1, "draws": 2, "missed": [
        {"seed": 1, "T5": "pass", "stiffness_nm_rad": 50.0, "stiffness_ci95_nm_rad": [10.0, 90.0]}]}
    blind = s6.board_answer("w1", [_row("w1", 0), _row("w1", 1, t2_caught=False)], w1)
    assert blind["status"] == "fail" and blind["controls_not_caught"] == ["T2-friction-x4"]
    assert s6.board_answer("w1", [_row("w1", 0), _row("w1", 1, status="fail")], w1)["status"] == "fail"
    with pytest.raises(ValueError):
        s6.board_answer("w1", [], w1)


def test_the_gate_answer_names_its_drives_and_a_control_on_each():
    w1 = s6.board("w1", show=fake_show)
    boards = {d: {**s6.board_answer(d, [_row(d, 0), _row(d, 1)], w1), "board": d} for d in ("w1", "w2", "w3")}
    answer = s6.s6_answer(boards, ("w1", "w2", "w3"))
    assert answer["status"] == "pass"
    assert answer["evidence"]["measured_drives"] == ["w1", "w2", "w3"]
    for drive in ("w1", "w2", "w3"):
        control = answer["evidence"]["controls"][f"{drive}:T2-friction-x4"]
        assert control["drives"] == [drive] and control["caught"]
        assert f"{drive}:T5-no-load" not in answer["evidence"]["controls"]  # a power statistic, never a must-fail control
        assert answer["evidence"]["stiffness_power"]["T5-no-load"][drive]["draws"] == 2
    boards["w2"] = {**boards["w2"], "status": "fail"}
    assert s6.s6_answer(boards, ("w1", "w2", "w3"))["status"] == "fail"
    assert s6.s6_answer({"w1": boards["w1"]}, ("w1", "w2"))["status"] == "not_run"


@pytest.mark.skipif(importlib.util.find_spec("bam_rack_twin") is None, reason="needs bam_rack_twin (drive_gain, backlash)")
def test_one_wrist_draw_end_to_end_recovers_its_planted_stiffness_and_catches_its_controls():
    row = s6.run_seed("w1", 0, show=fake_show)
    assert row["status"] == "pass", row["unit_gates"]
    assert row["controls"]["T2-friction-x4"]["caught"] and row["controls"]["T5-no-load"]["caught"]
    stiffness = row["truth_check"]["stiffness_nm_rad"]
    assert stiffness["planted_inside_ci"] and abs(stiffness["error_pct"]) < 10.0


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
