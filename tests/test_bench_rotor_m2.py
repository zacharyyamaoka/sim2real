"""CAN 16 bench rotor, Servo M2 in sim: the free-rotor boot procedure against the hidden plant, its mutation, and fail-closed receipts.

The S6 pieces (T5 / T6) need bam_rack_twin's backlash and drive_gain; they run in the rack venv
(`python -m sim2real.hardware.bench_rotor_m2 run`), not here.
"""

from __future__ import annotations

import pytest

from sim2real.hardware import bench_rotor_m2 as m


def test_boot_plan_is_empty_only_while_the_absolute_reference_is_valid():
    record = m.ReadyRecord(boot=3, zero=0.1, origin_rad=1.0)
    assert m.boot_plan(record, 3) == []
    assert m.boot_plan(record, 4) == ["pick_turn"]
    assert m.boot_plan(None, 4) == ["re_reference"]
    assert m.boot_plan(record, 4, trust_stale=True) == []  # the S4 mutation


@pytest.mark.parametrize("seed", [0, 3])
def test_repeat_boots_home_to_the_hidden_truth(seed):
    result = m.boots(m.draw_truth(seed), seed)
    assert result["homes"] == result["boots"] == 13
    assert result["empty_plans"] == result["warm_boots"] == 3
    assert {tuple(r["plan"]) for r in result["rows"]} == {(), ("pick_turn",), ("re_reference",)}
    assert result["truth_max_rotor_error_mrad"] < 1.0  # every home lands on the rotor's true frame (independent of the camera ruler)
    assert result["sigma_mrad"] < 1.0
    assert result["status"] == "partial"  # measured, but CAN 16 has no stop allocation of record


def test_a_boot_check_that_trusts_a_stale_record_goes_red():
    result = m.boots(m.draw_truth(0), 0, trust_stale=True)
    assert result["status"] == "fail"
    assert any(r.get("refused") == "cached home: wrong turn" for r in result["rows"])
    assert result["homes"] < result["boots"]
    assert result["truth_max_rotor_error_mrad"] < 1.0  # only independently corroborated homes are counted


def test_a_receipt_over_no_plants_is_refused():
    with pytest.raises(ValueError):
        m.receipt([])


def test_identified_twin_tracks_held_out_motion_and_rejects_the_unidentified_rotor():
    pytest.importorskip("bam_rack_twin.backlash")
    result = m.unit_twin(m.draw_truth(0), 0)
    assert result["status"] == "pass"
    assert result["t1_t2"]["floor"]["repeats"] == 40
    assert result["t1_t2"]["first_five_x_floor"] < 1.5
    broken = m.unit_twin(m.draw_truth(0), 0, faults=("S6",))
    assert broken["unit_gates"]["T2"]["status"] == "fail"


@pytest.mark.parametrize("plan", [["pick_turn"], ["re_reference"]])
def test_missing_camera_reading_refuses_ready(plan, monkeypatch):
    plant = m.Plant(m.draw_truth(0), 0)
    monkeypatch.setattr(plant, "camera", lambda: float("nan"))
    record = m.ReadyRecord(boot=3, zero=0.1, origin_rad=1.0)
    ready, result = m.run_plan(plant, plan, record)
    assert ready is None
    assert "refused" in result


def test_unusable_cached_zero_requires_a_new_reference():
    record = m.ReadyRecord(boot=3, zero=float("nan"), origin_rad=1.0)
    assert m.boot_plan(record, 3) == ["re_reference"]


def test_camera_loss_during_reference_dwells_refuses_ready(monkeypatch):
    plant = m.Plant(m.draw_truth(0), 0)
    camera_dwell = m.camera_dwell

    def missed_frame(*args, **kwargs):
        encoder, _ = camera_dwell(*args, **kwargs)
        return encoder, float("nan")

    monkeypatch.setattr(m, "camera_dwell", missed_frame)
    ready, result = m.run_plan(plant, ["re_reference"], None)
    assert ready is None
    assert "refused" in result


def test_home_on_the_wrong_output_revolution_fails_even_when_repeatable(monkeypatch):
    # A boot-relative encoder can lose a whole output turn after referencing.
    # The unwrapped camera sees it at every subsequent zero check.
    run_plan = m.run_plan

    def slipped_plan(plant, plan, record):
        ready, detail = run_plan(plant, plan, record)
        if plan == ["re_reference"]:
            ready.zero += m.TAU
        return ready, detail

    monkeypatch.setattr(m, "run_plan", slipped_plan)
    result = m.boots(m.draw_truth(0), 0, sequence="WWWW")
    assert result["homes"] == 3
    assert result["wrong_turn_boots"] == [0, 2, 4]  # corrupted immediately after each fresh reference
    assert [r["boot"] for r in result["rows"] if r.get("refused") == "cached home: wrong turn"] == [1, 3]
    assert result["status"] == "fail"


@pytest.mark.parametrize("plan", [["re_reference"], ["pick_turn"]])
def test_power_cut_during_home_refuses_mixed_boot_reference_and_recovers(plan, monkeypatch):
    plant = m.Plant(m.draw_truth(0), 0, start_rad=1.7)
    previous, _ = m.run_plan(plant, ["re_reference"], None)
    plant.power_cycle()
    first_boot = plant.boot_stamp()
    hold = plant.hold
    holds = []

    def cut_after_hold(*args, **kwargs):
        samples = hold(*args, **kwargs)
        holds.append(plant.boot_stamp())
        if plant.boot_stamp() == first_boot:
            plant.power_cycle()
        return samples

    monkeypatch.setattr(plant, "hold", cut_after_hold)
    record = previous if plan == ["pick_turn"] else None
    ready, result = m.run_plan(plant, plan, record)
    assert ready is None and "boot" in result["refused"]
    assert holds == [first_boot]
    retry, _ = m.run_plan(plant, m.boot_plan(record, plant.boot_stamp()), record)
    assert retry is not None and retry.boot == plant.boot_stamp()
    assert abs(plant.raw() - retry.zero - plant._qm) < m.SECTOR_RAD / 2
