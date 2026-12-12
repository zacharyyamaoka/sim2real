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
    assert any(r.get("refused") == "cached home: boot changed" for r in result["rows"])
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


@pytest.mark.parametrize("cut", ["before_plan_execution", "raw", "camera", "rotor_abs"])
def test_warm_reference_rejects_a_reboot_during_stationary_checks(cut, monkeypatch):
    plant = m.Plant(m.draw_truth(0), 0, start_rad=1.7)
    record, _ = m.run_plan(plant, ["re_reference"], None)
    plan = m.boot_plan(record, plant.boot_stamp())
    assert plan == []
    if cut == "before_plan_execution":
        plant.power_cycle()
    else:
        original = getattr(plant, cut)

        def read_then_reboot():
            sample = original()
            plant.power_cycle()
            return sample

        monkeypatch.setattr(plant, cut, read_then_reboot)
    started = plant.t
    ready, detail = m.run_plan(plant, plan, record)
    assert ready is None and "boot" in detail["refused"]
    assert plant.t == started
    monkeypatch.undo()
    retry, _ = m.run_plan(plant, m.boot_plan(record, plant.boot_stamp()), record)
    assert retry is not None and retry.boot == plant.boot_stamp()


@pytest.mark.parametrize("plan", [["unknown"], ["pick_turn", "re_reference"], ["pick_turn"]])
def test_invalid_plan_or_missing_turn_reference_refuses_before_motion(plan):
    plant = m.Plant(m.draw_truth(0), 0)
    start = plant.t
    ready, result = m.run_plan(plant, plan, None)
    assert ready is None and result["refused"]
    assert plant.t == start


def test_tuple_turn_plan_uses_the_stationary_turn_selector():
    plant = m.Plant(m.draw_truth(0), 0)
    record, _ = m.run_plan(plant, ["re_reference"], None)
    plant.power_cycle()
    ready, result = m.run_plan(plant, ("pick_turn",), record)
    assert ready.boot == plant.boot_stamp()
    assert "turn" in result and not result["moved"]


@pytest.mark.parametrize("plan", [["pick_turn"], ["re_reference"]])
@pytest.mark.parametrize("fault", ["previous_hold", "duplicate", "future", "unpaired"])
def test_homing_requires_camera_frames_from_the_current_hold(plan, fault, monkeypatch):
    plant = m.Plant(m.draw_truth(0), 0)
    previous, _ = m.run_plan(plant, ["re_reference"], None)
    plant.power_cycle()
    hold = plant.hold

    def corrupt_frames(*args, **kwargs):
        log = hold(*args, **kwargs)
        # A one-sector replay still agrees with the rotor's single-turn absolute phase.
        log["cam"] += m.SECTOR_RAD
        if fault == "previous_hold":
            log["cam_t"] -= 2.0
        elif fault == "duplicate":
            log["cam_t"][:] = log["cam_t"][-1]
        elif fault == "future":
            log["cam_t"] += 2.0
        else:
            log["cam_t"] = log["cam_t"][:-1]
        return log

    monkeypatch.setattr(plant, "hold", corrupt_frames)
    ready, result = m.run_plan(plant, plan, previous)
    assert ready is None and "refused" in result


@pytest.mark.parametrize("plan", ["pick_turn", "re_reference"])
@pytest.mark.parametrize("sector", [-1, 1])
def test_cold_ready_requires_current_observation_after_validly_timed_wrong_sector(plan, sector, monkeypatch):
    plant = m.Plant(m.draw_truth(1), 1)
    previous, _ = m.run_plan(plant, ["re_reference"], None)
    plant.power_cycle()
    hold = plant.hold

    def shifted_camera_clip(*args, **kwargs):
        log = hold(*args, **kwargs)
        log["cam"] += sector * m.SECTOR_RAD
        return log

    with monkeypatch.context() as clip:
        clip.setattr(plant, "hold", shifted_camera_clip)
        ready, detail = m.run_plan(plant, [plan], previous)
    assert ready is None and "wrong turn" in detail["refused"]
    recovered, _ = m.run_plan(plant, [plan], previous)
    assert m.reference_observation(plant, recovered, same_boot=True) == "valid"


def test_encoder_replay_only_credits_board_observations(tmp_path):
    floor = {"kind": "repeats", "repeats": 40, "mrad": 1.0}
    row = {"seed": 0, "floor": floor, "twin_mrad": 0.75}
    gate = m.encoder_replay_receipt([row])["gates"][0]
    assert gate["status"] == "partial"
    trial, = gate["evidence"]["per_seed"]
    assert [trial[g] for g in ("T1", "T2", "T5", "T6")] == ["pass", "pass", "not_run", "not_run"]
    assert m.encoder_replay_receipt([dict(row, twin_mrad=3)])["gates"][0]["status"] == "fail"
    with pytest.raises(ValueError):
        m.encoder_replay_receipt([])
    with pytest.raises(ValueError):
        m.publish({"faults": []}, tmp_path)


def test_archived_shakeout_requires_a_distinct_execution_and_matching_commands(tmp_path):
    pytest.importorskip("traj_integration_tests.trace")
    import json
    import numpy as np

    if not (m.ARCHIVE_TAPES / "hw_shakeout").is_dir():
        pytest.skip("July 28 archived traces unavailable")
    for bundle in (*m.REAL_BUNDLES, "hw_shakeout", m.STOCK_SIM_BUNDLE):
        dest = tmp_path / bundle
        dest.mkdir()
        for source in (m.ARCHIVE_TAPES / bundle).glob("gentle_step__*__ff_fb.*"):
            (dest / source.name).write_bytes(source.read_bytes())

    def gentle_step():
        return next(row for row in m.archive_check(tmp_path)["rows"] if row["tape"] == "gentle_step")

    matched = gentle_step()["matched_archive_replays"]
    assert matched["floor"]["repeats"] == 3 and matched["T1"] == "fail"
    extra = tmp_path / "hw_shakeout/gentle_step__real__ff_fb.json"
    original = json.loads(extra.read_text())
    extra.write_text(json.dumps(dict(original, started_at=matched["started_at"][0])))
    assert "matched_archive_replays" not in gentle_step()
    extra.write_text(json.dumps(original))
    with np.load(extra.with_suffix(".npz")) as tape:
        changed = dict(tape)
    changed["tau_ff"] = -changed["tau_ff"]
    np.savez(extra.with_suffix(".npz"), **changed)
    assert "matched_archive_replays" not in gentle_step()


def test_archive_pair_requires_matching_independent_plays(tmp_path):
    import json
    import shutil
    import numpy as np

    pytest.importorskip("traj_integration_tests.trace")
    if not (m.ARCHIVE_TAPES / m.REAL_BUNDLES[0]).is_dir():
        pytest.skip("July 28 archived traces unavailable")
    for bundle, environment in zip((*m.REAL_BUNDLES, m.STOCK_SIM_BUNDLE), ("real", "real", "sim")):
        folder = tmp_path / bundle
        folder.mkdir()
        for source in (m.ARCHIVE_TAPES / bundle).glob(f"gentle_step__{environment}__ff_fb.*"):
            if source.suffix in (".npz", ".json"):
                shutil.copyfile(source, folder / source.name)
    def read_row():
        return next(row for row in m.archive_check(tmp_path)["rows"] if row["tape"] == "gentle_step")

    assert read_row()["T2"] == "partial"
    name = "gentle_step__real__ff_fb.json"
    second = tmp_path / m.REAL_BUNDLES[1] / name
    record = json.loads(second.read_text())
    first = json.loads((tmp_path / m.REAL_BUNDLES[0] / name).read_text())
    for change in ({"started_at": first["started_at"]}, {"aborted": True},
                   {"meta": {**record["meta"], "can_id": 15}}):
        second.write_text(json.dumps({**record, **change}))
        assert "refused" in read_row()
    second.write_text(json.dumps(record))
    real_npz = second.with_suffix(".npz")
    with np.load(real_npz) as data:
        original = dict(data)
    modified = original["tau_ff"].copy()
    modified[0] += 0.001
    np.savez(real_npz, **{**original, "tau_ff": modified})
    assert "refused" in read_row()
    with np.load(tmp_path / m.REAL_BUNDLES[0] / real_npz.name) as first_data:
        np.savez(real_npz, **{**original, "q_meas": first_data["q_meas"]})
    assert read_row()["real_pair_floor_mrad"] == 0
    assert "ratio" not in read_row()
