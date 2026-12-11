"""Servo M4 S8 on the CAN 16 twin bench: one power cut reaches the board's counter AND the plant's reference; S8 passes only when the
stock boot read says REBOOTED, PreflightCheck re-homes, and the camera agrees with the joint; every negative control goes red.

Needs robot_bt, robot_skills, driver_moteus and moteus on the path (bench_rotor_s8's module docstring has the command)."""

from __future__ import annotations

import json
import math

import pytest

pytest.importorskip("moteus")
pytest.importorskip("driver_moteus.twin_wire")
pytest.importorskip("robot_bt.run")
pytest.importorskip("robot_skills.tasks.acceptance.result")
pytest.importorskip("sim2real.hardware.bench_rotor_m2")  # WHY: Servo M2's plant (in flight on 2026-12-10) is the plant under test

from sim2real.hardware import bench_rotor_s8 as s8  # noqa: E402


@pytest.fixture(scope="module")
def boot_stamp():
    return s8.pinned_boot_stamp()[0]


def _failed(run):
    return {m["name"] for m in run["measurements"] if m["outcome"] != "pass"}


def test_one_cut_reaches_board_and_plant_and_s8_passes(boot_stamp):
    run = s8.s8_run(0, off_s=2.0, boot_stamp_module=boot_stamp)
    assert run["status"] == "pass", run["measurements"]
    assert run["boot_decision"]["verdict"] == "REBOOTED"
    assert run["sim_validity"]["board_counter_restarted"] is True
    assert run["stamp_after"]["board_id"] == run["stamp_before"]["board_id"] != ""
    # the cut lost whole rotor turns in the frame of record: the very reference S8 must re-establish
    turns = run["sim_validity"]["lost_rotor_turns"]
    assert abs(turns) >= 1 and abs(turns - round(turns)) < 0.05
    assert [e["plan"] for e in run["events"] if e["event"] == "home"] == [["re_reference"], ["pick_turn"]]
    assert run["after"]["frame_error_deg"] <= 1.0
    assert abs(run["after"]["truth_output_minus_joint_deg"]) <= 1.0  # the hidden truth agrees with the camera's verdict


def test_long_cut_still_rebooted(boot_stamp):
    run = s8.s8_run(4, off_s=4000.0, boot_stamp_module=boot_stamp)
    assert run["status"] == "pass" and run["boot_decision"]["verdict"] == "REBOOTED"


@pytest.mark.parametrize("fault, must_fail", [
    ("false_same_boot", {"reboot detected"}),
    ("counter_survives", {"reboot detected"}),
    ("stale_zero", {"|joint - camera| after bring-up"}),
    ("slipped_origin", {"PreflightCheck"}),
    ("different_board", {"reboot detected"}),
])
def test_negative_controls_go_red_for_their_reason(boot_stamp, fault, must_fail):
    run = s8.s8_run(0, off_s=2.0, fault=fault, boot_stamp_module=boot_stamp)
    assert run["status"] == "fail"
    assert must_fail <= _failed(run), (fault, run["measurements"])
    if fault in ("false_same_boot", "counter_survives"):
        # The boot detector still fails. The independent angle now recovers the shifted frame.
        assert [e["plan"] for e in run["events"] if e["event"] == "home"][-1] == ["pick_turn"]
        assert abs(run["sim_validity"]["lost_rotor_turns"]) >= 1
        assert run["after"]["frame_error_deg"] <= 1.0
    if fault == "counter_survives":
        assert run["boot_decision"]["verdict"] == "SAME_BOOT"  # classify_boot is honest; the broken sim never reached the board
    if fault == "different_board":
        assert run["boot_decision"]["verdict"] == "DIFFERENT_BOARD"
    if fault == "slipped_origin":
        assert any(e.get("refused") for e in run["events"] if e["event"] == "home")  # refuses, never guesses a turn


def test_replug_without_power_cut_keeps_ready_without_rehoming(boot_stamp):
    control = s8.replug_control(0, boot_stamp_module=boot_stamp)
    assert control["ok"], control


def test_acceptance_file_is_partial_twin_and_never_writes_latest(boot_stamp, tmp_path, monkeypatch):
    monkeypatch.setenv("ROBOT_ACCEPTANCE", str(tmp_path))
    gate = {"status": "pass", "evidence": {"x": 1},
            "measurements": [{"name": "PreflightCheck", "value": True, "unit": "", "low": None, "high": None, "outcome": "pass"}]}
    data = s8._plain(s8.acceptance_file(gate, {"p": 1}, 1.0))
    assert data["schema"] == "robot_acceptance/1" and data["mode"] == "twin" and data["only"] == ["S8"]
    assert data["verdict"] != "green"
    assert {g["id"]: g["status"] for g in data["gates"]}["S8"] == "pass"
    assert all(g["status"] == "not_run" for g in data["gates"] if g["id"] != "S8")
    path = s8.save_stamped(data)
    assert path.parent == tmp_path / s8.DEPLOYMENT and not (path.parent / "latest.json").exists()
    assert json.loads(path.read_text())["stamp"] == data["stamp"]
    with pytest.raises(FileExistsError):
        s8.save_stamped(data)
    assert math.isfinite(data["duration_s"])


@pytest.mark.parametrize("turns", [-10, -1, 1, 10])
def test_stock_preflight_repairs_signed_turn_then_stays_quiet(boot_stamp, turns):
    from dataclasses import replace
    bench = s8.Bench(3, boot_stamp_module=boot_stamp)
    driver = s8.S8Driver(bench)
    assert driver.preflight({}) == "SUCCESS"
    driver.record = replace(driver.record, zero=driver.record.zero + turns * s8.m2.SECTOR_RAD)
    before = bench.plant.t
    assert driver.preflight(s8.READY_BLACKBOARD) == "SUCCESS"
    assert bench.plant.t > before
    assert abs(bench.plant.raw() - driver.record.zero - bench.plant.camera()) < s8.m2.SECTOR_RAD / 4
    assert [e["plan"] for e in driver.events if e["event"] == "home"][-1] == ["pick_turn"]
    recovered = bench.plant.t
    for _ in range(3):
        assert driver.preflight(s8.READY_BLACKBOARD) == "SUCCESS"
    assert bench.plant.t == recovered


@pytest.mark.parametrize("sensor,reading", [("raw", None), ("camera", float("nan")), ("rotor_abs", None), ("ambiguous", None),
                                          ("board_id", ""), ("uptime_ms", None)])
def test_warm_unknown_or_ambiguous_reference_refuses_without_motion(boot_stamp, monkeypatch, sensor, reading):
    bench = s8.Bench(3, boot_stamp_module=boot_stamp)
    driver = s8.S8Driver(bench)
    assert driver.preflight(s8.FIRST_BOOT_BLACKBOARD) == "SUCCESS"
    start = bench.plant.t
    if sensor == "ambiguous":
        camera = bench.plant.camera
        monkeypatch.setattr(bench.plant, "camera", lambda: camera() + s8.m2.SECTOR_RAD / 2)
    elif sensor in ("board_id", "uptime_ms"):
        read_stamp = bench.read_stamp
        monkeypatch.setattr(bench, "read_stamp", lambda: read_stamp() | {sensor: reading})
    else:
        monkeypatch.setattr(bench.plant, sensor, lambda: reading)
    assert driver.preflight(s8.READY_BLACKBOARD) == "FAILURE"
    assert bench.plant.t == start


@pytest.mark.parametrize("cut_after", ["home", "last rung"])
def test_interruption_after_home_or_final_ramp_refuses_ready_and_recovers(boot_stamp, monkeypatch, cut_after):
    bench = s8.Bench(3, boot_stamp_module=boot_stamp)
    driver = s8.S8Driver(bench)
    if cut_after == "home":
        home = driver.home

        def interrupted_home():
            ok = home()
            if ok and bench.board_boots == 1:
                bench.power_cut(2.0)
            return ok

        monkeypatch.setattr(driver, "home", interrupted_home)
    else:
        execute = driver.execute_joint_trajectory

        def interrupted_ramp(name, time_factor):
            reply = execute(name, time_factor)
            if time_factor == 1.0 and bench.board_boots == 1:
                bench.power_cut(2.0)
            return reply

        monkeypatch.setattr(driver, "execute_joint_trajectory", interrupted_ramp)
    assert driver.preflight({}) == "FAILURE"
    assert driver.board_boot_verdict() == "REBOOTED"
    assert driver.preflight(s8.READY_BLACKBOARD) == "SUCCESS"
    assert driver.homing_reference_valid()
