"""The rack's four servo slots as pendulum_acceptance stations (part 3, 2026-12-12): frozen copies of the adopted November twins.

What it must prove (the coordinator's part-3 contract, which Codex builds S3/S4 against):
- station("shoulder_free" | "shoulder_hardstop" | "wrist_free" | "wrist_hardstop") is CAN 12 / 13 / 14 / 1, the deployment-db roster's board;
- every value equals the adopted twin it was frozen from (can12-r8b, can13-r6a, can14-r4b, can1-r5p) and carries a source;
- a value nobody measured is None with a source that says so, never a default (gravity of a balanced link, gear stiffness, stops);
- CAN 11 / CAN 15 are unchanged by the new fields;
- the mechanical gates still read "no fitted mechanical twin" until a gate uses these stations (the rack driver's SLOTS are unchanged).
"""

from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path

import numpy as np
import pytest

from sim2real.hardware import pendulum_acceptance as PA
from sim2real.hardware import rack_slot_twins as RT

SLOTS = {"shoulder_free": (12, "3beb3655", "can12-r8b"), "shoulder_hardstop": (13, "2c4971e7", "can13-r6a"),
         "wrist_free": (14, "c3414184", "can14-r4b"), "wrist_hardstop": (1, "32bb145a", "can1-r5p")}
TWINS = Path("/archive/datasets/bam_rig/onedof_2026-11-15/sim/twins")
INSTALLS = Path("/home/bam/deployment-db/src/deployment_db/data/installs.jsonl")
BAM_DEV_PKGS = Path("/home/bam/bam_ws/src/dev/bam_dev_pkgs")
CAMERA_DIRECTIONS = "src/deployments/one_dof_test_rack/calibration/2026-12-11-camera-directions.json"


@pytest.mark.parametrize("slot", list(SLOTS))
def test_each_slot_is_its_can_id_and_the_rosters_board(slot):
    can_id, uuid, version = SLOTS[slot]
    st = PA.station(slot)
    assert (st.slot, st.can_id, st.board_uuid, st.unit) == (slot, can_id, uuid, f"moteus:{uuid}")
    assert st.deployment == f"one-dof-test-rack/{slot}" and st.adapter == "272813EF" and st.firmware == "1.1.2"
    assert st.twin_json == str(TWINS / f"can{can_id}" / f"{version}.json")
    assert st.board_uuid_full is not None and st.board_uuid_full.startswith(uuid) and len(st.board_uuid_full) == 36


@pytest.mark.skipif(not INSTALLS.exists(), reason="deployment-db's installs.jsonl beside sim2real")
@pytest.mark.parametrize("slot", list(SLOTS))
def test_the_slot_and_full_uuid_are_deployment_dbs(slot):
    rows = [json.loads(line) for line in INSTALLS.read_text().splitlines() if line.strip()]
    row, = [r for r in rows if r["parent"] == "one-dof-test-rack" and r["slot"] == slot and r["removed_at"] is None]
    st = PA.station(slot)
    assert row["unit"] == st.unit
    assert f"CAN {st.can_id} on fdcanusb 272813EF answers as board {st.board_uuid_full}" in row["source"]


@pytest.mark.skipif(not TWINS.is_dir(), reason="the November twins under /archive")
@pytest.mark.parametrize("slot", list(SLOTS))
def test_each_value_equals_its_adopted_twin_json(slot):
    can_id, _, version = SLOTS[slot]
    doc = json.loads((TWINS / f"can{can_id}" / f"{version}.json").read_text())
    assert doc["adopted"] is True and doc["version"] == version
    o, st, frozen = doc["overrides"], PA.station(slot), RT.SLOT_TWINS[slot]
    assert frozen["version"] == version and frozen["base_version"] == doc["base_version"]
    assert st.inertia_kg_m2 == o["armature_kg_m2"]
    assert st.coulomb_nm == o["friction_lugre"]["coulomb_nm"]
    assert frozen["friction_lugre"]["static_nm"] == o["friction_lugre"]["static_nm"]
    assert frozen["friction_lugre"]["stribeck_speed_rad_s"] == o["friction_lugre"]["stribeck_speed_rad_s"]
    assert frozen["torque_scale"] == o["torque_scale"] and frozen["command_delay_s"] == o["command_delay_s"]
    if "damping_nm_s_rad" in o:
        assert st.damping_nm_s_rad == o["damping_nm_s_rad"]
    else:  # CAN 14's version leaves the base's viscous damping (0) in place
        assert st.damping_nm_s_rad == frozen["damping_nm_s_rad"] == 0.0


@pytest.mark.parametrize("slot", list(SLOTS))
def test_every_value_has_a_source_and_nothing_unmeasured_is_defaulted(slot):
    st = PA.station(slot)
    for name in ("twin_json", "inertia/coulomb/damping", "gravity_nm/bottom_rad", "kp/kd/config", "kt_nm_a", "winding_ohm", "rest_rad",
                 "stops_rad", "stop_stiffness_nm_rad", "gear_stiffness_nm_rad/backlash_rad", "description_sign", "board_uuid_full",
                 "cap_nm/tape/torque_noise_nm"):
        assert st.sources.get(name), (slot, name)
    # a balanced link: no gravity term was identified, and its bottom has no meaning
    assert st.gravity_nm is None and st.bottom_rad is None and "missing" in st.sources["gravity_nm/bottom_rad"]
    # nothing the twins carry for the pendulum-only numbers
    assert st.cap_nm is None and st.tape_rad is None and st.tape_leg_s is None and st.torque_noise_nm is None
    assert "missing" in st.sources["cap_nm/tape/torque_noise_nm"]


def test_gear_stiffness_is_missing_except_can14s_october_mesh():
    for slot in ("shoulder_free", "shoulder_hardstop", "wrist_hardstop"):
        st = PA.station(slot)
        assert st.gear_stiffness_nm_rad is None and st.backlash_rad is None
        assert "missing" in st.sources["gear_stiffness_nm_rad/backlash_rad"]
    st = PA.station("wrist_free")
    assert (st.gear_stiffness_nm_rad, st.backlash_rad) == (30.0, 0.001)


def test_stops_say_what_was_measured():
    for slot in ("shoulder_free", "wrist_free"):
        st = PA.station(slot)
        assert st.stops_rad == (None, None) and st.stops_measured == (False, False) and st.stop_stiffness_nm_rad == (None, None)
    can1 = PA.station("wrist_hardstop")
    assert can1.stops_rad == (-3.1166, 2.7374) and can1.stops_measured == (True, True)
    assert can1.stop_stiffness_nm_rad == (None, 460.8)  # stop_can1.json (10-23) pressed the upper stop only
    can13 = PA.station("shoulder_hardstop")
    # JOINT frame (changed after it first ran: the frame rule, sign applied once): the bolt is q = 0 (board -0.2185), measured; the CAD
    # arc runs to q = -344 deg on the free side, not measured
    assert can13.stops_rad[1] == 0.0 and can13.stops_measured == (False, True)
    assert math.isclose(can13.stops_rad[0], -math.radians(344.0), abs_tol=1e-4)
    assert can13.stop_stiffness_nm_rad == (None, None)


@pytest.mark.parametrize("slot", list(SLOTS))
def test_rest_and_stops_are_the_board_frames_converted_once_with_board_sign(slot):
    """q_joint = board_sign x (board - origin): origin is the calibration's board reading at q = 0 (CAN 13's bolt, -0.2185), else 0."""
    t, st = RT.SLOT_TWINS[slot], PA.station(slot)
    sign, origin = t["board_sign"], t["joint_origin_board_rad"] or 0.0
    assert st.description_sign == sign
    assert math.isclose(st.rest_rad, sign * (t["rest_board_rad"] - origin), abs_tol=1e-9)
    board = [q for q in t["stops_board_rad"] if q is not None]
    joint = sorted(sign * (q - origin) + 0.0 for q in board)
    assert [q for q in st.stops_rad if q is not None] == pytest.approx(joint, abs=1e-6)
    if slot == "shoulder_hardstop":
        assert origin == -0.2185 and math.isclose(st.rest_rad, -1.6685, abs_tol=1e-9)  # board 1.45: on the free side (q < 0)
    else:
        assert t["joint_origin_board_rad"] is None and "direction only" in st.sources["rest_rad"]
    assert "JOINT frame" in st.sources["rest_rad"] and "JOINT frame" in st.sources["stops_rad"]


@pytest.mark.parametrize("slot, sign", [("shoulder_free", -1), ("shoulder_hardstop", -1), ("wrist_free", -1), ("wrist_hardstop", 1)])
def test_description_sign_is_the_camera_directions_board_sign(slot, sign):
    assert PA.station(slot).description_sign == sign
    try:
        text = subprocess.run(["git", "-C", str(BAM_DEV_PKGS), "show", f"6b41bc35a:{CAMERA_DIRECTIONS}"], capture_output=True,
                              text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        pytest.skip("bam_dev_pkgs 6b41bc35a beside sim2real")
    assert json.loads(text)["stations"][slot]["cad"]["board_sign"] == sign


def test_can11_and_can15_are_unchanged_by_the_new_fields():
    for name, bottom in (("pendulum_can11", 0.26), ("pendulum_can15", None)):
        st = PA.station(name)
        assert st.bottom_rad is not None and st.gravity_nm is not None
        assert st.twin_json is None and st.stops_rad == (None, None) and st.stops_measured == (False, False)
        assert st.stop_stiffness_nm_rad == (None, None) and st.description_sign == 1 and st.board_uuid_full is None
        if bottom is not None:
            assert st.bottom_rad == bottom


@pytest.mark.parametrize("slot", list(SLOTS))
def test_the_rack_driver_still_answers_their_mechanical_gates_no_fitted_mechanical_twin(slot, monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot = PA.driver("one-dof-test-rack", "twin")
    assert slot not in robot.by_slot  # the driver's stations are still the two pendulums
    for gate in ("S3", "S4", "S6"):
        assert PA.NO_MECHANICAL_TWIN in robot.run_gate(f"{slot}.{gate}")["evidence"]["reason"]


# ---- S3 / S4 from Codex's fitted diagnostics (run_fitted_gate), only when pinned through $SIM2REAL_FITTED_TWIN -------------------
FULL = {"shoulder_free": "3beb3655-8858-4efb-b8d9-88900e2013b2", "shoulder_hardstop": "2c4971e7-10ac-4f07-8c85-0d0ab83b992f",
        "wrist_free": "c3414184-2877-48ea-ad90-ff44da460156", "wrist_hardstop": "32bb145a-4c4a-48c6-a903-7ee761bba37c"}
PIN = "5ae80c175cc53e3e23257e9a996fb4310d568b83"


def _fitted(monkeypatch, answer, *, contains=True):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.setenv("SIM2REAL_FITTED_TWIN", json.dumps({"sim2real_sha": PIN, "gates": ["S3", "S4"],
                                                         "provisional": "pin 5ae80c17 local-only"}))
    calls = []

    def run_fitted_gate(gate, slot, station, fault=None):
        calls.append((gate, slot, station.slot, fault))
        return answer(gate, slot, fault)
    monkeypatch.setattr(PA, "fitted_gate_runner", lambda pin: run_fitted_gate)
    monkeypatch.setattr(PA, "sim2real_contains", lambda sha: (contains, "the tree under test"))
    return calls


def _answer(status="pass", uuid="full"):
    def answer(gate, slot, fault):
        evidence = {"reason": "stub"} if uuid is None else {"record_uuid": FULL[slot] if uuid == "full" else uuid}
        if fault:
            return {"status": "fail", "measurements": [PA.measurement("sign == description", False)], "evidence": evidence}
        return {"status": status, "measurements": [PA.measurement("stub", True)], "evidence": evidence}
    return answer


def test_without_the_fitted_pin_s3_s4_stay_no_fitted_mechanical_twin(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.delenv("SIM2REAL_FITTED_TWIN", raising=False)
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in SLOTS:
        for gate in ("S3", "S4"):
            assert PA.NO_MECHANICAL_TWIN in robot.run_gate(f"{slot}.{gate}")["evidence"]["reason"]


@pytest.mark.parametrize("uuid_form", ["full", "short"])
def test_a_pinned_fitted_gate_is_credited_by_the_full_uuid_or_its_8_hex(uuid_form, monkeypatch):
    calls = _fitted(monkeypatch, _answer("pass", "full" if uuid_form == "full" else None) if uuid_form == "full" else
                    (lambda gate, slot, fault: {"status": "pass", "measurements": [PA.measurement("stub", True)],
                                                "evidence": {"record_uuid": SLOTS[slot][1]}}))
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in SLOTS:
        for gate in ("S3", "S4"):
            out = robot.run_gate(f"{slot}.{gate}")
            assert out["status"] == "pass", (slot, gate, out)
            assert out["evidence"]["provisional"] == "pin 5ae80c17 local-only" and out["evidence"]["sim2real"] == PIN
    assert {(g, s) for g, s, _, _ in calls} == {(g, s) for s in SLOTS for g in ("S3", "S4")}
    assert all(slot == st_slot and fault is None for _, slot, st_slot, fault in calls)  # station(slot) is handed over


def test_a_fitted_gate_with_another_boards_uuid_or_none_never_passes(monkeypatch):
    _fitted(monkeypatch, _answer("pass", "e68d08fb-0000-4000-8000-000000000000"))
    robot = PA.driver("one-dof-test-rack", "twin")
    assert all(robot.run_gate(f"{slot}.S3")["status"] == "fail" for slot in SLOTS)
    _fitted(monkeypatch, _answer("pass", None))
    robot = PA.driver("one-dof-test-rack", "twin")
    assert all(robot.run_gate(f"{slot}.S3")["status"] == "fail" for slot in SLOTS)


@pytest.mark.parametrize("status", ["not_run", "partial"])
def test_a_fitted_gates_not_run_and_partial_pass_through(status, monkeypatch):
    def answer(gate, slot, fault):
        if status == "not_run":  # Codex's free-slot S4 until "empty home verified" exists
            return {"status": "not_run", "evidence": {"reason": "free slot: no home to verify yet"}}
        return {"status": "partial", "measurements": [PA.measurement("x", None, outcome="not_run")],
                "evidence": {"record_uuid": FULL[slot], "reason": "partly measured"}}
    _fitted(monkeypatch, answer)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_free.S4")
    assert out["status"] == status


def test_each_slots_fitted_fault_turns_only_that_slot_red(monkeypatch):
    calls = _fitted(monkeypatch, _answer())
    robot = PA.driver("one-dof-test-rack", "twin", faults=["wrist_hardstop.S4"])
    statuses = {slot: robot.run_gate(f"{slot}.S4")["status"] for slot in SLOTS}
    assert statuses == {slot: "fail" if slot == "wrist_hardstop" else "pass" for slot in SLOTS}
    assert [(s, f) for g, s, _, f in calls if f] == [("wrist_hardstop", "S4")]


@pytest.mark.parametrize("error", [ImportError("No module named 'sim2real.hardware.rack_servo_diagnostics'"),
                                   RuntimeError("plant failed to build")])
def test_a_raising_fitted_gate_reads_not_run_harness(error, monkeypatch):
    def answer(gate, slot, fault):
        raise error
    _fitted(monkeypatch, answer)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_hardstop.S3")
    assert out["status"] == "not_run" and out["evidence"]["reason"] == f"harness: {type(error).__name__}: {error}"


def test_a_tree_without_the_pinned_commit_answers_nothing(monkeypatch):
    _fitted(monkeypatch, _answer(), contains=False)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_hardstop.S4")
    assert out["status"] == "not_run" and PIN in out["evidence"]["reason"]


def test_the_fitted_evidence_carries_the_caveats(monkeypatch):
    _fitted(monkeypatch, _answer())
    robot = PA.driver("one-dof-test-rack", "twin")
    assert "CAD" in robot.run_gate("shoulder_hardstop.S4")["evidence"]["caveats"]
    assert "recorded sign" in robot.run_gate("wrist_free.S3")["evidence"]["caveats"]


# ---- uuid credit: a full uuid is compared in full (the coordinator's bug report, 2026-12-12) ---------------------------------------
# _credit_uuid / judge_board_twin credited 3beb3655-...-013b3 against the station's ...-013b2 because the first 8 hex matched.
WRONG_TAIL = "3beb3655-8858-4efb-b8d9-88900e2013b3"


@pytest.mark.parametrize("evidence, station_full, roster, credited", [
    (FULL["shoulder_free"], FULL["shoulder_free"], "moteus:3beb3655", True),      # exact full
    (WRONG_TAIL, FULL["shoulder_free"], "moteus:3beb3655", False),                # same prefix, different tail
    ("3beb3655", FULL["shoulder_free"], "moteus:3beb3655", True),                 # 8 hex only, exact
    ("3beb3656", FULL["shoulder_free"], "moteus:3beb3655", False),                # 8 hex only, different
    (WRONG_TAIL, None, "moteus:3beb3655", True),                                  # nothing more than 8 hex on our side
    (FULL["shoulder_free"], FULL["shoulder_free"], "moteus:2c4971e7", False),     # roster / station conflict
    ("3beb3655", FULL["shoulder_free"], "moteus:2c4971e7", False),
    (None, FULL["shoulder_free"], "moteus:3beb3655", False),
])
def test_the_uuid_credit_rule(evidence, station_full, roster, credited):
    assert PA._credit_uuid(roster, station_full, evidence) is credited


def test_a_fitted_gate_with_the_right_prefix_and_a_wrong_tail_fails(monkeypatch):
    _fitted(monkeypatch, _answer("pass", WRONG_TAIL))
    assert PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_free.S3")["status"] == "fail"


def test_a_board_twin_answer_with_the_right_prefix_and_a_wrong_tail_fails(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)

    class Board:
        def run_gate(self, gate_id):
            uuid = WRONG_TAIL if gate_id.startswith("shoulder_free") else FULL[gate_id.split(".")[0]]
            return {"status": "pass", "measurements": [PA.measurement("stub", True)], "evidence": {"record_uuid": uuid}}
    robot = PA.driver("one-dof-test-rack", "twin", board_twin=Board())
    assert robot.run_gate("shoulder_free.S1")["status"] == "fail"
    assert robot.run_gate("wrist_free.S1")["status"] == "pass"  # its exact full uuid


# ---- the real rack's per-slot unit match (R2 / R3 coverage) follows the same credit rule (the coordinator, 2026-12-12) ---------------
# _rack_coverage / _unit_matches accepted a full uuid when only its first 8 hex matched the roster.
ROSTER = {slot: f"moteus:{uuid}" for slot, (_can, uuid, _v) in SLOTS.items()}


@pytest.mark.parametrize("observed, station_full, roster, matches", [
    (FULL["shoulder_free"], FULL["shoulder_free"], "moteus:3beb3655", True),      # exact full
    (WRONG_TAIL, FULL["shoulder_free"], "moteus:3beb3655", False),                # same prefix, different tail
    ("moteus:3beb3655", FULL["shoulder_free"], "moteus:3beb3655", True),          # 8 hex only, exact
    ("3beb3656", FULL["shoulder_free"], "moteus:3beb3655", False),                # 8 hex only, different
    (WRONG_TAIL, None, "moteus:3beb3655", True),                                  # nothing more than 8 hex on our side
    (FULL["shoulder_free"], FULL["shoulder_free"], "moteus:2c4971e7", False),     # roster / station conflict
    ("moteus:2c4971e7", FULL["shoulder_free"], "moteus:2c4971e7", False),
    (None, FULL["shoulder_free"], "moteus:3beb3655", False),
])
def test_the_unit_match_is_the_credit_rule(observed, station_full, roster, matches):
    assert PA._unit_matches(roster, observed, station_full) is matches


def _ready(slots):
    return {slot: PA.answer([PA.measurement("homed", True)]) for slot in slots}


def test_rack_coverage_takes_each_servo_slots_full_uuid_of_record():
    exact = PA.judge_rack_ready(_ready(ROSTER), expected_units=ROSTER, observed_units=dict(FULL))
    assert exact["status"] == "pass"
    wrong = PA.judge_rack_ready(_ready(ROSTER), expected_units=ROSTER, observed_units={**FULL, "shoulder_free": WRONG_TAIL})
    assert wrong["status"] == "fail"
    named = {m["name"]: m["outcome"] for m in wrong["measurements"]}
    assert named["shoulder_free: measured installed unit"] == "fail" and named["wrist_free: measured installed unit"] == "pass"


def test_rack_coverage_fails_a_roster_that_conflicts_with_the_station():
    conflict = {**ROSTER, "shoulder_free": "moteus:2c4971e7"}  # the roster's 8 hex are not the station's full uuid of record
    out = PA.judge_rack_ready(_ready(conflict), expected_units=conflict, observed_units={**FULL, "shoulder_free": "moteus:2c4971e7"})
    assert out["status"] == "fail"


def test_the_coverage_r3_shares_fails_the_same_prefix_with_another_tail():
    out = PA._rack_coverage(ROSTER, {**FULL, "wrist_hardstop": FULL["wrist_hardstop"][:-1] + "d"}, set(ROSTER))
    named = {m["name"]: m["outcome"] for m in out[0]}
    assert named["wrist_hardstop: measured installed unit"] == "fail" and named["wrist_free: measured installed unit"] == "pass"


# ---- S5 from Codex's run_fitted_diagnostics (all six installed stations fitted on one simulated bus), pinned like S3 / S4 ------------
# The coordinator (rack-s5, 2026-12-12): delegated only when $SIM2REAL_FITTED_TWIN names S5 (with the rack record and installs it runs
# on); credited by the full uuid (the fixed rule); a raising harness reads not_run "harness: ..."; the status is carried unchanged;
# provisional, with the pins in the evidence. Faults: "<slot>.S5" = that slot's run on an overvoltage supply (board fault 34);
# "<slot>.S5.jam" = that station clamped by simulated stops for every slot's run (only the jammed one may fail).
S5_RECORD, S5_INSTALLS = "/rack/record.json", "/rack/installs.jsonl"


def _fitted_s5(monkeypatch, answer, *, contains=True, gates=("S5",), inputs=True):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    pin = {"sim2real_sha": PIN, "gates": list(gates), "provisional": "pin 5ae80c17 local-only; driver_moteus b9cc9e83 local-only"}
    if inputs:
        pin.update(record=S5_RECORD, installs=S5_INSTALLS)
    monkeypatch.setenv("SIM2REAL_FITTED_TWIN", json.dumps(pin))
    calls, pins = [], []

    def run(slot, *, overvoltage=False, jammed_slot=None):
        calls.append((slot, overvoltage, jammed_slot))
        return answer(slot, overvoltage, jammed_slot)

    def runner(pin_):
        pins.append(pin_)
        if not (pin_.record and pin_.installs):
            raise ValueError("S5 needs the rack record and installs.jsonl in the pin")
        return run
    monkeypatch.setattr(PA, "fitted_s5_runner", runner)
    monkeypatch.setattr(PA, "fitted_gate_runner", lambda pin_: pytest.fail("S5 must not go through run_fitted_gate"))
    monkeypatch.setattr(PA, "sim2real_contains", lambda sha: (contains, "the tree under test"))
    return calls


def _s5_answer(uuid="full"):
    def answer(slot, overvoltage, jammed):
        evidence = {"record_uuid": FULL[slot] if uuid == "full" else uuid, "physics_ticks": 4000}
        if overvoltage:
            return {"status": "fail", "evidence": {**evidence, "board_fault_at_end": 34},
                    "measurements": [PA.measurement("replies", 120, low=400), PA.measurement("board_fault_code_at_end", 34, high=0)]}
        travel = 0.01 if jammed == slot else 4.6
        return {"status": "fail" if jammed == slot else "pass", "evidence": {**evidence, "board_fault_at_end": 0},
                "measurements": [PA.measurement("replies", 400, low=400),
                                 PA.measurement("fitted_shaft_travel_deg", travel, "deg", low=1.0)]}
    return answer


def test_without_s5_in_the_fitted_pin_s5_is_never_delegated(monkeypatch):
    calls = _fitted_s5(monkeypatch, _s5_answer(), gates=("S3", "S4"))
    monkeypatch.setattr(PA, "fitted_gate_runner", lambda pin_: (lambda *a, **k: pytest.fail("S3/S4 runner on S5")))
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in SLOTS:
        assert robot.run_gate(f"{slot}.S5")["status"] == "not_run"
    assert calls == []


def test_a_pinned_s5_passes_each_servo_slot_credited_by_its_full_uuid(monkeypatch):
    calls = _fitted_s5(monkeypatch, _s5_answer())
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in SLOTS:
        out = robot.run_gate(f"{slot}.S5")
        assert out["status"] == "pass", (slot, out)
        ev = out["evidence"]
        assert ev["provisional"] == "pin 5ae80c17 local-only; driver_moteus b9cc9e83 local-only" and ev["sim2real"] == PIN
        assert ev["source"].startswith("sim2real.hardware.rack_servo_diagnostics.run_fitted_diagnostics")
        assert (ev["record"], ev["installs"]) == (S5_RECORD, S5_INSTALLS) and ev["caveats"]
        assert ev["physics_ticks"] == 4000  # the delegate's own evidence is carried
        named = {m["name"]: m["outcome"] for m in out["measurements"]}
        assert named[f"{slot}: board uuid == deployment-db roster"] == "pass" and named["replies"] == "pass"
    assert calls == [(slot, False, None) for slot in SLOTS]


@pytest.mark.parametrize("uuid, status", [(WRONG_TAIL, "fail"), ("3beb3655", "pass"), ("e68d08fb-0000-4000-8000-000000000000", "fail"),
                                          (None, "fail")])
def test_s5_credit_is_the_full_uuid_rule(uuid, status, monkeypatch):
    _fitted_s5(monkeypatch, lambda slot, ov, jam: {"status": "pass", "measurements": [PA.measurement("replies", 400, low=400)],
                                                   "evidence": {} if uuid is None else {"record_uuid": uuid}})
    assert PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_free.S5")["status"] == status


@pytest.mark.parametrize("status", ["not_run", "partial", "fail"])
def test_s5s_status_is_carried_unchanged(status, monkeypatch):
    def answer(slot, ov, jam):
        if status == "not_run":
            return {"status": "not_run", "evidence": {"reason": "driver: no reply stream"}}
        return {"status": status, "measurements": [PA.measurement("replies", None, outcome="not_run")],
                "evidence": {"record_uuid": FULL[slot]}}
    _fitted_s5(monkeypatch, answer)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_hardstop.S5")
    assert out["status"] == status
    if status == "not_run":
        assert out["evidence"]["reason"] == "driver: no reply stream"


@pytest.mark.parametrize("error", [ImportError("cannot import name 'run_fitted_diagnostics'"), RuntimeError("scene failed to build")])
def test_a_raising_s5_harness_reads_not_run_harness(error, monkeypatch):
    def answer(slot, ov, jam):
        raise error
    _fitted_s5(monkeypatch, answer)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_free.S5")
    assert out["status"] == "not_run" and out["evidence"]["reason"] == f"harness: {type(error).__name__}: {error}"
    assert out["evidence"]["provisional"]


def test_s5_without_the_rack_record_in_the_pin_reads_not_run_harness(monkeypatch):
    _fitted_s5(monkeypatch, _s5_answer(), inputs=False)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_free.S5")
    assert out["status"] == "not_run" and out["evidence"]["reason"].startswith("harness: ValueError")


def test_an_s5_tree_without_the_pinned_commit_answers_nothing(monkeypatch):
    calls = _fitted_s5(monkeypatch, _s5_answer(), contains=False)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_hardstop.S5")
    assert out["status"] == "not_run" and PIN in out["evidence"]["reason"] and calls == []


def test_the_overvoltage_fault_turns_only_its_slot_red_with_fault_34(monkeypatch):
    calls = _fitted_s5(monkeypatch, _s5_answer())
    robot = PA.driver("one-dof-test-rack", "twin", faults=["wrist_free.S5"])
    out = {slot: robot.run_gate(f"{slot}.S5") for slot in SLOTS}
    assert {s: a["status"] for s, a in out.items()} == {s: "fail" if s == "wrist_free" else "pass" for s in SLOTS}
    assert out["wrist_free"]["evidence"]["board_fault_at_end"] == 34
    assert [c for c in calls if c[1]] == [("wrist_free", True, None)]


@pytest.mark.parametrize("jammed", list(SLOTS))
def test_one_jam_fails_only_the_jammed_station(jammed, monkeypatch):
    calls = _fitted_s5(monkeypatch, _s5_answer())
    robot = PA.driver("one-dof-test-rack", "twin", faults=[f"{jammed}.S5.jam"])
    statuses = {slot: robot.run_gate(f"{slot}.S5")["status"] for slot in SLOTS}
    assert statuses == {slot: "fail" if slot == jammed else "pass" for slot in SLOTS}
    assert calls == [(slot, False, jammed) for slot in SLOTS]  # the jam is physical: every sibling runs beside it


def test_the_s5_evidence_carries_its_caveat(monkeypatch):
    _fitted_s5(monkeypatch, _s5_answer())
    caveat = PA.driver("one-dof-test-rack", "twin").run_gate("shoulder_free.S5")["evidence"]["caveats"]
    assert "six" in caveat and "not a hardware measurement" in caveat


# ---- R2 on the two hardstop slots: Codex's fitted S4 homing, then READY, pinned like S3 / S4 / S5 (rack-r2-fitted, 2026-12-12) ------
# The coordinator: delegated only when $SIM2REAL_FITTED_TWIN names R2; credited by the full uuid (_credit_uuid); a raising harness reads
# not_run "harness: ..."; the status carried unchanged; provisional, with the pins in the evidence. Fault "<slot>.R2" = that slot's
# sought stop moved (its homing lands off the recorded stop): only that slot's row may fail. The free slots stay not_run with why.
HARDSTOPS, FREES = ("shoulder_hardstop", "wrist_hardstop"), ("shoulder_free", "wrist_free")


def _fitted_r2(monkeypatch, answer, *, contains=True, gates=("S3", "S4", "R2")):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.setenv("SIM2REAL_FITTED_TWIN", json.dumps({"sim2real_sha": PIN, "gates": list(gates),
                                                         "provisional": "pin 5ae80c17 local-only"}))
    calls = []

    def run(slot, station, *, moved=False):
        calls.append((slot, station.slot, moved))
        return answer(slot, moved)
    monkeypatch.setattr(PA, "fitted_r2_runner", lambda pin: run)
    monkeypatch.setattr(PA, "fitted_gate_runner", lambda pin: pytest.fail("R2 goes through fitted_r2_runner"))
    monkeypatch.setattr(PA, "sim2real_contains", lambda sha: (contains, "the tree under test"))
    return calls


def _r2_answer(uuid="full", status="pass"):
    def answer(slot, moved):
        evidence = {} if uuid is None else {"record_uuid": FULL[slot] if uuid == "full" else uuid}
        if moved:  # the homing lands 4 allocations off the recorded stop
            return {"status": "fail", "evidence": evidence,
                    "measurements": [PA.measurement("S4: maximum error from recorded stop", 14.4, "mrad", high=3.6),
                                     PA.measurement("|joint - truth| after bring-up", 0.8, "deg", high=1.0)]}
        return {"status": status, "evidence": evidence,
                "measurements": [PA.measurement("S4: maximum error from recorded stop", 0.2, "mrad", high=3.6),
                                 PA.measurement("|joint - truth| after bring-up", 0.01, "deg", high=1.0)]
                + ([PA.measurement("hold", None, outcome="not_run")] if status == "partial" else [])}
    return answer


def _rows(out):
    return out["evidence"]["slots"]


def test_without_r2_in_the_fitted_pin_every_servo_slot_keeps_todays_not_run(monkeypatch):
    calls = _fitted_r2(monkeypatch, _r2_answer(), gates=("S3", "S4"))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    for slot in SLOTS:
        assert _rows(out)[slot]["status"] == "not_run" and PA.NO_MECHANICAL_TWIN in _rows(out)[slot]["reason"]
    assert out["status"] == "partial" and calls == []
    monkeypatch.delenv("SIM2REAL_FITTED_TWIN")
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    assert all(PA.NO_MECHANICAL_TWIN in _rows(out)[slot]["reason"] for slot in SLOTS) and calls == []


def test_a_pinned_r2_brings_each_hardstop_slot_up_credited_by_its_full_uuid(monkeypatch):
    calls = _fitted_r2(monkeypatch, _r2_answer())
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    rows = _rows(out)
    for slot in HARDSTOPS:
        assert rows[slot]["status"] == "pass" and rows[slot]["has_evidence"], (slot, rows[slot])
        assert rows[slot]["observed_unit"] == FULL[slot]
        ev = rows[slot]["evidence"]
        assert ev["provisional"] == "pin 5ae80c17 local-only" and ev["sim2real"] == PIN and ev["caveats"]
        named = {m["name"]: m["outcome"] for m in out["measurements"]}
        assert named[f"{slot}: cold READY measured"] == "pass"
        assert named[f"{slot}: {slot}: board uuid == deployment-db roster"] == "pass"
    for slot in ("shoulder_pendulum", "wrist_pendulum"):
        assert rows[slot]["status"] == "pass"
    assert sorted(c[0] for c in calls) == sorted(HARDSTOPS) and all(s == st and not m for s, st, m in calls)
    assert out["status"] == "partial"  # the free slots: never a pass while they read not_run
    assert out["evidence"]["fitted"]["provisional"] == "pin 5ae80c17 local-only"


def test_the_free_slots_never_pass(monkeypatch):
    calls = _fitted_r2(monkeypatch, _r2_answer())  # a stub that would pass any slot it is asked
    for faults in ([], [f"{slot}.R2" for slot in FREES]):
        out = PA.driver("one-dof-test-rack", "twin", faults=faults).run_gate("R2")
        for slot in FREES:
            row = _rows(out)[slot]
            assert row["status"] == "not_run" and row["reason"].endswith(PA.FREE_JOINT_R2), row
            outcomes = {m["outcome"] for m in out["measurements"] if m["name"].startswith(f"{slot}:")}
            assert outcomes == {"not_run"}
    assert {c[0] for c in calls} == set(HARDSTOPS)


@pytest.mark.parametrize("moved", HARDSTOPS)
def test_a_moved_stop_fails_only_that_slots_r2_row(moved, monkeypatch):
    calls = _fitted_r2(monkeypatch, _r2_answer())
    out = PA.driver("one-dof-test-rack", "twin", faults=[f"{moved}.R2"]).run_gate("R2")
    rows = _rows(out)
    assert {s: rows[s]["status"] for s in (*HARDSTOPS, "shoulder_pendulum", "wrist_pendulum")} == \
        {**{s: "pass" for s in (*HARDSTOPS, "shoulder_pendulum", "wrist_pendulum")}, moved: "fail"}
    assert out["status"] == "fail"
    failed = {m["name"].split(":")[0] for m in out["measurements"] if m["outcome"] == "fail"}
    assert failed == {moved}
    assert [(s, m) for s, _, m in calls if m] == [(moved, True)]


@pytest.mark.parametrize("uuid", [WRONG_TAIL, "e68d08fb-0000-4000-8000-000000000000", None])
def test_an_r2_answer_with_another_boards_uuid_or_none_never_passes(uuid, monkeypatch):
    _fitted_r2(monkeypatch, _r2_answer(uuid))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    assert all(_rows(out)[slot]["status"] == "fail" for slot in HARDSTOPS) and out["status"] == "fail"


def test_an_r2_answers_partial_is_carried_unchanged(monkeypatch):
    _fitted_r2(monkeypatch, _r2_answer(status="partial"))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    assert all(_rows(out)[slot]["status"] == "partial" for slot in HARDSTOPS)
    assert out["status"] != "pass"


@pytest.mark.parametrize("error", [ImportError("cannot import name 'run_fitted_gate'"), RuntimeError("plant failed to build")])
def test_a_raising_r2_harness_reads_not_run_harness_never_fail(error, monkeypatch):
    def answer(slot, moved):
        raise error
    _fitted_r2(monkeypatch, answer)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    for slot in HARDSTOPS:
        row = _rows(out)[slot]
        assert row["status"] == "not_run" and f"harness: {type(error).__name__}: {error}" in row["reason"], row
    assert out["status"] == "partial"


def test_an_r2_tree_without_the_pinned_commit_answers_nothing(monkeypatch):
    calls = _fitted_r2(monkeypatch, _r2_answer(), contains=False)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    assert all(_rows(out)[slot]["status"] == "not_run" and PIN in _rows(out)[slot]["reason"] for slot in HARDSTOPS)
    assert calls == [] and out["status"] == "partial"


def test_a_pinned_r2_without_codexs_module_reads_not_run_never_fail(monkeypatch):
    """The coordinator (2026-12-12): main must not depend on rack_servo_diagnostics; without it a pinned R2 is today's not_run."""
    import sys
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.setenv("SIM2REAL_FITTED_TWIN", json.dumps({"sim2real_sha": PIN, "gates": ["R2"], "provisional": "p"}))
    monkeypatch.setattr(PA, "sim2real_contains", lambda sha: (True, "the tree under test"))
    monkeypatch.setitem(sys.modules, "sim2real.hardware.rack_servo_diagnostics", None)  # the module absent: its import raises
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    for slot in HARDSTOPS:
        row = _rows(out)[slot]
        assert row["status"] == "not_run" and "harness: ModuleNotFoundError" in row["reason"], row
    assert out["status"] == "partial"


def test_an_r2_slot_fault_is_the_fitted_twins_never_handed_to_the_board_twin(monkeypatch):
    """Found by the first pinned fault run (2026-12-12): with $SIM2REAL_BOARD_TWIN also set, "<slot>.R2" went to driver_moteus'
    board twin, which refused it (ValueError: no twin fault) and the driver never built. R2's slot fault is the fitted twin's."""
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.setenv("SIM2REAL_BOARD_TWIN", json.dumps({"driver_moteus_sha": "3cb60ef", "record": "/r.json", "installs": "/i.jsonl", "gates": ["S1"]}))
    monkeypatch.setattr(PA, "BOARD_TWIN_PIN", None, raising=False)
    monkeypatch.setattr(PA, "installed_driver_moteus_sha", lambda: "3cb60ef")
    handed = []
    monkeypatch.setattr(PA, "board_twin_from_pin", lambda pin, faults=(): handed.append(tuple(faults)) or object())
    robot = PA.driver("one-dof-test-rack", "twin", faults=["wrist_hardstop.R2", "shoulder_free.S1"])
    assert handed == [("shoulder_free.S1",)] and "wrist_hardstop.R2" in robot.fitted_faults


# ---- R3 with all six stations moving: the four servo slots on their fitted plants, pinned like R2 (rack-r3-fitted, 2026-12-12) -------
# The coordinator: delegated only when $SIM2REAL_FITTED_TWIN names R3 (with the rack record and installs); each servo slot plays the
# pendulums' speed rungs on its fitted plant (free slots from their rest, no homing); the shared bus = the supply + every station's own
# regen rise (the pendulums' bus model). Credited by the full uuid; a raising harness reads not_run "harness: ..."; the status carried
# unchanged; provisional. Faults: "<slot>.R3" = an overvoltage spike from that slot's board on the shared bus; "<slot>.R3.jam" = that
# slot clamped by simulated stops. Each fails or flags only its slot. The 44 V max_bus_voltage_v is unchanged.
SERVO_SLOTS = tuple(SLOTS)
R3_PROVISIONAL = "7b4d380, local, provisional"


def _r3_runs(jammed=False, *, rise=0.4):
    import numpy as np  # noqa: PLC0415

    runs = []
    for speed in PA.SPEEDS:
        t = np.arange(0.0, 1.5, 0.01)
        q = np.zeros_like(t) if jammed else 0.5 * np.sin(np.pi * t / 1.5)
        target = 0.5 * np.sin(np.pi * t / 1.5)
        runs.append({"name": f"R3 {speed:g}x", "time_factor": speed, "reason": "complete", "t": t, "q": q, "q_target": target,
                     "voltage": 24.0 + rise * np.sin(2 * np.pi * t / 1.5)})
    return runs


def _fitted_r3(monkeypatch, answer, *, contains=True, gates=("S3", "S4", "R2", "R3"), inputs=True):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    pin = {"sim2real_sha": PIN, "gates": list(gates), "provisional": R3_PROVISIONAL}
    if inputs:
        pin.update(record=S5_RECORD, installs=S5_INSTALLS)
    monkeypatch.setenv("SIM2REAL_FITTED_TWIN", json.dumps(pin))
    calls = []

    def run(slot, station, *, jammed=False):
        calls.append((slot, station.slot, jammed))
        return answer(slot, jammed)

    def runner(pin_):
        if not (pin_.record and pin_.installs):
            raise ValueError("R3 needs the rack record and installs.jsonl in the pin")
        return run
    monkeypatch.setattr(PA, "fitted_r3_runner", runner)
    monkeypatch.setattr(PA, "fitted_r2_runner", lambda pin_: pytest.fail("R3 must not run R2's homing"))
    monkeypatch.setattr(PA, "sim2real_contains", lambda sha: (contains, "the tree under test"))
    return calls


def _r3_answer(uuid="full", status="pass"):
    def answer(slot, jammed):
        evidence = {} if uuid is None else {"record_uuid": FULL[slot] if uuid == "full" else uuid}
        rows = [PA.measurement("every rung played on the fitted plant", True)]
        if status == "partial":
            rows.append(PA.measurement("stop clearance", None, outcome="not_run"))
        return {"status": "fail" if jammed else status, "evidence": evidence, "measurements": rows, "runs": _r3_runs(jammed)}
    return answer


def _slot_failures(out):
    names = {m["name"].split(":")[0] for m in out["measurements"] if m["outcome"] == "fail"}
    return names & set(PA.installed_rack_units())


def test_without_r3_in_the_fitted_pin_r3_keeps_todays_not_run(monkeypatch):
    calls = _fitted_r3(monkeypatch, _r3_answer(), gates=("S3", "S4", "R2"))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    for slot in SERVO_SLOTS:
        assert PA.NO_MECHANICAL_TWIN in out["evidence"]["slots"][slot]["reason"]
    assert out["status"] == "partial" and calls == [] and "fitted" not in out["evidence"]
    monkeypatch.delenv("SIM2REAL_FITTED_TWIN")
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    assert all(PA.NO_MECHANICAL_TWIN in out["evidence"]["slots"][s]["reason"] for s in SERVO_SLOTS) and calls == []


def test_a_pinned_r3_moves_all_six_stations_on_the_shared_bus(monkeypatch):
    calls = _fitted_r3(monkeypatch, _r3_answer())
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    slots = out["evidence"]["slots"]
    assert set(slots) == set(PA.installed_rack_units())
    for slot in SERVO_SLOTS:
        assert slots[slot]["status"] == "pass" and slots[slot]["has_evidence"] and slots[slot]["observed_unit"] == FULL[slot]
        ev = slots[slot]["evidence"]
        assert ev["provisional"] == R3_PROVISIONAL and ev["sim2real"] == PIN and ev["caveats"]
    named = {m["name"]: m for m in out["measurements"]}
    for speed in PA.SPEEDS:  # every installed station moved together, and the shared bus was read over it: no not_run left
        assert named[f"{speed:g}x: all installed stations moving together"]["outcome"] == "pass"
        assert named[f"{speed:g}x: bus voltage measured during shared motion"]["outcome"] == "pass"
    assert out["status"] == "pass", [m for m in out["measurements"] if m["outcome"] != "pass"]
    assert sorted(c[0] for c in calls) == sorted(SERVO_SLOTS) and not any(c[2] for c in calls)
    fitted = out["evidence"]["fitted"]
    assert fitted["provisional"] == R3_PROVISIONAL and "without homing" in fitted["free_slots"]
    assert [r["time_factor"] for r in fitted["rungs"]] == list(PA.SPEEDS)
    for rung in fitted["rungs"]:  # per rung: the shared peak and each station's own
        assert set(rung["station_peak_v"]) == set(PA.installed_rack_units())
        assert rung["shared_peak_v"] >= max(rung["station_peak_v"].values()) - 1e-9
    assert next(m for m in out["measurements"] if m["name"] == "peak_bus_voltage_v")["high"] == 44.0  # no threshold change


def test_the_shared_bus_is_the_supply_plus_every_stations_own_rise():
    import numpy as np  # noqa: PLC0415

    a = {"t": np.array([0.0, 0.1, 0.2]), "voltage": np.array([24.0, 25.0, 24.5])}
    b = {"t": np.array([0.0, 0.05, 0.1, 0.2]), "voltage": np.array([24.0, 24.0, 26.0, 24.0])}
    bus = PA.shared_bus({"a": a, "b": b}, supply_v=24.0)
    assert list(bus["t"]) == [0.0, 0.05, 0.1, 0.2]
    assert np.allclose(bus["voltage"], [24.0, 24.5, 27.0, 24.5])
    assert bus["peak_from"] == "b" and np.isclose(bus["station_peak_v"]["a"], 25.0)


@pytest.mark.parametrize("spiked", SERVO_SLOTS)
def test_an_overvoltage_spike_on_one_slot_fails_r3_and_names_that_slot(spiked, monkeypatch):
    _fitted_r3(monkeypatch, _r3_answer())
    out = PA.driver("one-dof-test-rack", "twin", faults=[f"{spiked}.R3"]).run_gate("R3")
    assert out["status"] == "fail"
    assert _slot_failures(out) == {spiked}
    assert out["evidence"]["fitted"]["shared_peak_from"] == spiked
    slots = out["evidence"]["slots"]
    assert slots[spiked]["status"] == "fail" and all(slots[s]["status"] == "pass" for s in slots if s != spiked)
    peak = next(m for m in out["measurements"] if m["name"] == "peak_bus_voltage_v")
    assert peak["outcome"] == "fail" and peak["high"] == 44.0


@pytest.mark.parametrize("jammed", SERVO_SLOTS)
def test_a_jammed_slot_fails_only_that_slot(jammed, monkeypatch):
    calls = _fitted_r3(monkeypatch, _r3_answer())
    out = PA.driver("one-dof-test-rack", "twin", faults=[f"{jammed}.R3.jam"]).run_gate("R3")
    assert [c[0] for c in calls if c[2]] == [jammed]
    assert out["status"] == "fail" and _slot_failures(out) == {jammed}
    assert out["evidence"]["fitted"]["not_moving"] == [jammed]
    slots = out["evidence"]["slots"]
    assert slots[jammed]["status"] == "fail" and all(slots[s]["status"] == "pass" for s in slots if s != jammed)


@pytest.mark.parametrize("uuid", [WRONG_TAIL, "e68d08fb-0000-4000-8000-000000000000", None])
def test_an_r3_answer_with_another_boards_uuid_or_none_never_passes(uuid, monkeypatch):
    _fitted_r3(monkeypatch, _r3_answer(uuid))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    assert all(out["evidence"]["slots"][s]["status"] == "fail" for s in SERVO_SLOTS) and out["status"] == "fail"


def test_an_r3_answers_partial_is_carried_unchanged(monkeypatch):
    _fitted_r3(monkeypatch, _r3_answer(status="partial"))
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    assert all(out["evidence"]["slots"][s]["status"] == "partial" for s in SERVO_SLOTS) and out["status"] == "partial"


@pytest.mark.parametrize("error", [ImportError("cannot import name 'FittedStation'"), RuntimeError("plant failed to build")])
def test_a_raising_r3_harness_reads_not_run_harness_never_fail(error, monkeypatch):
    def answer(slot, jammed):
        raise error
    _fitted_r3(monkeypatch, answer)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    for slot in SERVO_SLOTS:
        row = out["evidence"]["slots"][slot]
        assert row["status"] == "not_run" and f"harness: {type(error).__name__}: {error}" in row["reason"], row
    assert out["status"] == "partial"


def test_an_r3_pin_without_the_rack_record_reads_not_run_harness(monkeypatch):
    calls = _fitted_r3(monkeypatch, _r3_answer(), inputs=False)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    assert all("harness: ValueError" in out["evidence"]["slots"][s]["reason"] for s in SERVO_SLOTS) and calls == []
    assert out["status"] == "partial"


def test_an_r3_tree_without_the_pinned_commit_answers_nothing(monkeypatch):
    calls = _fitted_r3(monkeypatch, _r3_answer(), contains=False)
    out = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    assert all(PIN in out["evidence"]["slots"][s]["reason"] for s in SERVO_SLOTS) and calls == [] and out["status"] == "partial"


def test_r3_slot_faults_never_reach_the_board_twin(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    seen = []
    pin = PA.BoardTwinPin("a" * 40, "/rack/record.json", "/rack/installs.jsonl")
    monkeypatch.setattr(PA, "BOARD_TWIN_PIN", pin)
    monkeypatch.setattr(PA, "installed_driver_moteus_sha", lambda: "a" * 40)
    monkeypatch.setattr(PA, "board_twin_from_pin", lambda pin_, faults=(): seen.append(tuple(faults)) or object())
    PA.driver("one-dof-test-rack", "twin", faults=["shoulder_free.R3", "wrist_hardstop.R3.jam", "wrist_free.S1"])
    assert seen == [("wrist_free.S1",)]


# The coordinator (rack-r3-fitted fix, 2026-12-12): the 2026-11-15 commanded window (config.hardware board_window_rad) is the travel these
# boards were commanded over on this install, so an R3 tape stays a margin inside it, as the hardstop slots stop short of their stops.
# The first run's free slots left it at 1.0x (wrist_free -3.358 against -3.33 rad, shoulder_free -2.903 against -2.9).
WINDOWS = {"shoulder_free": (-2.9, 3.05), "shoulder_hardstop": (-0.2, 3.05), "wrist_free": (-3.33, 2.85), "wrist_hardstop": (-2.97, 2.59)}
FAMILY = {"shoulder_free": "shoulder", "shoulder_hardstop": "shoulder", "wrist_free": "wrist", "wrist_hardstop": "wrist"}


@pytest.fixture
def deployment_windows(monkeypatch):
    import sys  # noqa: PLC0415
    import types  # noqa: PLC0415

    hardware = types.ModuleType("config.hardware")
    hardware.BY_JOINT = {slot: types.SimpleNamespace(board_window_rad=WINDOWS[slot], family=FAMILY[slot]) for slot in WINDOWS}
    config = types.ModuleType("config")
    config.hardware = hardware
    monkeypatch.setitem(sys.modules, "config", config)
    monkeypatch.setitem(sys.modules, "config.hardware", hardware)


@pytest.mark.parametrize("slot", list(SLOTS))
def test_an_r3_tape_never_leaves_its_commanded_window_at_any_rung(slot, deployment_windows):
    plan = PA.r3_tape(slot, PA.station(slot))
    low, high = WINDOWS[slot]
    rest, amplitude = plan["rest_board_rad"], plan["amplitude_board_rad"]
    for speed in PA.SPEEDS:  # every rung plays the same excursion (only the leg scales): 0 -> amplitude -> 0 from rest
        target = PA.raised_cosine(amplitude, plan["leg_s"] / speed)
        reach = [rest + target(t)[0] for t in np.linspace(0.0, target.duration_s, 400)]
        assert low + PA.R3_STOP_MARGIN_RAD - 1e-9 <= min(reach) and max(reach) <= high - PA.R3_STOP_MARGIN_RAD + 1e-9, (slot, speed)
    assert abs(amplitude) > 0.5  # still a real excursion
