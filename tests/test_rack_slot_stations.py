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
