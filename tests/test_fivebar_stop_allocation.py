"""The five-bar's stop allocation (servo.S4's target on the pilot's slots) is the rack's documented method on the five-bar's own
lever arms inside Zach's 1 mm tool gate, keyed by slot unit + joint so it can never collide with the rack's CAN-keyed table.
WHY (the roadmap coordinator, 2026-12-12): the rack's STOP_ALLOCATION_MRAD is keyed by CAN id for the RACK boards and does not
apply to the five-bar's CAN 11-16 even where the ids coincide."""

import math

import pytest

from sim2real.cards import servo_gates
from sim2real.result import TOOL_GATE_MM

FIVEBAR = servo_gates.FIVEBAR_STOP_ALLOCATION_MRAD


def test_keyed_by_slot_unit_and_joint_never_by_can_id():
    assert set(FIVEBAR) == ({("fivebar-bench", j) for j in ("j1", "j2", "c1", "claw")}
                            | {("bam-fb-arm", j) for j in ("w1", "w2", "w3")})
    assert not set(FIVEBAR) & set(servo_gates.STOP_ALLOCATION_MRAD)
    assert servo_gates.STOP_ALLOCATION_MRAD == {11: 3.6, 12: 3.6, 13: 3.6, 4: 6.7, 21: 6.7, 1: 10.0, 14: 10.0, 15: 10.0}  # untouched


def test_the_rack_method_reproduces_the_racks_own_numbers():
    """The method in code: allocation = the joint's share of the tool gate / its lever arm (shoulder 2 mm at 0.55 m = 3.6 mrad)."""
    assert servo_gates.allocation_mrad(2.0, 0.55) == pytest.approx(3.636, abs=1e-3)
    assert servo_gates.allocation_mrad(2.0, 0.3) == pytest.approx(6.667, abs=1e-3)
    assert servo_gates.allocation_mrad(1.0, 0.1) == pytest.approx(10.0)
    assert math.hypot(2.0, 2.0, 1.0) == pytest.approx(3.0)  # "about 3 mm RSS inside his 5 mm tool gate": 3/5 of the gate


def test_shares_keep_the_racks_class_ratio_and_its_rss_fraction_of_the_1_mm_gate():
    shares = servo_gates.FIVEBAR_TOOL_SHARE_MM
    assert TOOL_GATE_MM == 1.0
    assert math.sqrt(sum(s * s for s in shares.values())) == pytest.approx(TOOL_GATE_MM * 3.0 / 5.0)
    shoulder = {shares[("fivebar-bench", j)] for j in ("j1", "j2", "c1")}
    wrist = {shares[("bam-fb-arm", j)] for j in ("w1", "w2", "w3")} | {shares[("fivebar-bench", "claw")]}  # GIM4305s
    assert len(shoulder) == len(wrist) == 1 and shoulder.pop() == pytest.approx(2.0 * wrist.pop())


def test_each_allocation_is_its_share_over_its_own_lever_arm():
    for key, mrad in FIVEBAR.items():
        assert mrad == pytest.approx(servo_gates.FIVEBAR_TOOL_SHARE_MM[key] / servo_gates.FIVEBAR_LEVER_M_PER_RAD[key])
    # the worst lever arm over the real pick loop's poses at the executor's grasp centre, not READY's, not the rack's 0.55 / 0.3 / 0.1 m
    assert FIVEBAR[("fivebar-bench", "j2")] == pytest.approx(0.30 / 0.592192, rel=1e-4)
    assert all(servo_gates.FIVEBAR_LEVER_M_PER_RAD[k] >= servo_gates.FIVEBAR_LEVER_AT_READY_M_PER_RAD[k] for k in FIVEBAR
               if k in servo_gates.FIVEBAR_LEVER_AT_READY_M_PER_RAD)


def test_the_claw_is_allocated_because_it_moves_the_executors_grasp_centre():
    assert servo_gates.FIVEBAR_LEVER_M_PER_RAD[("fivebar-bench", "claw")] > 0.05


def test_marked_an_agent_default_for_zach_to_confirm():
    assert "agent default, Zach to confirm" in servo_gates.FIVEBAR_ALLOCATION_SOURCE
