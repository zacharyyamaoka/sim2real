"""J1's stop side as a knob (Zach, Daily Note 2026-11-28: "the way you home J1 right now is in the wrong direction. please do it going the
other way"): the twin's J1 rows can seek the +89.975 deg stop (side +1) instead of the -89.972 one; the rack's default bytes stay pinned
(test_named_poses' J1_SEQUENCE_SHA256) until the side is flipped there on purpose."""

import math

import pytest

from sim2real.sim.homing import j1_home


def test_seek_command_goes_toward_the_side_it_is_given():
    down = j1_home.seek_command(side=+1)
    assert down.mode == "move_by" and down.distance == pytest.approx(+j1_home.J1_SEEK_TRAVEL_RAD)
    assert j1_home.seek_command().distance == pytest.approx(j1_home.J1_STOP_SIDE * j1_home.J1_SEEK_TRAVEL_RAD)
    with pytest.raises(ValueError):
        j1_home.seek_command(side=0)


def test_routine_row_with_j1_stop_side_plus_one_seeks_and_defines_the_plus_stop():
    pytest.importorskip("mujoco")
    from sim2real.sim.homing.fullarm_plant import J1, arm_prior
    from sim2real.sim.homing.fullarm_routine import make_row

    prior = arm_prior()
    procedure = make_row("fast single @ READY", home_j1=True, j1_stop_side=+1)
    steps = {s.name: s for s in procedure.plan(prior, [None]).steps}
    seek = steps["J1 seeks its stop"]
    command = {c.joint: c for c in seek.commands}[J1]
    assert command.distance > math.radians(96.0 + 5.0)
    assert math.degrees(seek.define_position[J1]) == pytest.approx(89.975, abs=0.01)
    assert command.feedforward_effort > 0.0  # J1's gravity on the + half of the sweep holds it up the other way
    assert ("J1 seeks its stop", J1, +1, "define") in procedure.evidence_plan
