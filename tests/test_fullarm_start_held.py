"""FullArmHomingPlant(start_held=True): an arm left at a normal pose is HELD there (Zach's homing spec, 2026-11-28: "Start the arms in a
normal position ... keep bam FB out of a singularity"). Unpowered, the five-bar falls from READY onto the belt beside its toggle; held, it
stays where it was placed (a PD sag of a few degrees), off the belt."""

import pytest

pytest.importorskip("mujoco")


def _start():
    from sim2real.sim.homing.fullarm_plant import ArmStart

    # the Homing Agent's old seed 2 draw: Craig (69.1, 127.4) near READY (65.2, 122.8), the arm the five-bar lane saw fall onto the belt
    return ArmStart("near READY", 69.1, 127.4, (45.6, -91.7, 57.8), 14.8, -1, -2.3, "seeded READY")


def _plant(held: bool):
    from sim2real.sim.homing import routine_check
    from sim2real.sim.homing.fullarm_plant import FullArmHomingPlant

    return FullArmHomingPlant(**routine_check.plant_kwargs("nominal"), j1_rack=True, start_held=held)


def test_held_start_stays_where_it_was_placed_and_off_the_belt():
    from sim2real.sim.homing.fullarm_plant import ROLE, J2, C1

    start = _start()
    plant = _plant(True)
    placed = plant.place(start)
    plant.reset(start)
    assert plant.start_belt == []
    model = plant.rig.model
    for joint in (J2, C1):
        import math

        placed_deg = math.degrees(placed[model.jnt_qposadr[model.joint(joint).id]])
        assert abs(plant.start_settled_deg[ROLE[joint]] - placed_deg) < 12.0, joint


def test_unheld_start_falls_onto_the_belt():
    plant = _plant(False)
    plant.reset(_start())
    assert plant.start_belt  # the default (every run before): the limp five-bar comes to rest on the belt
