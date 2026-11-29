"""Device-free W0.8 tests through the same HardwareInterface and runner as skills."""

from __future__ import annotations

import math

import numpy as np
import pytest

from robot_msgs.control import HardwareInterface, JointCommand, JointCommandSequence, JointTable, Servo, run_sequence
from robot_msgs.control.primitives import Command, Delay
from robot_msgs.robot import RobotConfig
from sim2real.hardware import ClawTwinConfig, FivebarTwinConfig, FullArmContactTwinConfig, Ur5eTwinConfig
from sim2real.hardware.claw_twin import ClawWorld
from sim2real.hardware.fivebar_twin import FivebarWorld
from sim2real.hardware.fullarm_twin import FullArmContactWorld
from sim2real.hardware.ur5e_twin import Ur5eWorld


FIVEBAR_NAMES = ("revolute_3", "revolute_6", "revolute_7", "revolute_11", "revolute_14", "revolute_17")
FULLARM_NAMES = (*FIVEBAR_NAMES, "revolute_5")
UR5E_NAMES = ("shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint")


def open_twin(backend, names):
    table = JointTable(joints={
        joint: Servo(can_id=31 + index, sign=(-1.0 if index % 2 == 0 else 1.0), offset_rad=0.19)
        for index, joint in enumerate(names)
    })
    return HardwareInterface.from_robot_description(None, backend, config=RobotConfig.for_hardware("sim", table))


def run_commands(hw, commands, duration):
    return run_sequence(hw, JointCommandSequence(
        joint_names=hw.joint_names,
        steps=(Command(tuple(commands)), Delay(duration)),
    ))


@pytest.mark.parametrize("robot", ("fivebar", "ur5e"))
def test_multijoint_encoder_define_preserves_physics_and_records_named_truth(robot):
    pytest.importorskip("mujoco")
    pytest.importorskip("robot_controllers")
    if robot == "fivebar":
        names = FIVEBAR_NAMES
        world = FivebarWorld(encoder_offset={"j1": 0.23, "c1": -0.41})
        config = FivebarTwinConfig(world)
    else:
        names = UR5E_NAMES
        world = Ur5eWorld(encoder_offset={names[0]: 0.23, names[2]: -0.41}, payload_kg=1.6)
        config = Ur5eTwinConfig(world)
    errors = []
    with open_twin(config, names) as hw:
        original = hw.read()
        assert original.name == original.truth.name == names
        assert original.header.stamp == original.truth.header.stamp
        np.testing.assert_allclose(original.position - original.truth.position, [0.23, 0, -0.41, 0, 0, 0], atol=0.002)
        assert original.joint_state().position_of(names[0]) != original.truth.of(names[0])
        run = run_commands(hw, [
            JointCommand.define(names[0], original.truth.of(names[0])),
            JointCommand.define(names[2], original.truth.of(names[2])),
        ], 0.16)
        assert run.status == "done"
        observed = run.states[-1]
        for joint in (names[0], names[2]):
            errors.append(abs(math.degrees(observed.joint_state().position_of(joint) - observed.truth.of(joint))))
        assert observed.header.stamp > original.header.stamp
        assert max(errors) < 0.1
        assert math.degrees(abs(observed.truth.of(names[0]) - original.truth.of(names[0]))) < 2.0
    print(f"{robot} define errors versus physical truth (degrees): {errors}")


def test_bench_stop_and_brake_modes_have_distinct_applied_torque():
    pytest.importorskip("mujoco")
    pytest.importorskip("robot_controllers")
    joint = UR5E_NAMES[0]
    torques = {}
    for mode in ("stop", "brake"):
        with open_twin(Ur5eTwinConfig(Ur5eWorld()), UR5E_NAMES) as hw:
            pulse = run_commands(hw, [JointCommand.effort(joint, 7.0, max_effort=10.0)], 0.18)
            assert pulse.status == "done"
            response = run_commands(hw, [getattr(JointCommand, mode)(joint)], 0.12)
            torques[mode] = max(abs(s.truth.effort[s.name.index(joint)]) for s in response.states[4:])
    assert torques["stop"] < 1e-12
    assert torques["brake"] > 0.01
    print(f"UR5e stop/brake peak applied torque (N m): {torques}")


def test_fullarm_push_is_applied_only_while_joint_is_limp():
    pytest.importorskip("mujoco")
    pytest.importorskip("moteus_servo")
    pytest.importorskip("robot_models")
    from sim2real.sim.homing.fullarm_plant import ArmStart

    start = ArmStart("near ready", 69.1, 127.4, (45.6, -91.7, 57.8), 14.8, -1, -2.3)
    world = FullArmContactWorld(start=start, settle_s=0.0, cogging=False, belt_top_m=0.0)
    joint = FULLARM_NAMES[0]
    positions = {}
    for mode in ("untouched", "pushed", "held", "held-with-push"):
        with open_twin(FullArmContactTwinConfig(world), FULLARM_NAMES) as hw:
            observed = hw.read()
            assert observed.truth.name == FULLARM_NAMES
            assert observed.truth.meta["belt_top_m"] == world.belt_top_m
            if mode in ("pushed", "held-with-push"):
                hw.backend.push(joint, torque_nm=1.3, duration_s=0.20)
            instruction = (JointCommand.hold(joint, max_effort=8.0)
                           if mode.startswith("held") else JointCommand.stop(joint))
            response = run_commands(hw, [instruction], 0.22)
            assert response.status == "done"
            positions[mode] = math.degrees(response.states[-1].truth.of(joint))
    assert abs(positions["pushed"] - positions["untouched"]) > 0.05
    assert positions["held-with-push"] == pytest.approx(positions["held"], abs=1e-10)
    print(f"Full arm J1 after each push scenario (degrees): {positions}")


@pytest.mark.parametrize("hidden_item_m", (None, 0.019))
def test_claw_pad_and_item_contact_are_physical(hidden_item_m):
    pytest.importorskip("mujoco")
    hidden_pad_m = 0.0022
    reach_m = 0.06
    bare_stop_rad = 0.12
    world = ClawWorld(closed_stop_rad=bare_stop_rad, open_stop_rad=1.65, pad_offset_m=hidden_pad_m,
                      item_width_m=hidden_item_m, jaw_reach_m=reach_m, start_rad=0.9)
    with open_twin(ClawTwinConfig(world), ("claw",)) as hw:
        run = run_commands(hw, [JointCommand.effort("claw", -0.18, max_effort=0.2)], 1.6)
        assert run.status == "done"
        end = run.states[-1]
        assert end.truth.stop_effort[0] > 0.1
        measured_width = reach_m * math.sin(end.joint_state().position_of("claw") - bare_stop_rad) - 2 * hidden_pad_m
        error_mm = abs(measured_width - (hidden_item_m or 0.0)) * 1000.0
        assert error_mm < 0.2
        assert end.truth.meta["pad_offset_m"] == hidden_pad_m
        assert end.truth.meta["closed_stop_rad"] == bare_stop_rad
        assert end.truth.meta["open_stop_rad"] == 1.65
    print(f"Claw contact width error (mm), hidden item={hidden_item_m}: {error_mm:.4f}")


def test_fullarm_belt_plane_belongs_to_its_own_world():
    pytest.importorskip("mujoco")
    pytest.importorskip("moteus_servo")
    pytest.importorskip("robot_models")
    hidden_roll_deg = 2.0
    first = FullArmContactTwinConfig(FullArmContactWorld(
        settle_s=0.0, cogging=False, belt_top_m=-0.1, belt_tilt_rad=(math.radians(hidden_roll_deg), 0.0),
    ))
    second = FullArmContactTwinConfig(FullArmContactWorld(settle_s=0.0, cogging=False, belt_top_m=0.0))
    with open_twin(first, FULLARM_NAMES) as tilted, open_twin(second, FULLARM_NAMES) as level:
        tilted_plane = tilted.backend.belt_plane()
        level_plane = level.backend.belt_plane()
        measured_roll_deg = math.degrees(math.atan2(-tilted_plane.b, tilted_plane.c))
        assert measured_roll_deg == pytest.approx(hidden_roll_deg)
        np.testing.assert_allclose(level_plane.coef, [0.0, 0.0, 1.0, 0.0], atol=1e-12)
        for hw in tilted, level:
            pose = hw.backend.tool_pose()
            assert math.isfinite(pose.position.x)
    print(f"Full arm belt roll error (degrees): {abs(measured_roll_deg - hidden_roll_deg):.8f}")


def test_fullarm_raised_tilted_belt_collision_matches_physical_geometry():
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("moteus_servo")
    pytest.importorskip("robot_models")
    # Measured closed-chain joint pose from the belt-probe twin. Keep passive axes in this frame.
    measured = {
        "revolute_3": 0.07474923933881743, "revolute_6": 1.0833221419500376,
        "revolute_8": 0.055356817007299775, "revolute_11": 1.204149333824365,
        "revolute_14": 1.2919046214846517, "revolute_17": 0.16051772457340907,
        "revolute_5": 0.05, "revolute_7": 1.7811205496761697,
        "revolute_34": -0.6572289021900071,
    }

    def collision(hw):
        model = hw.backend.plant.rig.model
        data = mujoco.MjData(model)
        for joint, position in measured.items():
            data.qpos[int(model.joint(joint).qposadr[0])] = position
        mujoco.mj_forward(model, data)
        belt = model.geom("belt").id
        tip = model.geom("prim_hard_stop_3_1").id
        distance = mujoco.mj_geomDistance(model, data, belt, tip, 1.0, None)
        contacts = [pair.dist for pair in data.contact if {pair.geom1, pair.geom2} == {belt, tip}]
        return distance, contacts

    raised = FullArmContactWorld(settle_s=0.0, belt_top_m=0.087, belt_tilt_rad=tuple(map(math.radians, (-0.75, 0.9))))
    level = FullArmContactWorld(settle_s=0.0, belt_top_m=0.0)
    with (open_twin(FullArmContactTwinConfig(raised), FULLARM_NAMES) as tilted,
          open_twin(FullArmContactTwinConfig(level), FULLARM_NAMES) as nominal):
        reference, contacts = collision(tilted)
        print(f"Tilted belt overlap {reference * 1000:.7f} mm, solver pair depths {[depth * 1000 for depth in contacts]} mm")
        assert reference < -0.005
        assert contacts and min(contacts) == pytest.approx(reference, abs=1e-9)
        level_gap, level_contacts = collision(nominal)
        assert level_gap > 0 and not level_contacts


def test_fullarm_c1_contact_shift_moves_only_the_physical_upper_stop():
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("moteus_servo")
    pytest.importorskip("robot_models")
    c1 = "revolute_7"
    offset = math.radians(0.5)
    encoder_offset = 0.23
    shifted_world = FullArmContactWorld(settle_s=0.0, encoder_offset={c1: encoder_offset},
                                       c1_contact_offset_rad=offset)
    nominal_world = FullArmContactWorld(settle_s=0.0, encoder_offset={c1: encoder_offset})

    def gap(hw, side, angle):
        plant = hw.backend.plant
        model = plant.rig.model
        data = mujoco.MjData(model)
        data.qpos[:] = plant.sim.data.qpos
        data.qpos[int(model.joint(c1).qposadr[0])] = angle
        mujoco.mj_kinematics(model, data)
        prefix = f"stopprim_{c1}_{side}"
        return mujoco.mj_geomDistance(model, data, model.geom(f"{prefix}_fixed").id,
                                      model.geom(f"{prefix}_moving").id, 1.0, None)

    with (open_twin(FullArmContactTwinConfig(shifted_world), FULLARM_NAMES) as shifted,
          open_twin(FullArmContactTwinConfig(nominal_world), FULLARM_NAMES) as nominal):
        initial = shifted.read()
        stock = nominal.read()
        assert initial.truth.of(c1) == stock.truth.of(c1)
        assert initial.joint_state().position_of(c1) == stock.joint_state().position_of(c1)
        assert initial.joint_state().position_of(c1) - initial.truth.of(c1) == pytest.approx(encoder_offset, abs=0.002)
        angle = math.radians(195)
        stock_gap = gap(nominal, "upper", angle)
        shifted_gap = gap(shifted, "upper", angle)
        assert abs(shifted_gap - stock_gap) > 0.0001
        assert gap(shifted, "upper", angle + offset) == pytest.approx(stock_gap, abs=1e-9)
        assert gap(shifted, "lower", angle) == gap(nominal, "lower", angle)
    print(f"Physical C1 upper gap at 195°: stock {stock_gap * 1000:.4f} mm, shifted {shifted_gap * 1000:.4f} mm")


def test_claw_hidden_open_stop_and_define_are_independent():
    pytest.importorskip("mujoco")
    hidden_open_rad = 1.63
    world = ClawWorld(open_stop_rad=hidden_open_rad, pad_offset_m=0.002, encoder_offset_rad=-0.3, start_rad=0.9)
    with open_twin(ClawTwinConfig(world), ("revolute_5",)) as hw:
        joint = hw.joint_names[0]
        run = run_commands(hw, [JointCommand.effort(joint, 0.18, max_effort=0.2)], 1.0)
        assert run.status == "done"
        at_stop = run.states[-1]
        assert at_stop.truth.stop_effort[0] < -0.1
        error_deg = abs(math.degrees(at_stop.truth.of(joint) - hidden_open_rad))
        assert error_deg < 0.02
        measured_offset_rad = at_stop.joint_state().position_of(joint) - at_stop.truth.of(joint)
        assert measured_offset_rad == pytest.approx(world.encoder_offset_rad)
        redefined = run_commands(hw, [JointCommand.define(joint, hidden_open_rad)], 0.10)
        assert redefined.status == "done"
        last = redefined.states[-1]
        assert last.joint_state().position_of(joint) == pytest.approx(hidden_open_rad, abs=0.002)
        assert last.truth.of(joint) == pytest.approx(hidden_open_rad, abs=0.002)
    print(f"Claw opening error (degrees): {error_deg:.8f}")
