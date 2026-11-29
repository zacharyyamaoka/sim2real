"""Device-free define-zero checks for the rack board seam and the two MuJoCo backends."""

from __future__ import annotations

import math
from types import SimpleNamespace

import pytest
from robot_msgs.control import BackendUnavailable, HardwareInterface, JointTable, Servo, ServoCommand
from robot_msgs.robot import RobotConfig
from robot_msgs.std import Header

from sim2real.hardware import MjcfConfig, MujocoConfig, ReadInvalid, RealConfig
from sim2real.hardware import pendulum


def _stop(names, stamp=0.0):
    return ServoCommand(name=names, position=[math.nan], mode=("stop",), header=Header(stamp=stamp))


def _position(names, target, stamp=0.0):
    return ServoCommand(
        name=names,
        position=[target],
        stiffness=[8.0],
        damping=[0.8],
        header=Header(stamp=stamp),
    )


@pytest.fixture
def fake_board(monkeypatch):
    from test_hardware_interface import FakeRack

    rack = FakeRack()
    output_per_board = 0.25
    joint = pendulum.JOINT
    table = JointTable(joints={
        joint: Servo(can_id=11, bus=pendulum.BUS, sign=-1, offset_rad=0.15),
    })
    config = RobotConfig.for_hardware("fake", table, {pendulum.BUS: pendulum.DEVICE})
    wire = SimpleNamespace(
        position_rad=0.2, defines=[], reply_id=11, apply_define=True, readback_error_rad=0.0,
    )

    def reply():
        return {"q": wire.position_rad, "qd": 0.0, "tau": 0.0, "mode": 10.0, "fault": 0.0, "voltage": 36.0}

    original_stations = rack.stations

    def stations():
        return {**original_stations(), 11: SimpleNamespace(
            output_per_board=output_per_board,
            retired=None,
            output_pid=lambda: SimpleNamespace(kp=200.0, kd=4.0),
        )}

    def make_controller(can_id, port, transport):
        rack.calls.append("controller")

        async def query():
            rack.calls.append("query")
            return SimpleNamespace(id=can_id, values=reply())

        async def set_output_exact(*, position, query):
            assert query
            assert rack._lock_handles
            assert "require_frame_pass" in rack.calls and "preflight" in rack.calls
            rack.calls.append("set_output_exact")
            wire.defines.append(position)
            if wire.apply_define:
                wire.position_rad = position * math.tau + wire.readback_error_rad
            return SimpleNamespace(id=wire.reply_id, values=reply())

        return SimpleNamespace(query=query, set_output_exact=set_output_exact)

    monkeypatch.setattr(rack, "stations", stations)
    monkeypatch.setattr(rack, "_real_controller", make_controller)
    monkeypatch.setattr(rack, "_reply", reply)

    return rack, wire, config, output_per_board


def test_real_define_is_refused_by_default_before_a_wire_write(fake_board):
    rack, wire, config, _ = fake_board
    backend = RealConfig().build(None, config, stack=rack.stack())
    with HardwareInterface(config.joints, backend=backend) as hw:
        before = tuple(rack.calls)
        with pytest.raises(BackendUnavailable, match="define"):
            hw.write(_stop(hw.joint_names), {pendulum.JOINT: -0.45})
        assert tuple(rack.calls) == before
        assert wire.defines == []


def test_real_define_uses_board_turns_and_translates_the_original_travel_window(fake_board):
    rack, wire, config, output_per_board = fake_board
    backend = RealConfig(allow_define=True).build(None, config, stack=rack.stack())
    with HardwareInterface(config.joints, backend=backend) as hw:
        # Move partway through the original window before assigning a very different reading.
        wire.position_rad += 0.1
        hw.write(_position(hw.joint_names, -0.46), {pendulum.JOINT: -0.45})
        assert wire.defines == pytest.approx([0.6 / output_per_board / math.tau])
        start = rack.calls.index("set_output_exact")
        assert rack.calls[start - 1] == "query"
        assert rack.calls[start + 1].startswith("position q=+2.4400")
        assert hw.read().position == pytest.approx([-0.45])
        assert backend.home_rad == pytest.approx(0.6 - 0.1 * output_per_board)
        # The shifted opening reference still bounds travel, including a later ordinary write.
        with pytest.raises(rack.GuardAbort, match="past travel_rad"):
            hw.write(_position(hw.joint_names, -0.49))
        assert sum(call.startswith("position") for call in rack.calls) == 1


def test_bad_exact_output_reply_never_sends_the_following_motion(fake_board):
    rack, wire, config, _ = fake_board
    backend = RealConfig(allow_define=True).build(None, config, stack=rack.stack())
    with HardwareInterface(config.joints, backend=backend) as hw:
        wire.reply_id = 12
        with pytest.raises(ReadInvalid, match="define.*board 12"):
            hw.write(_position(hw.joint_names, -0.46), {pendulum.JOINT: -0.45})
        assert len(wire.defines) == 1
        assert not any(call.startswith("position") for call in rack.calls)
        with pytest.raises(ReadInvalid, match="encoder frame unknown"):
            hw.write(_position(hw.joint_names, -0.46))


def test_unapplied_define_fails_the_shifted_guard_and_blocks_later_motion(fake_board):
    rack, wire, config, _ = fake_board
    backend = RealConfig(allow_define=True).build(None, config, stack=rack.stack())
    with HardwareInterface(config.joints, backend=backend) as hw:
        wire.apply_define = False
        with pytest.raises(rack.GuardAbort, match="travel guard"):
            hw.write(_position(hw.joint_names, -0.46), {pendulum.JOINT: -0.45})
        with pytest.raises(ReadInvalid, match="encoder frame unknown"):
            hw.write(_position(hw.joint_names, -0.46))
        assert not any(call.startswith("position") for call in rack.calls)
        hw.write(_stop(hw.joint_names))
        assert rack.calls[-1] == "set_stop"


@pytest.mark.parametrize("apply_define", [False, True], ids=["ignored", "partial"])
def test_unconfirmed_small_define_blocks_motion_inside_the_travel_window(fake_board, apply_define):
    rack, wire, config, _ = fake_board
    backend = RealConfig(allow_define=True).build(None, config, stack=rack.stack())
    with HardwareInterface(config.joints, backend=backend) as hw:
        wire.apply_define = apply_define
        # A 2 mrad board-side residual is only 0.5 mrad in this joint's output frame.
        wire.readback_error_rad = 0.002
        old_home = backend.home_rad
        with pytest.raises(ReadInvalid, match="define.*readback"):
            hw.write(_position(hw.joint_names, 0.095), {pendulum.JOINT: 0.096})
        assert len(wire.defines) == 1
        assert backend.home_rad == old_home
        with pytest.raises(ReadInvalid, match="encoder frame unknown"):
            hw.write(_position(hw.joint_names, 0.095))
        assert not any(call.startswith("position") for call in rack.calls)


def test_define_accepts_one_output_register_quantum_at_readback(fake_board):
    rack, wire, config, _ = fake_board
    backend = RealConfig(allow_define=True).build(None, config, stack=rack.stack())
    with HardwareInterface(config.joints, backend=backend) as hw:
        # The rack's position register stores output position at 2^-16 rev.
        wire.readback_error_rad = math.tau / 2**16
        hw.write(_position(hw.joint_names, 0.095), {pendulum.JOINT: 0.096})
        assert sum(call.startswith("position") for call in rack.calls) == 1


def _sim_backend(kind, tmp_path):
    pytest.importorskip("mujoco")
    config = RobotConfig.for_hardware("define-oracle", JointTable(joints={pendulum.JOINT: Servo(can_id=11)}))
    if kind == "mjcf":
        scene = tmp_path / "hinge.xml"
        scene.write_text(
            '<mujoco><option gravity="0 0 0" timestep="0.001"/><worldbody><body>'
            f'<joint name="{pendulum.JOINT}" damping="0.02"/>'
            '<geom type="sphere" size="0.1" pos="0.2 0 0" mass="1"/>'
            '</body></worldbody></mujoco>',
            encoding="utf-8",
        )
        return HardwareInterface.from_robot_description(
            None, MjcfConfig(model=str(scene), initial_rad=0.17), config=config,
        )

    pytest.importorskip("bam_rack_twin")
    from bam_rack_twin.twin import TwinParameters
    from moteus_servo.types import MoteusPidConfig

    truth = TwinParameters(
        version="define-oracle",
        armature_kg_m2=0.12,
        frictionloss_nm=0.0,
        damping_nm_s_rad=0.1,
        gravity_scale=1.0,
        bare_hinge=True,
        gravity_nm=4.5,
        gravity_bottom_rad=-0.2,
    )
    frame_offset = 0.17
    config_backend = MujocoConfig(
        clock=kind,
        frame_offset_rad=frame_offset,
        initial_rad=truth.gravity_bottom_rad - frame_offset,
        scene_dir=str(tmp_path),
        pid=MoteusPidConfig(kp=200.0, ki=0.0, kd=4.0),
    )
    return HardwareInterface.from_robot_description(None, config_backend, config=config, parameters=truth)


@pytest.mark.parametrize("kind", ["mjcf", "steps", "stamps"])
def test_sim_define_relabels_measurements_and_targets_without_changing_the_plant(kind, tmp_path):
    with _sim_backend(kind, tmp_path) as shifted, _sim_backend(kind, tmp_path) as reference:
        before = shifted.read()
        # Declare a new reading with a stop, then issue matching physical commands in both frames.
        label = -0.63
        shift = label - float(before.position[0])
        for index in range(10):
            state = shifted.read()
            stamp = state.header.stamp
            if index == 0:
                shifted.write(_stop(state.name, stamp), {pendulum.JOINT: label})
                reference.write(_stop(state.name, stamp))
            else:
                target = float(before.position[0]) + 0.05
                shifted.write(_position(state.name, target + shift, stamp))
                reference.write(_position(state.name, target, stamp))
            if kind == "stamps":
                shifted.backend.advance(stamp + shifted.period_s)
                reference.backend.advance(stamp + reference.period_s)
            observed, expected = shifted.read(), reference.read()
            assert observed.position == pytest.approx(expected.position + shift, abs=1e-11)
            assert observed.truth.position == pytest.approx(expected.truth.position, abs=1e-11)
            assert observed.velocity == pytest.approx(expected.velocity, abs=1e-11)
            assert observed.effort == pytest.approx(expected.effort, abs=1e-10)
        assert abs(float(expected.truth.position[0]) - float(before.truth.position[0])) > 1e-4


@pytest.mark.parametrize("kind", ["mjcf", "steps"])
def test_sim_rejects_a_define_outside_its_one_finite_servo_key(kind, tmp_path):
    with _sim_backend(kind, tmp_path) as hw:
        backend = hw.backend
        before = backend.read()
        for defines in ({backend.key: math.nan}, {"some-other-key": 0.0}):
            with pytest.raises(ValueError, match="define"):
                backend.write(_stop(before.name), defines)
        after = backend.read()
        assert after.header.stamp == before.header.stamp
        assert after.position == pytest.approx(before.position)
