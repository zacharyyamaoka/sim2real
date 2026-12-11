"""Geared pendulum stiffness must respond to the load on an independently observed output."""
import dataclasses
import numpy as np
import pytest

from sim2real.hardware.gear_windup import fit_windup, pendulum_windup


@pytest.mark.parametrize("loads,twists", [
    ([], []), ([1, -1, 2, -2], []), ([1, -1, 2, -2], [0.002, -0.002, 0.002, -0.002]), ([1, 2, 3, 4], [0.1, 0.2, 0.3, 0.4]),
    ([1, -1, 1, -1], [1, -1, 1, -1]), ([1, -1, 2, -2], [0.0]*4),
    ([1, -1, 2, -2], [0.2, 0.3, np.nan, 0.0]), ([1, -1, np.nan, -2], [0.2]*4),
    ([1, -1, 2, -2], [-0.1, 0.1, -0.2, 0.2]),
])
def test_stiffness_requires_independent_load_and_windup(loads, twists):
    fit = fit_windup(loads, twists)
    assert not fit["stiffness_measured"] and fit["stiffness_nm_rad"] is None


@pytest.mark.parametrize("can_id,hidden_stiffness", [(15, 30.0), (15, 120.0), (11, 300.0), (11, 1200.0)])
def test_measure_effective_stiffness_of_a_loaded_mujoco_gear(can_id, hidden_stiffness, monkeypatch):
    pytest.importorskip("gear_backlash")
    pytest.importorskip("bam_rack_twin.schedule")
    from bam_rack_twin.schedule import record_twin
    from bam_rack_twin import schedule
    from sim2real.hardware import pendulum_acceptance as pa
    from sim2real.hardware.gear_windup import rack_windup

    _, record = record_twin(can_id)
    station = dataclasses.replace(pa.station(f"pendulum_can{can_id}"), gravity_nm=record.gravity_nm,
                                  bottom_rad=record.gravity_bottom_rad)
    # An independently planted gear. The pendulum supplies the load; zero bearing friction isolates the mesh.
    copy = dataclasses.replace(record, backlash_rad=0.004, gear_stiffness_nm_rad=hidden_stiffness,
                               rotor_inertia_fraction=0.5, output_friction_fraction=0.0,
                               friction_lugre=None, frictionloss_nm=0.0, damping_nm_s_rad=0.0)
    monkeypatch.setattr(schedule, "record_twin", lambda station_id: ("hidden validation copy", copy))
    fit = rack_windup(station, pa._robot_config(station))
    assert fit["stiffness_measured"]
    # The stock mesh limit is soft. The reported spring constant is the effective one under load.
    assert fit["stiffness_nm_rad"] == pytest.approx(hidden_stiffness, rel=0.06)
    assert fit["windup_gap_rad"] == pytest.approx(0.004, rel=0.01)
    assert len(fit["holds"]) == 8


@pytest.mark.parametrize("missing", ["effort", "position", "link_position"])
def test_missing_observation_mid_probe_refuses_measurement(missing):
    from types import SimpleNamespace

    samples = 0

    def read():
        nonlocal samples
        samples += 1
        state = SimpleNamespace(effort=[1.0], position=[0.1], truth=SimpleNamespace(meta={"link_position": 0.0}))
        if samples > 2:
            if missing == "link_position":
                state.truth.meta.clear()
            else:
                setattr(state, missing, None)
        return state

    hw = SimpleNamespace(read=read, write=lambda cmd: None, joint_names=("joint",), period_s=0.01)
    result = pendulum_windup(hw, bottom_rad=0.0, gravity_nm=1.0, cap_nm=1.0)
    assert not result["stiffness_measured"] and result["reason"] == "missing torque, motor or output angle"


def test_scale_error_without_mesh_windup_cannot_measure_stiffness():
    output = np.array([-1.0, 1.0, -0.8, 0.8, -0.5, 0.5, -0.3, 0.3])
    load = 0.123 * np.sin(output)
    twist = 0.006 * output + 0.002 * np.sign(load)
    assert not fit_windup(load, twist, output_angles=output)["stiffness_measured"]
    assert fit_windup(load, twist + load/30, output_angles=output)["stiffness_nm_rad"] == pytest.approx(30)


def test_drive_reporting_no_torque_cannot_pass_a_geometric_fit():
    from types import SimpleNamespace

    target = 0.0

    def write(command):
        nonlocal target
        target = float(command.position[0])

    def read():
        return SimpleNamespace(effort=[0.0], position=[target + 0.01 * np.sin(target)],
                               truth=SimpleNamespace(meta={"link_position": target}))

    hw = SimpleNamespace(read=read, write=write, joint_names=("joint",), period_s=0.01)
    result = pendulum_windup(hw, bottom_rad=0.0, gravity_nm=1.0, cap_nm=1.0)
    assert len(result["holds"]) == 8 and not result["stiffness_measured"]


def test_moving_link_cannot_be_scored_as_static_windup():
    from types import SimpleNamespace

    count = 0

    def read():
        nonlocal count
        count += 1
        angle = 0.01 * count
        return SimpleNamespace(effort=[1.0], position=[angle], truth=SimpleNamespace(meta={"link_position": angle}))

    hw = SimpleNamespace(read=read, write=lambda cmd: None, joint_names=("joint",), period_s=0.1)
    result = pendulum_windup(hw, bottom_rad=0.0, gravity_nm=1.0, cap_nm=1.0)
    assert not result["stiffness_measured"] and result["reason"] == "angles did not settle within the T5 gap resolution"
