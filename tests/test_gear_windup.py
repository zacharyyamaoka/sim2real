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


# ---- a real camera's noise on the output angle (m2w12, 2026-12-11) ---------------------------------------------------
# WHY 0.05 deg (3.0'): the rack camera's (D405 218622276036, ArUco strip ids 8-15) frame-to-frame scatter while CAN 11 holds
# still, per hold sigma = std(diff(strip_deg)) / sqrt(2) over runs where the motor encoder moved < 0.002 rad, 8 tags seen:
# medians 0.0425 / 0.0361 / 0.0508 deg (p10-p90 0.021-0.091 deg) in
# /archive/datasets/bam_rig/rack_2026-12-02/acceptance_laned/tracks/{can11_heldout_b5,can11_b123_rt_2155,can11_holdsA}.json.
# The worst median, rounded up, is more than T5's 2' gap resolution, so a raw-spread settle rule never settles on the rack.
CAMERA_SIGMA_DEG = 0.05
CAMERA_FRAME_S = 0.133  # the same tracks' median wall-clock spacing: 7.5 frames/s
T5_RESOLUTION_RAD = np.radians(2.0 / 60.0)


def _camera(hw, sigma_deg, *, seed=0):
    """The output angle as the rack camera reports it: a new noisy frame every CAMERA_FRAME_S, repeated between frames."""
    from types import SimpleNamespace

    rng = np.random.default_rng(seed)
    every = max(1, round(CAMERA_FRAME_S / hw.period_s))
    reads, frame = 0, None

    def read():
        nonlocal reads, frame
        state = hw.read()
        meta = dict(state.truth.meta)
        if reads % every == 0:
            frame = meta["link_position"] + rng.normal(0.0, np.radians(sigma_deg))
        reads += 1
        meta["link_position"] = frame
        return SimpleNamespace(effort=state.effort, position=state.position, truth=SimpleNamespace(meta=meta))

    return SimpleNamespace(read=read, write=hw.write, joint_names=hw.joint_names, period_s=hw.period_s)


def _geared_pendulum(*, stiffness=300.0, gap=0.004, gravity=1.0, creep_rad_s=0.0):
    """A static geared pendulum: the motor sits at its target, the output lags it by the mesh twist, optionally creeping."""
    from types import SimpleNamespace

    target, reads = 0.0, 0

    def write(command):
        nonlocal target
        target = float(command.position[0])

    def read():
        nonlocal reads
        reads += 1
        load = gravity * np.sin(target)
        output = target - (gap / 2 * np.sign(load) + load / stiffness) + creep_rad_s * reads * 0.01
        return SimpleNamespace(effort=[gravity * np.sin(target)], position=[target], truth=SimpleNamespace(meta={"link_position": output}))

    return SimpleNamespace(read=read, write=write, joint_names=("joint",), period_s=0.01)


@pytest.mark.parametrize("can_id,hidden_stiffness", [(11, 300.0), (15, 30.0)])
def test_real_camera_noise_still_settles_and_recovers_the_planted_gear(can_id, hidden_stiffness, monkeypatch):
    pytest.importorskip("gear_backlash")
    pytest.importorskip("bam_rack_twin.schedule")
    from bam_rack_twin.schedule import record_twin
    from bam_rack_twin import schedule
    from sim2real.hardware import gear_windup
    from sim2real.hardware import pendulum_acceptance as pa

    _, record = record_twin(can_id)
    station = dataclasses.replace(pa.station(f"pendulum_can{can_id}"), gravity_nm=record.gravity_nm,
                                  bottom_rad=record.gravity_bottom_rad)
    copy = dataclasses.replace(record, backlash_rad=0.004, gear_stiffness_nm_rad=hidden_stiffness,
                               rotor_inertia_fraction=0.5, output_friction_fraction=0.0,
                               friction_lugre=None, frictionloss_nm=0.0, damping_nm_s_rad=0.0)
    monkeypatch.setattr(schedule, "record_twin", lambda station_id: ("hidden validation copy", copy))
    clean = gear_windup.pendulum_windup
    monkeypatch.setattr(gear_windup, "pendulum_windup", lambda hw, **kw: clean(_camera(hw, CAMERA_SIGMA_DEG), **kw))
    fit = gear_windup.rack_windup(station, pa._robot_config(station))
    assert fit.get("reason") is None and len(fit["holds"]) % 8 == 0
    # T5's draft tolerances on the gap: CI half-width inside 2', around the planted gap.
    # (No ratio check here: at this noise the encoder-scale term shares the load's shape with the compliance, so on CAN 15 it read
    # 1.015 on the first run, 2026-12-11; T5 reports that honestly as an unverified ratio, not a pass.)
    assert fit["windup_gap_ci_half_rad"] <= T5_RESOLUTION_RAD
    assert abs(fit["windup_gap_rad"] - 0.004) <= fit["windup_gap_ci_half_rad"]
    # The camera's noise is carried: no hold claims a mean better than its frames allow.
    assert all(h["output_se_rad"] > 0 for h in fit["holds"])
    # Stiffness: either honestly unmeasured, or a CI that holds the planted spring. Never a confident wrong number.
    if fit["stiffness_measured"]:
        low, high = fit["stiffness_ci95_nm_rad"]
        assert low <= hidden_stiffness <= high


def test_a_still_hold_under_real_camera_noise_settles():
    result = pendulum_windup(_camera(_geared_pendulum(), CAMERA_SIGMA_DEG), bottom_rad=0.0, gravity_nm=1.0, cap_nm=1.0)
    assert result.get("reason") is None and len(result["holds"]) % 8 == 0
    assert result["windup_gap_ci_half_rad"] <= T5_RESOLUTION_RAD
    assert abs(result["windup_gap_rad"] - 0.004) <= result["windup_gap_ci_half_rad"]


def test_a_creeping_hold_is_not_settled_under_real_camera_noise():
    # 1'/s of output creep: 20' over a 20 s hold, far above both the frame noise's standard error and T5's 2'.
    creep = np.radians(1.0 / 60.0)
    result = pendulum_windup(_camera(_geared_pendulum(creep_rad_s=creep), CAMERA_SIGMA_DEG), bottom_rad=0.0, gravity_nm=1.0, cap_nm=1.0)
    assert not result["stiffness_measured"] and result["reason"] == "angles did not settle within the T5 gap resolution"


@pytest.mark.parametrize("sigma_arcmin", [15.0, 30.0])
def test_a_camera_far_noisier_than_the_gap_resolution_never_passes_t5(sigma_arcmin):
    result = pendulum_windup(_camera(_geared_pendulum(), sigma_arcmin / 60.0), bottom_rad=0.0, gravity_nm=1.0, cap_nm=1.0)
    passes_t5 = result["stiffness_measured"] and result["windup_gap_ci_half_rad"] is not None \
        and result["windup_gap_ci_half_rad"] <= T5_RESOLUTION_RAD
    assert not passes_t5


def test_noise_carried_into_the_fit_widens_the_ci():
    output = np.array([-0.5, 0.5, -0.4, 0.4, -0.25, 0.25, -0.15, 0.15])
    load = np.sin(output)
    twist = 0.002 * np.sign(load) + load / 300.0  # a perfect fit: zero residual
    quiet = fit_windup(load, twist, output_angles=output, twist_se=[0.0] * 8)
    noisy = fit_windup(load, twist, output_angles=output, twist_se=[np.radians(0.01 / 60.0)] * 8)
    assert quiet["stiffness_measured"] and noisy["stiffness_measured"]
    assert noisy["windup_gap_ci_half_rad"] > quiet["windup_gap_ci_half_rad"]
    assert noisy["stiffness_ci95_nm_rad"][1] - noisy["stiffness_ci95_nm_rad"][0] > quiet["stiffness_ci95_nm_rad"][1] - quiet["stiffness_ci95_nm_rad"][0]
