"""The tape and T5 must see the selected unit's transmission and its deployment's board limits."""
import dataclasses

import pytest

from sim2real.hardware import pendulum_acceptance as acceptance


@pytest.mark.parametrize("can_id", [11, 15])
def test_mujoco_tape_and_windup_use_the_named_stations_board_and_transmission(can_id, monkeypatch):
    pytest.importorskip("mujoco")
    schedule = pytest.importorskip("bam_rack_twin.schedule")
    from robot_msgs.control import HardwareInterface
    from sim2real.hardware.gear_windup import rack_windup

    named_twin = schedule.record_twin(can_id)[1]
    gear = dataclasses.replace(named_twin, backlash_rad=0.004, gear_stiffness_nm_rad=300., rotor_inertia_fraction=.5, output_friction_fraction=0.0)
    def select(can):
        assert can == can_id
        return "hidden geared plant", gear
    monkeypatch.setattr(schedule, "record_twin", select)

    station = acceptance.station(f"pendulum_can{can_id}")
    captures = []
    def capture(cls, description, backend, *, config, parameters):
        captures.append((backend, parameters))
        raise StopIteration("configuration captured at the hardware interface")
    monkeypatch.setattr(HardwareInterface, "from_robot_description", classmethod(capture))
    with pytest.raises(StopIteration, match="configuration captured"):
        acceptance.TwinStation(station, (), backend="mujoco")
    with pytest.raises(StopIteration, match="configuration captured"):
        rack_windup(station, acceptance._robot_config(station))
    assert len(captures) == 2
    for backend, parameters in captures:
        assert parameters.backlash_rad == gear.backlash_rad
        assert parameters.gear_stiffness_nm_rad == gear.gear_stiffness_nm_rad
        assert parameters.current_limit == (station.kt_nm_a, station.config["servo.max_current_A"])
        assert parameters.gravity_nm == station.gravity_nm and parameters.gravity_bottom_rad == station.bottom_rad
        assert parameters.frictionloss_nm == station.coulomb_nm
        assert backend.cap_nm == station.cap_nm
        assert (backend.pid.kp, backend.pid.ki, backend.pid.kd) == tuple(station.config[f"servo.pid_position.{key}"] for key in ("kp", "ki", "kd"))
