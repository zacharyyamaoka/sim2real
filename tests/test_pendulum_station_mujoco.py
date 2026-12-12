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


# ---- T5 against a planted gear (the dispatcher's option (b), 2026-12-11): judged, right stiffness passes, wrong one fails ----
@pytest.mark.parametrize("can_id,hidden_stiffness", [(15, 30.0), (15, 120.0), (11, 300.0), (11, 1200.0)])
def test_t5_is_judged_against_a_planted_gear(can_id, hidden_stiffness, monkeypatch):
    pytest.importorskip("gear_backlash")
    schedule = pytest.importorskip("bam_rack_twin.schedule")
    from sim2real.cards.servo_gates import SERVO
    from sim2real.metrics.servo_gates import evaluate

    _, record = schedule.record_twin(can_id)
    station = dataclasses.replace(acceptance.station(f"pendulum_can{can_id}"), gravity_nm=record.gravity_nm,
                                  bottom_rad=record.gravity_bottom_rad)
    planted = dataclasses.replace(record, backlash_rad=0.004, gear_stiffness_nm_rad=hidden_stiffness,
                                  rotor_inertia_fraction=0.5, output_friction_fraction=0.0,
                                  friction_lugre=None, frictionloss_nm=0.0, damping_nm_s_rad=0.0)
    monkeypatch.setattr(schedule, "record_twin", lambda station_id: ("hidden validation copy", planted))

    def t5(blind):
        return next(g for g in evaluate({"encoder_blind": blind}, SERVO, allocation_mrad=station.stop_allocation_mrad) if g.id == "T5")

    right = acceptance.encoder_blind_facts(station, "mujoco")
    assert not right.get("rigid_twin") and right["twin_stiffness_nm_rad"] == hidden_stiffness
    assert t5(right).status == "pass"
    if hidden_stiffness == 300.0:  # one wrong claim through the same path: the twin says 3x stiffer than the plant
        monkeypatch.setattr(acceptance, "twin_gear", lambda st, backend: {"backlash_rad": 0.004, "gear_stiffness_nm_rad": 900.0})
        wrong = acceptance.encoder_blind_facts(station, "mujoco")
        assert t5(wrong).status == "fail"
