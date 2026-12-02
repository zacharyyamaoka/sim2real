"""CAN 15's deployment module has CAN 11's shape (sim2real.hardware.pendulum), so a station-agnostic driver swaps one for the other."""

from __future__ import annotations

from sim2real.hardware import pendulum, pendulum_can15


def test_same_names_as_can11():
    for name in ("NAME", "JOINT", "CAN_ID", "ADAPTER", "BUS", "DEVICE", "ROBOT_CONFIG", "SERVO", "board_pid", "servo_values", "twin_parameters"):
        assert hasattr(pendulum_can15, name), name
        assert type(getattr(pendulum_can15, name)) is type(getattr(pendulum, name)), name


def test_can15_on_the_rack_adapter():
    config = pendulum_can15.ROBOT_CONFIG
    assert config.name == "pendulum_can15"
    assert config.joints.bus == pendulum.BUS  # one fdcanusb (272813EF) carries both stations
    assert dict(config.joints.joints) == {"can15_hinge": config.joints.joints["can15_hinge"]}
    assert config.joints.joints["can15_hinge"].can_id == 15
    assert config.transports.buses == {"fdcanusb:272813EF": "/dev/serial/by-id/usb-mjbots_fdcanusb_272813EF-if00"}


def test_servo_values_strip_the_instance_prefix():
    assert pendulum_can15.servo_values({"can15.gravity_nm": 0.117, "damping_nm_s_rad": 0.0078, "backlash_rad": None}) == {
        "gravity_nm": 0.117, "damping_nm_s_rad": 0.0078}
    assert pendulum_can15.servo_values({"can15": {"gravity_nm": 0.117}}) == {"gravity_nm": 0.117}
