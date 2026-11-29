"""configure on the pendulum's simulated backends: describe -> validate -> set -> read back (robot_msgs HardwareInterface.configure).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/like_keras/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_hardware_configure.py

WHY (Zach, 2026-11-28, hardware_interface_agent specs/source): configure is a standard channel of every hardware interface, and it
counts only when a set value reads back from the running backend and a value outside the declared range is refused.
The declared ranges are the stock's own numbers (commands.py WHY): cap <= the board's maximum_torque, period <= the board watchdog.
"""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip("bam_rack_twin", reason="the pendulum runs under bam_rack_twin's venv")
pytest.importorskip("mujoco", reason="the MuJoCo backend needs the sim extra")

from dataclass_values import meta, plain  # noqa: E402
from robot_msgs.control import HardwareInterface, ServoCommand  # noqa: E402

from sim2real.hardware import AnalyticalConfig, KinematicConfig, MujocoConfig, RemoteConfig, pendulum  # noqa: E402
from sim2real.hardware.commands import BOARD_MAX_TORQUE_NM, BOARD_WATCHDOG_S  # noqa: E402


@pytest.fixture(scope="module")
def station():
    from bam_rack_twin import schedule
    from bam_rack_twin.description import station_description

    return station_description(11), schedule.record_twin(11)[1]


CASES = {
    "mujoco": (MujocoConfig(cap_nm=3.0), True, {"cap_nm": 2.5}),
    "analytical": (AnalyticalConfig(cap_nm=3.0), True, {"cap_nm": 2.5}),
    "kinematic": (KinematicConfig(), False, {"period_s": 0.02}),
}


@pytest.mark.parametrize("name", CASES)
def test_describe_validate_set_read_back(station, name):
    rd, twin = station
    backend, needs_twin, change = CASES[name]
    hw = HardwareInterface.from_robot_description(rd, backend, config=pendulum.ROBOT_CONFIG, parameters=twin if needs_twin else None)
    try:
        described = hw.settings()
        assert "period_s" in described and meta(described["period_s"])["high"] <= BOARD_WATCHDOG_S
        if "cap_nm" in described:
            assert meta(described["cap_nm"])["high"] == BOARD_MAX_TORQUE_NM
        refused = {"cap_nm": BOARD_MAX_TORQUE_NM + 1.0} if "cap_nm" in described else {"period_s": BOARD_WATCHDOG_S * 2}
        before = {k: plain(v) for k, v in described.items()}
        with pytest.raises(ValueError):
            hw.configure(**refused)
        assert {k: plain(v) for k, v in hw.settings().items()} == before  # a refusal changes nothing
        assert hw.configure(**change) == change  # the read back, from the running backend's own settings()
        (key, value), = change.items()
        assert getattr(hw.backend.config, key) == value and hw.backend_config == hw.backend.config
        state = hw.read()  # the rebuilt backend runs
        hw.write(ServoCommand(name=state.name, position=np.asarray(state.position), velocity=np.zeros(1)))
        assert np.all(np.isfinite(hw.read().position))
    finally:
        hw.close()


def test_a_period_off_the_physics_grid_is_refused_by_the_rebuild(station):
    rd, twin = station
    hw = HardwareInterface.from_robot_description(rd, MujocoConfig(), config=pendulum.ROBOT_CONFIG, parameters=twin)
    try:
        dt = hw.backend.twin.physics_dt_s
        old = hw.backend
        with pytest.raises(ValueError, match="whole number of physics steps"):
            hw.configure(period_s=dt * 2.5)
        assert hw.backend is old  # the old backend keeps running
        hw.read()
    finally:
        hw.close()


def test_remote_declares_no_settings():
    assert not hasattr(RemoteConfig("unix:/nowhere"), "settings")  # the core owns the device's settings
