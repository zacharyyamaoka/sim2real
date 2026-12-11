import numpy as np
import pytest

from sim2real.fit.rotor_impulse import fit


def test_calibration_recovers_hidden_inertia_and_friction_from_encoder_and_torque():
    time = np.arange(0, 4, .001)
    position = 0.3 * np.sin(3 * time) + 0.1 * np.cos(8 * time)
    velocity = 0.9 * np.cos(3 * time) - 0.8 * np.sin(8 * time)
    accel = -2.7 * np.sin(3 * time) - 6.4 * np.cos(8 * time)
    torque = .002 * accel + .05 * np.tanh(velocity / .01) + .003 * velocity
    measured = position + np.random.default_rng(56).normal(0.0, 2e-5, len(time))
    result = fit([{"t": time, "q": measured, "tau": torque / 1.1}], torque_gain=1.1)
    assert result.inertia_kg_m2 == pytest.approx(.002, rel=.03)
    assert result.coulomb_nm == pytest.approx(.05, rel=.03)
    assert result.viscous_nm_s_rad == pytest.approx(.003, rel=.05)


def test_absent_or_stationary_tapes_cannot_produce_a_fit():
    with pytest.raises(ValueError, match="at least one"):
        fit([])
    time = np.arange(0, 1, .001)
    with pytest.raises(ValueError, match="excite"):
        fit([{"t": time, "q": np.zeros_like(time), "tau": np.zeros_like(time)}])
