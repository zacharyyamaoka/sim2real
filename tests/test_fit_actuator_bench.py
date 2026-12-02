"""The three pure fits robot_skills' CalibrateKt / CalibrateFriction hand their recordings to (2026-12-02): a torque scale from a weighed
mass (fit/known_mass.py, routine servo.known_mass), the two-sided breakaway (fit/breakaway.py, servo.breakaway_two_sided, lifted out of the
UR wrist rig) and load-dependent Coulomb friction beside the bench feedforward (fit/load_friction.py, BAM's M3).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/robot_msgs/src /home/bam/sim2real/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_fit_actuator_bench.py

Each recovers a hidden truth from synthetic measurements this file makes with its own arithmetic, a prior fails the same ruler, and a
mutation of the input (a sign flip) goes red. Pure numpy: no MuJoCo, no device. The full-arm proof is robot_skills'
tests/test_calibrate_actuators_twin.py, on the bam_fb_v2 twin.
"""

from __future__ import annotations

import math

import numpy as np
import pytest
from robot_msgs.trajectory import JointTrajectory

from sim2real.fit import breakaway, feedforward, known_mass, load_friction

# ---------------------------------------------------------------------------------------------------------------- known mass


def _known_mass_rows(scale, *, masses=(0.5,), sigma=0.01, seed=1, quadratic=0.0):
    """Per pose and mass, what a board reports extra (model / scale + noise) beside the model (m x a per-kg column)."""
    rng = np.random.default_rng(seed)
    per_kg = np.array([[3.78, -2.49, 0.60], [3.10, -1.80, 0.45], [2.40, -2.90, 0.71], [3.90, -1.20, 0.52]])  # N.m/kg, J2 C1 W1-like
    model, reported, which = [], [], []
    for mass in masses:
        for column in per_kg:
            true = mass * column
            board = true / np.asarray(scale) + quadratic * true * np.abs(true)
            model.append(true)
            reported.append(board + rng.normal(0.0, sigma, board.shape))
            which.append(mass)
    return np.array(reported), np.array(model), np.array(which)


def test_known_mass_recovers_each_drives_scale_and_the_unit_prior_fails():
    truth = np.array([1.11, 0.88, 1.07])
    reported, model, masses = _known_mass_rows(truth)
    found = known_mass.fit(reported, model, drives=("j2", "c1", "w1"), masses_kg=masses, min_model_nm=0.1)
    assert found.identified == ("j2", "c1", "w1")
    errors = np.abs(np.asarray(found.scale) / truth - 1.0)
    assert errors.max() <= 0.02, errors
    # the 95 % interval covers the truth about 95 % of the time (a per-seed check would fail one drive in twenty by design)
    covered = []
    for seed in range(300):
        draw = known_mass.fit(*_known_mass_rows(truth, seed=seed)[:2])
        covered += [low <= value <= high for (low, high), value in zip(draw.scale_ci95, truth, strict=True)]
    assert 0.90 <= np.mean(covered) <= 0.99, np.mean(covered)
    assert np.abs(1.0 / truth - 1.0).min() > 0.05, "the unit prior (scale 1) must fail the same 2 % ruler"
    assert all(found.by_drive[d].linear is None for d in found.drives), "one mass: no linearity claim"


def test_known_mass_sign_flip_is_refused_not_fitted():
    reported, model, _ = _known_mass_rows(np.array([1.11, 0.88, 1.07]))
    found = known_mass.fit(-reported, model, drives=("j2", "c1", "w1"))
    assert found.identified == ()
    assert all("sign" in found.by_drive[d].why for d in found.drives)


def test_known_mass_names_an_unexcited_drive_and_checks_linearity_over_two_masses():
    truth = np.array([1.11, 0.88, 1.07])
    reported, model, masses = _known_mass_rows(truth, masses=(0.5, 1.0))
    found = known_mass.fit(reported, model, drives=("j2", "c1", "w1"), masses_kg=masses, min_model_nm=0.9)
    assert "w1" not in found.identified and "no row carries" in found.by_drive["w1"].why
    assert found.by_drive["j2"].linear is True and set(found.by_drive["j2"].by_mass) == {0.5, 1.0}
    bent, model, masses = _known_mass_rows(truth, masses=(0.5, 1.0), quadratic=0.03)
    curved = known_mass.fit(bent, model, drives=("j2", "c1", "w1"), masses_kg=masses)
    assert curved.by_drive["j2"].linear is False, "a scale that changes with the load is not one line"


# ---------------------------------------------------------------------------------------------------------------- breakaway


def test_breakaway_reads_the_static_level_and_the_load_and_matches_the_wrist_rigs_old_arithmetic():
    static, load = 0.31, 0.07
    rng = np.random.default_rng(4)
    ups = static - load + rng.normal(0, 0.004, 3)
    downs = static + load + rng.normal(0, 0.004, 3)
    found = breakaway.two_sided(ups, downs, tick_nm=0.001)
    assert abs(found.static_nm - static) < 0.01 and abs(found.load_nm - load) < 0.01
    assert found.static_ci95[0] <= found.static_nm <= found.static_ci95[1]
    # the wrist rig's Breakaway.fit before the move (rig.py at 5507353), written out here as the oracle
    pairs = np.array([0.5 * (u + d) for u, d in zip(ups, downs)])
    rng0 = np.random.default_rng(0)
    boot = [float(np.median(rng0.choice(pairs, pairs.size))) for _ in range(200)]
    lo, hi = np.percentile(boot, (2.5, 97.5))
    assert found.static_nm == float(np.median(pairs))
    assert found.static_ci95 == (float(lo) - 0.001, float(hi) + 0.001)
    with pytest.raises(ValueError, match="never left"):
        breakaway.two_sided([0.3, math.nan], [0.4, 0.4])


# ---------------------------------------------------------------------------------------------------------------- load-dependent friction

DRIVES = ("a", "b")
TRUE = {"g": np.array([4.0, 1.5]), "fc0": np.array([0.55, 0.30]), "kl": np.array([0.08, 0.06]), "b": np.array([0.20, 0.05])}


def _regressor(q):
    """G(q) = Y(q) theta: one lumped term per drive, cos of its own angle (a toy two-drive arm)."""
    q = np.atleast_2d(q)
    y = np.zeros((len(q), 2, 2))
    y[:, 0, 0] = np.cos(q[:, 0])
    y[:, 1, 1] = np.cos(q[:, 1])
    return y


def _measured_torque(gravity, v, fc0, kl, b):
    """Solve tau = G + sign(v) (Fc0 + Kl |tau|) + b v (Kl < 1: tau keeps the sign of the rest)."""
    rest = gravity + np.sign(v) * fc0 + b * v
    return rest / (1.0 - np.sign(v) * kl * np.sign(rest))


def _sweeps(truth, *, sigma=0.01, seed=2):
    """Per drive, per pose (a light and a heavy one) and speed: one out-and-back sweep with the other drive held."""
    rng = np.random.default_rng(seed)
    runs, groups = {}, {}
    centers = {0: (0.2, 1.3), 1: (0.3, 1.2)}   # cos near 1 (heavy) and near 0.3 (light)
    for j in range(2):
        for center in centers[j]:
            for speed in (0.05, 0.15, 0.4):
                span = 0.25
                n = max(60, int(2 * span / speed / 0.01))
                out = np.linspace(center - span, center + span, n)
                q = np.concatenate([out, out[::-1]])
                v = np.concatenate([np.full(n, speed), np.full(n, -speed)])
                positions = np.tile([0.4, 0.4], (len(q), 1))
                positions[:, j] = q
                velocities = np.zeros_like(positions)
                velocities[:, j] = v
                gravity = (_regressor(positions) @ truth["g"])
                effort = gravity.copy()
                effort[:, j] = _measured_torque(gravity[:, j], v, truth["fc0"][j], truth["kl"][j], truth["b"][j])
                effort += rng.normal(0.0, sigma, effort.shape)
                name = f"{DRIVES[j]}@{center}/{speed}"
                runs[name] = JointTrajectory(t=np.arange(len(q)) * 0.01, joint_names=DRIVES, positions=positions, velocities=velocities,
                                             accelerations=np.zeros_like(positions), effort=effort)
                groups[name] = name
    return runs, groups


def test_load_term_fit_recovers_fc0_kl_and_gravity_where_the_plain_fit_cannot():
    runs, groups = _sweeps(TRUE)
    found = load_friction.fit(runs, _regressor, groups=groups, min_load_spread_nm=0.5)
    assert found.load_identified == (True, True)
    assert np.allclose(found.coulomb, TRUE["fc0"], atol=0.03), found.coulomb
    assert np.allclose(found.load, TRUE["kl"], atol=0.012), found.load
    assert np.allclose(found.damping, TRUE["b"], atol=0.03), found.damping
    assert np.allclose(found.theta, TRUE["g"], rtol=0.01), found.theta
    plain = found.plain
    assert isinstance(plain, feedforward.FeedforwardFit)
    # the plain odd-in-v fit reads each pose's Coulomb, Fc0 + Kl |G|, averaged: high on both drives, and its gravity carries Kl Fc0
    assert all(c > f + 0.05 for c, f in zip(plain.coulomb, TRUE["fc0"], strict=True)), plain.coulomb
    assert max(abs(p - t) for p, t in zip(plain.theta, TRUE["g"], strict=True)) > 0.02
    assert all(shift > 0.01 for shift in found.gravity_shift_nm)
    # the feedforward this fit commands is the torque the toy needed (the implicit solve, both directions, under the drive's gravity)
    q = np.array([[0.2, 0.3], [1.3, 1.2]])
    v = np.array([[0.1, -0.2], [-0.3, 0.05]])
    gravity = _regressor(q) @ TRUE["g"]
    needed = np.column_stack([_measured_torque(gravity[:, j], v[:, j], TRUE["fc0"][j], TRUE["kl"][j], TRUE["b"][j]) for j in range(2)])
    assert np.allclose(load_friction.predict_torque(gravity, TRUE["fc0"], TRUE["kl"], TRUE["b"], v), needed)
    assert np.allclose(found.torque(gravity, v), needed, atol=0.05)


def test_load_term_is_not_invented_from_noise_and_a_sign_flip_goes_red():
    flat = dict(TRUE, kl=np.zeros(2))
    runs, groups = _sweeps(flat)
    found = load_friction.fit(runs, _regressor, groups=groups, min_load_spread_nm=0.5)
    assert np.allclose(found.load, 0.0, atol=0.01)
    light = load_friction.fit(runs, _regressor, groups=groups, min_load_spread_nm=50.0)
    assert light.load_identified == (False, False) and light.load == (0.0, 0.0)
    # mutation: the board's torque with its sign flipped gives friction that pushes the motion (a red fit, never a pass)
    flipped = {name: JointTrajectory(t=run.t, joint_names=run.joint_names, positions=run.positions, velocities=run.velocities,
                                     accelerations=run.accelerations, effort=-run.effort) for name, run in _sweeps(TRUE)[0].items()}
    mutant = load_friction.fit(flipped, _regressor, groups=groups, min_load_spread_nm=0.5)
    assert not np.allclose(mutant.coulomb, TRUE["fc0"], atol=0.03)
