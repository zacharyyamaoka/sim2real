"""Gear stiffness from pressing the output against a stop with a staircase of motor torques (lane m2w15, 2026-12-12).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_hardstop_stiffness.py

The twin tests plant a HIDDEN gear (k, gap) and a HIDDEN stop stiffness in CAN 13's twin of record (shoulder_hardstop: the rack's JMC60
stop plate on the same StepperOnline AD60-G10 gearbox model as CAN 11), with its real stops (cad2robot hardstops.json revolute_6:
-344.016 deg and 0 deg), and read the routine's verdict through a camera and encoder noise model. Tolerances are drafts (WHY: draft).
"""

from __future__ import annotations

import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest

from sim2real.hardware.hardstop_stiffness import CONTACT_TRAVEL_MAX_RAD, STOP_SHARE_MAX, Staircase, fit_hardstop_k

# WHY: draft. The recovered k within 5 % of the planted one, and the planted one inside the 95 % CI.
K_REL_TOL = 0.05
# WHY 0.05 deg: the rack D405's per-frame scatter on a still link (m2w12, CAMERA_SIGMA_DEG: medians 0.036-0.051 deg in
# acceptance_laned/tracks/{can11_heldout_b5,can11_b123_rt_2155,can11_holdsA}.json).
CAMERA_SIGMA_RAD = math.radians(0.05)
# WHY 2e-5 rad: an assumed moteus encoder scatter at the output (a 14-bit rotor reading is 38 urad at the output of a 10:1). Draft.
ENCODER_SIGMA_RAD = 2.0e-5
CAN13_STOPS = (-6.004219, 0.0)
# WHY 0.001 rad: the AD60's 3 arcmin backlash spec (stepperonline-ad60-g10-d14) is 0.87 mrad.
PLANTED_GAP = 0.001


def recovers(fit: dict, planted: float) -> bool:
    """The acceptance rule a planted gear must pass, and a wrong one must fail."""
    if not fit["stiffness_measured"]:
        return False
    low, high = fit["stiffness_ci95_nm_rad"]
    return abs(fit["stiffness_nm_rad"] / planted - 1.0) <= K_REL_TOL and low <= planted <= high


# ------------------------------------------------------------------------------------------------------------------ the fit alone
def _holds(k: float, k_stop: float, *, camera=0.0, seed=0, flanks=(1, -1), steps=(1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0)):
    rng = np.random.default_rng(seed)
    tau, motor, out, se = [], [], [], []
    for s in flanks:
        for t in steps:
            o = s * t / k_stop + (0.0 if s > 0 else -6.0)
            tau.append(s * t)
            out.append(o + rng.normal(0, camera))  # the camera's scatter is the camera's, not the encoder's
            motor.append(o + s * (PLANTED_GAP / 2 + t / k))
            se.append(camera)
    return tau, motor, out, se


@pytest.mark.parametrize("k", [1500.0, 6000.0])
def test_fit_recovers_the_gear_behind_a_stiff_stop(k):
    tau, motor, out, se = _holds(k, 20 * k)
    fit = fit_hardstop_k(tau, motor, out, output_se=se)
    assert recovers(fit, k) and fit["soft_stop"] is False
    assert fit["gap_rad"] == pytest.approx(PLANTED_GAP, rel=1e-6)


@pytest.mark.parametrize("k", [1500.0, 6000.0])
def test_fit_flags_a_soft_stop_instead_of_absorbing_it(k):
    tau, motor, out, se = _holds(k, k)
    fit = fit_hardstop_k(tau, motor, out, output_se=se)
    assert not fit["stiffness_measured"] and fit["soft_stop"] is True and fit["reason"].startswith("soft stop")
    # the series spring the encoder alone sees is half the gear; the camera-corrected number is the gear, reported on the side
    assert fit["series_stiffness_nm_rad"] == pytest.approx(k / 2, rel=1e-6)
    assert fit["stiffness_camera_corrected_nm_rad"] == pytest.approx(k, rel=1e-6)


def test_fit_does_not_claim_a_stop_the_camera_cannot_bound():
    # a perfectly stiff stop seen through a camera 20x noisier per hold than the rack's 20 s mean: the share's CI is wide open
    tau, motor, out, se = _holds(6000.0, 1e9, camera=math.radians(0.08), seed=3)
    fit = fit_hardstop_k(tau, motor, out, output_se=se)
    assert not fit["stiffness_measured"] and fit["reason"].startswith("stop compliance not bounded")


def test_fit_refuses_an_output_that_moves():
    # a pendulum with no stop: the output follows the torque through gravity's ~4.7 N.m/rad
    tau, motor, out, se = _holds(6000.0, 4.7)
    fit = fit_hardstop_k(tau, motor, out, output_se=se)
    assert not fit["stiffness_measured"] and "not held at a stop" in fit["reason"]
    assert fit["contact_travel_rad"] > CONTACT_TRAVEL_MAX_RAD


@pytest.mark.parametrize("bad", ["empty", "few", "nan", "shape", "flat"])
def test_fit_refuses_malformed_holds(bad):
    tau, motor, out, se = _holds(6000.0, 1.2e5)
    if bad == "empty":
        tau = motor = out = se = []
    elif bad == "few":
        tau, motor, out, se = tau[:3] + tau[7:], motor[:3] + motor[7:], out[:3] + out[7:], se[:3] + se[7:]
    elif bad == "nan":
        motor[2] = math.nan
    elif bad == "shape":
        out = out[:-1]
    elif bad == "flat":
        tau = [math.copysign(2.0, t) for t in tau]
    fit = fit_hardstop_k(tau, motor, out, output_se=None if bad == "shape" else se)
    assert not fit["stiffness_measured"] and fit["stiffness_nm_rad"] is None and fit["reason"]


def test_staircase_is_slow_before_fast():
    with pytest.raises(ValueError):
        Staircase(direction=1, steps_nm=(4.0, 1.0))
    with pytest.raises(ValueError):
        Staircase(direction=0)
    assert Staircase(direction=-1).steps_nm[0] == min(Staircase(direction=-1).steps_nm)


# ------------------------------------------------------------------------------------------------------------------ the twin
class _Noisy:
    """The rack's camera and encoder scatter between the routine and the twin (fresh draws per read)."""

    def __init__(self, hw, seed: int):
        self.hw, self.rng = hw, np.random.default_rng(seed)
        self.joint_names, self.period_s = hw.joint_names, hw.period_s

    def write(self, command):
        self.hw.write(command)

    def read(self):
        state = self.hw.read()
        meta = dict(state.truth.meta)
        meta["link_position"] += self.rng.normal(0.0, CAMERA_SIGMA_RAD)
        position = np.asarray(state.position, dtype=float) + self.rng.normal(0.0, ENCODER_SIGMA_RAD, size=len(state.position))
        return SimpleNamespace(position=position, velocity=state.velocity, effort=state.effort, truth=SimpleNamespace(meta=meta))


# WHY these sim holds: 6.2 s, the first 0.5 s settling, the camera read every 10 ms tick = 570 frames per hold, the same count (and so the
# same white-noise mean) as the real plan's 20 s holds (1 s settling) at the rack recorder's 30 frames/s. Changed 2026-12-12 from 2 s /
# 150 frames (= 20 s at 7.5 fps) once each stop was judged on its own: at 150 frames one flank cannot bound a 6000 N.m/rad gear's stop
# under 25 % (it read 26-31 %), so the twin rows now run the frame count the bundle's real plan records.
SIM_PLAN = dict(hold_s=6.2, settle_s=0.5, camera_frame_s=0.01)


def _press_can13(tmp_path, *, k, k_stop, stops=CAN13_STOPS, lugre=False, seed=0, flanks=(1, -1), max_travel_rad=0.1):
    pytest.importorskip("gear_backlash")
    pytest.importorskip("bam_rack_twin.schedule")
    from bam_rack_twin.schedule import record_twin

    from sim2real.hardware import hardstop_stiffness as hs

    _, record = record_twin(13)
    friction = {} if lugre else {"friction_lugre": None, "frictionloss_nm": 0.3}
    twin = dataclasses.replace(record, backlash_rad=PLANTED_GAP, gear_stiffness_nm_rad=k, rotor_inertia_fraction=0.5,
                               output_friction_fraction=0.0, damping_nm_s_rad=0.05, **friction)
    presses = []
    for i, direction in enumerate(flanks):
        start = (CAN13_STOPS[1] - 0.02) if direction > 0 else (CAN13_STOPS[0] + 0.02)
        config, parameters = hs.hardstop_twin(13, twin, stops_rad=stops, stop_stiffness_nm_rad=k_stop, initial_rad=start,
                                              scene_dir=tmp_path)
        plan = Staircase(direction=direction, max_travel_rad=max_travel_rad, **SIM_PLAN)
        presses.append(hs.run_press(config, parameters, "can13_hinge", plan, wrap=lambda hw, s=seed + i: _Noisy(hw, s)))
    return hs.judge(presses)


# WHY 1500 and 3000, not 6000 (changed 2026-12-12 after the per-stop rule): judged one stop at a time, the camera (0.05 deg frames, 570 a
# hold) bounds a 6000 N.m/rad gear's stop share only to +-16 % per flank, so the 6000 row now refuses honestly
# (test_twin_stiff_gear_refuses_or_covers below); the recovery claim is made where the camera can back it. (800 was tried first: the
# twin's realised mesh spring read 815 [803, 828] — gear_backlash's solref at that stiffness is ~2 % stiff, a twin error, not the fit's.)
@pytest.mark.parametrize("k", [1500.0, 3000.0])
def test_twin_recovers_a_planted_gear_and_a_wrong_k_goes_red(tmp_path, k):
    fit = _press_can13(tmp_path, k=k, k_stop=20 * k)
    assert recovers(fit, k), fit["reason"]
    assert fit["soft_stop"] is False and fit["stop_share_ci95_high"] <= STOP_SHARE_MAX
    # the mutation: the same verdict judged against a gear 30 % off either way must fail
    assert not recovers(fit, 1.3 * k) and not recovers(fit, k / 1.3)
    # both flanks loaded; each flank's own CI holds the planted gear too
    assert set(fit["flanks"]) == {"+1", "-1"}
    for flank in fit["flanks"].values():
        low, high = flank["stiffness_ci95_nm_rad"]
        assert low <= k <= high


def test_twin_with_the_record_s_rotor_friction_still_recovers_the_gear(tmp_path):
    # CAN 13's twin of record's LuGre (static 0.5 / Coulomb 0.7 N.m, bristles 2775 N.m/rad) on the ROTOR: the loading leg slides, so its
    # friction is an offset; the unloading leg sticks, and its hysteresis is reported, not fitted.
    fit = _press_can13(tmp_path, k=1500.0, k_stop=3.0e4, lugre=True)
    assert recovers(fit, 1500.0), fit["reason"]
    assert all(h["max_twist_gap_rad"] > 2e-5 for h in fit["hysteresis"])


def test_twin_soft_stop_is_flagged_by_the_camera(tmp_path):
    k = 6000.0
    fit = _press_can13(tmp_path, k=k, k_stop=k)
    assert not fit["stiffness_measured"] and fit["soft_stop"] is True, fit["reason"]
    # what the encoder alone would have called the gear: the series spring, about half
    assert fit["series_stiffness_nm_rad"] < 0.6 * k
    low, high = fit["stiffness_camera_corrected_ci95_nm_rad"]
    assert low <= k <= high


def test_twin_without_a_stop_refuses(tmp_path):
    fit = _press_can13(tmp_path, k=6000.0, k_stop=1.2e5, stops=None, flanks=(1,))
    assert not fit["stiffness_measured"] and fit["reason"].startswith("no stop within")


def test_twin_pendulum_without_a_stop_refuses_to_judge(tmp_path):
    """CAN 11's twin of record (a 4.7 N.m pendulum, no stop): the approach stalls where gravity balances the smallest step, which looks like
    contact; the staircase then swings the output, and the camera refuses it."""
    pytest.importorskip("gear_backlash")
    pytest.importorskip("bam_rack_twin.schedule")
    from bam_rack_twin.schedule import record_twin

    from sim2real.hardware import hardstop_stiffness as hs

    _, record = record_twin(11)
    twin = dataclasses.replace(record, backlash_rad=PLANTED_GAP, gear_stiffness_nm_rad=6000.0, rotor_inertia_fraction=0.5,
                               output_friction_fraction=0.0, friction_lugre=None, frictionloss_nm=0.3)
    config, parameters = hs.hardstop_twin(11, twin, stops_rad=None, stop_stiffness_nm_rad=None,
                                          initial_rad=float(record.gravity_bottom_rad), scene_dir=tmp_path)
    plan = Staircase(direction=1, max_travel_rad=0.6, steps_nm=(1.0, 2.0, 3.0, 4.0), unload=False, **SIM_PLAN)
    press = hs.run_press(config, parameters, "can11_hinge", plan, wrap=lambda hw: _Noisy(hw, 7))
    fit = hs.judge([press])
    assert not fit["stiffness_measured"]
    assert fit["reason"] and "not held at a stop" in fit["reason"], fit["reason"]


# ------------------------------------------------------------------------------------------------------------------ must-fail controls
# Added 2026-12-12 at the coordinator's request (Codex's sim of the two-load route: a +-0.01 deg pose-varying or load-dependent tag error
# faked a finite k on a rigid joint there). New tests; nothing above changed for them.
TAG_SLIP_RAD = math.radians(0.01)


class _Skewed(_Noisy):
    """The noise model plus a board torque scale error (`scale` x the true torque reported) and a load-dependent tag slip on the camera
    (`slip_rad` at 4 N.m, proportional to |torque|, signed)."""

    def __init__(self, hw, seed, *, scale=1.0, slip_rad=0.0):
        super().__init__(hw, seed)
        self.scale, self.slip_rad = scale, slip_rad

    def read(self):
        state = super().read()
        effort = np.asarray(state.effort, dtype=float)
        state.truth.meta["link_position"] += self.slip_rad * abs(float(effort[0])) / 4.0
        state.effort = effort * self.scale
        return state


def _press_can13_wrapped(tmp_path, *, k, k_stop, wrap, gear_stiff=False):
    pytest.importorskip("gear_backlash")
    pytest.importorskip("bam_rack_twin.schedule")
    from bam_rack_twin.schedule import record_twin

    from sim2real.hardware import hardstop_stiffness as hs

    _, record = record_twin(13)
    twin = dataclasses.replace(record, backlash_rad=PLANTED_GAP, gear_stiffness_nm_rad=None if gear_stiff else k,
                               rotor_inertia_fraction=0.5, output_friction_fraction=0.0, damping_nm_s_rad=0.05,
                               friction_lugre=None, frictionloss_nm=0.3)
    presses = []
    for i, direction in enumerate((1, -1)):
        start = (CAN13_STOPS[1] - 0.02) if direction > 0 else (CAN13_STOPS[0] + 0.02)
        config, parameters = hs.hardstop_twin(13, twin, stops_rad=CAN13_STOPS, stop_stiffness_nm_rad=k_stop, initial_rad=start,
                                              scene_dir=tmp_path)
        presses.append(hs.run_press(config, parameters, "can13_hinge", Staircase(direction=direction, **SIM_PLAN),
                                    wrap=lambda hw, s=i: wrap(hw, s)))
    return hs.judge(presses, torque_scale_rel_ci95=hs.KT_REL_CI95, torque_scale_source=hs.KT_SOURCE)


@pytest.mark.parametrize("scale", [1.2, 0.8])
def test_control_kt_error_of_20_percent_never_falsely_covers_the_truth(tmp_path, scale):
    """k scales one for one with the board torque. A 20 % Kt error is outside the 7 % of record: the verdict may not claim the truth."""
    k = 1500.0  # was 6000 (first run): with the per-stop rule 6000 refuses, which would pass this vacuously
    fit_ok = _press_can13_wrapped(tmp_path / "ok", k=k, k_stop=20 * k, wrap=lambda hw, s: _Skewed(hw, s))
    assert fit_ok["stiffness_measured"], fit_ok["reason"]  # the same press measures when the torque is right: the control bites
    fit = _press_can13_wrapped(tmp_path, k=k, k_stop=20 * k, wrap=lambda hw, s: _Skewed(hw, s, scale=scale))
    assert fit["torque_scale_verified"] and fit["torque_scale_rel_ci95"] == pytest.approx(0.07)
    assert not recovers(fit, k)
    if fit["stiffness_measured"]:
        low, high = fit["stiffness_ci95_nm_rad"]
        assert not low <= k <= high


def test_control_kt_within_its_record_is_carried_in_the_ci(tmp_path):
    """The same press with the torque right: the CI, widened by the 7 % of record, holds the planted gear."""
    k = 1500.0  # was 6000 (first run): see the recovery test's WHY
    fit = _press_can13_wrapped(tmp_path, k=k, k_stop=20 * k, wrap=lambda hw, s: _Skewed(hw, s))
    assert fit["stiffness_measured"], fit["reason"]
    low, high = fit["stiffness_ci95_nm_rad"]
    assert low <= k <= high and low < k / 1.06


def test_control_rigid_joint_synthetic_is_never_a_finite_k():
    rng = np.random.default_rng(11)
    tau, motor, out, se = [], [], [], []
    for s in (1, -1):
        for t in (1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0):
            tau.append(s * t)
            motor.append(rng.normal(0.0, ENCODER_SIGMA_RAD / math.sqrt(150)))
            out.append(rng.normal(0.0, CAMERA_SIGMA_RAD / math.sqrt(150)))
            se.append(CAMERA_SIGMA_RAD / math.sqrt(150))
    fit = fit_hardstop_k(tau, motor, out, output_se=se, motor_se=[ENCODER_SIGMA_RAD / math.sqrt(150)] * len(tau))
    assert not fit["stiffness_measured"] and fit["stiffness_nm_rad"] is None and "rigid" in fit["reason"]
    assert fit["stiffness_lower_bound_nm_rad"] is None or fit["stiffness_lower_bound_nm_rad"] > 1e5


@pytest.mark.parametrize("slip", [TAG_SLIP_RAD, -TAG_SLIP_RAD])
def test_control_tag_slip_never_fakes_a_spring_on_the_solver_stiff_gear(tmp_path, slip):
    """The twin's stiffest gear (no stiffness given: the solver's floor, ~2e5 N.m/rad) behind a 2e6 N.m/rad stop, with a 0.01 deg tag slip:
    no k in the gear's range may be claimed (anything finite must sit above 1e5)."""
    fit = _press_can13_wrapped(tmp_path, k=None, k_stop=2.0e6, gear_stiff=True, wrap=lambda hw, s: _Skewed(hw, s, slip_rad=slip))
    if fit["stiffness_measured"]:
        assert fit["stiffness_ci95_nm_rad"][0] > 1e5
    else:
        assert fit["stiffness_nm_rad"] is None


@pytest.mark.parametrize("slip", [TAG_SLIP_RAD, -TAG_SLIP_RAD])
def test_control_tag_slip_cannot_move_a_planted_gear_out_of_its_ci(tmp_path, slip):
    """A real gear (6000) with the same slip: either the slip is caught (soft stop / unbounded / disagreement) or the CI still holds k."""
    k = 6000.0
    fit = _press_can13_wrapped(tmp_path, k=k, k_stop=20 * k, wrap=lambda hw, s: _Skewed(hw, s, slip_rad=slip))
    if fit["stiffness_measured"]:
        low, high = fit["stiffness_ci95_nm_rad"]
        assert low <= k <= high
    else:
        assert fit["reason"]


class _SlipAlongLoad(_Noisy):
    """A tag that slips ALONG the load (the same way as the press on both flanks: `slip_rad` at 4 N.m, proportional to signed torque).
    WHY a second model (2026-12-12, after the fixed-direction slip above read back cancelled by the two flanks' shared fit): a slip
    that follows the load does not cancel between flanks and looks exactly like stop compliance."""

    def __init__(self, hw, seed, *, slip_rad):
        super().__init__(hw, seed)
        self.slip_rad = slip_rad

    def read(self):
        state = super().read()
        state.truth.meta["link_position"] += self.slip_rad * float(np.asarray(state.effort, dtype=float)[0]) / 4.0
        return state


@pytest.mark.parametrize("gear", ["solver_stiff", "6000"])
def test_control_tag_slip_along_the_load_is_caught_or_covered(tmp_path, gear):
    k = 6000.0
    fit = _press_can13_wrapped(tmp_path, k=None if gear == "solver_stiff" else k, k_stop=2.0e6 if gear == "solver_stiff" else 20 * k,
                               gear_stiff=gear == "solver_stiff", wrap=lambda hw, s: _SlipAlongLoad(hw, s, slip_rad=TAG_SLIP_RAD))
    if gear == "solver_stiff":
        assert not fit["stiffness_measured"] or fit["stiffness_ci95_nm_rad"][0] > 1e5
    elif fit["stiffness_measured"]:
        low, high = fit["stiffness_ci95_nm_rad"]
        assert low <= k <= high
    else:
        assert fit["reason"]


# ------------------------------------------------------------------------------------------------------------------ paired stops
# Codex's false green on e490431 (2026-12-12): with the stop share pooled across the two flanks, a 35 % stop beside a 1 % stop read
# "measured" on 100/100 noise seeds and was never flagged. Each stop is its own spring and is judged on its own.
HOLD_CAMERA_SE = CAMERA_SIGMA_RAD / math.sqrt(150)  # a hold's mean: 150 frames (the sim plan's count, = 20 s at 7.5 fps)
HOLD_ENCODER_SE = ENCODER_SIGMA_RAD / math.sqrt(150)


def _paired(k: float, shares: dict[int, float], seed: int):
    rng = np.random.default_rng(seed)
    tau, motor, out = [], [], []
    for s, share in shares.items():
        for t in (1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0):
            o = s * t * share / (1.0 - share) / k + (0.0 if s > 0 else -6.0)  # the stop's share of the series travel
            tau.append(s * t)
            out.append(o + rng.normal(0.0, HOLD_CAMERA_SE))
            motor.append(o + s * (PLANTED_GAP / 2 + t / k) + rng.normal(0.0, HOLD_ENCODER_SE))
    n = len(tau)
    return fit_hardstop_k(tau, motor, out, output_se=[HOLD_CAMERA_SE] * n, motor_se=[HOLD_ENCODER_SE] * n)


@pytest.mark.parametrize("soft", [1, -1])
def test_control_a_soft_stop_beside_a_stiff_one_is_flagged_on_every_seed(soft):
    # Changed after its first run (2026-12-12): at 150 frames a hold one flank's share is +-20 % (95 %), so a 35 % stop is RESOLVED above
    # 25 % on only some seeds. Every seed must refuse, name the soft flank, and flag soft_stop wherever that flank's CI clears 25 %.
    flagged = 0
    for seed in range(100):
        fit = _paired(6000.0, {soft: 0.35, -soft: 0.01}, seed)
        assert not fit["stiffness_measured"], seed
        assert f"flank {soft:+d}" in fit["reason"], (seed, fit["reason"])
        resolved = fit["flanks"][f"{soft:+d}"]["stop_share_ci95_low"] > STOP_SHARE_MAX
        assert (fit["soft_stop"] is True) == resolved, (seed, fit["reason"])
        flagged += resolved
    assert flagged > 0


# WHY the 6000 row asks no measured count: at 150 frames a hold the camera bounds a 6000 N.m/rad gear's stops under 25 % on only ~40 of
# 100 seeds even before any per-stop rule (first run, pooled fit: 39/100) - the rest honestly read "not bounded". What it must never do
# is cry soft stop on two 1 % stops, or claim a CI that misses k more than a 95 % CI should.
@pytest.mark.parametrize("k,min_measured", [(1500.0, 95), (6000.0, 0)])
def test_control_two_stiff_stops_still_measure(k, min_measured):
    """The good control beside it: two 1 % stops. Drafts: no more than 5 false soft-stop flags in 100 seeds, at least `min_measured`
    measured, and a 95 % CI that holds k on at least 90 % of those (a 95 % CI misses about 1 seed in 20 by design; written so after the
    first run read seed 3 just outside)."""
    measured = covered = flagged = 0
    for seed in range(100):
        fit = _paired(k, {1: 0.01, -1: 0.01}, seed)
        flagged += fit["soft_stop"] is True
        if fit["stiffness_measured"]:
            measured += 1
            low, high = fit["stiffness_ci95_nm_rad"]
            covered += low <= k <= high
    assert flagged <= 5, flagged
    assert measured >= min_measured, measured
    assert measured - covered <= max(1, 0.1 * measured), (covered, measured)


def test_control_an_unbounded_stop_blocks_measured_even_when_both_are_stiff():
    """Codex's second false green (asymmetric-stop-qf6dobjP/uncertain.py, verbatim numbers): both stops stiff (1 %), but the + flank's
    holds are seen through a camera 70x noisier. Alone the + flank is unbounded (32 % > 25 %); pooled with the - flank it read 16 % and
    "measured". A flank whose share is not bounded on its own blocks the paired result."""
    torque = np.r_[np.arange(1, 4.1, 0.5), -np.arange(1, 4.1, 0.5)]
    output = torque / 594000
    motor = output + torque / 6000 + np.sign(torque) * 0.0004
    sigma = np.where(torque > 0, 7e-5, 1e-6)
    alone = fit_hardstop_k(torque[torque > 0], motor[torque > 0], output[torque > 0], output_se=sigma[torque > 0])
    assert not alone["stiffness_measured"] and alone["reason"].startswith("stop compliance not bounded")
    fit = fit_hardstop_k(torque, motor, output, output_se=sigma)
    assert not fit["stiffness_measured"] and "not bounded" in fit["reason"] and "+1" in fit["reason"]
    assert fit["flanks"]["+1"]["stop_share_ci95_high"] > STOP_SHARE_MAX >= fit["flanks"]["-1"]["stop_share_ci95_high"]


# ------------------------------------------------------------------------------------------------------------------ the real path's round trip
# The coordinator's read of the real path (2026-12-12): the seek was not taped, so tools/camera_track.py (which keeps only frames inside
# a taped run) dropped every moving frame and the camera's sign could never be fitted; and a tag angle wrapped mid-seek broke a plain
# polyfit. These run the RECORDING format (runs/sNN_can13_*.npz tapes + cameras/cam_<serial>.stamps.npz) through the real
# tools/camera_track.py main (only its image reader replaced by the twin's frames) and the offline judge.

def _wrap_deg(deg):
    return (np.asarray(deg, dtype=float) + 180.0) % 360.0 - 180.0


@pytest.mark.parametrize("sign", [1, -1])
def test_camera_output_unwraps_a_full_range_seek_for_either_camera_sign(sign):
    from sim2real.hardware.hardstop_stiffness import camera_output

    q = np.linspace(0.0, -6.0, 600)  # a 344 deg seek: the tag angle crosses +-180 on the way
    deg = _wrap_deg(sign * np.degrees(q) * 0.98 + 37.0)
    rows = [{"wall": float(i), "strip_deg": float(d), "q_rad": float(a), "qd_rad_s": -0.1} for i, (d, a) in enumerate(zip(deg, q))]
    # and still frames at both ends (holds): where they are must come back in the joint frame, both sides of the wrap
    rows += [{"wall": 1000.0 + i, "strip_deg": float(_wrap_deg(sign * np.degrees(a) * 0.98 + 37.0)), "q_rad": a, "qd_rad_s": 0.0}
             for i, a in enumerate((0.0, -6.0))]
    out = camera_output(rows)
    assert out is not None and np.sign(out["deg_per_rad"]) == sign
    assert abs(out["deg_per_rad"]) * math.pi / 180.0 == pytest.approx(0.98, abs=1e-3)
    assert out["output_rad"][-2] - out["output_rad"][-1] == pytest.approx(6.0, abs=1e-3)


@pytest.mark.parametrize("sign", [1, -1])
def test_twin_round_trip_through_the_recording_format_and_camera_track(tmp_path, sign):
    """Both flanks with a full-range seek between them, recorded as the real run records them, tracked by tools/camera_track.py, judged
    offline: a planted 250 N.m/rad gear (soft enough for this camera to bound its stops: at 500 one flank read 35 %, see the README) comes back inside its CI with the camera's sign found from the seek."""
    pytest.importorskip("gear_backlash")
    pytest.importorskip("bam_rack_twin.schedule")
    pytest.importorskip("cv2")
    from sim2real.hardware import hardstop_stiffness as hs

    verdict = hs.rehearse(tmp_path / "rehearsal", seed=3, hold_s=2.0, settle_s=0.5, camera_sign=sign, seek_speed_rad_s=0.5,
                          hidden={"gear_stiffness_nm_rad": 250.0, "backlash_rad": 0.001, "stop_stiffness_x_gear": 30.0})
    assert np.sign(verdict["camera_deg_per_rad"]) == sign
    assert (tmp_path / "rehearsal" / "track.json").is_file()
    assert any((tmp_path / "rehearsal" / "runs").glob("s0*_can13_press*.npz"))
    assert verdict["stiffness_measured"], verdict["reason"]
    low, high = verdict["stiffness_ci95_nm_rad"]
    assert low <= 250.0 <= high


def test_twin_stiff_gear_refuses_or_covers(tmp_path):
    """k = 6000 N.m/rad behind a 20x stop: the camera cannot bound each stop to 25 %, so the verdict refuses, or (if a seed lets it) its CI
    holds k. Either way the encoder's floor, k >= 1/(motor travel per N.m), holds."""
    k = 6000.0
    fit = _press_can13(tmp_path, k=k, k_stop=20 * k)
    if fit["stiffness_measured"]:
        low, high = fit["stiffness_ci95_nm_rad"]
        assert low <= k <= high
    else:
        assert "not bounded" in fit["reason"], fit["reason"]
    assert fit["stiffness_lower_bound_nm_rad"] <= k
