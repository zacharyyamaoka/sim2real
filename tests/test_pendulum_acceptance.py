"""The pendulum stations' Deployment Acceptance Test driver (sim2real.hardware.pendulum_acceptance), twin first.

What it must prove (the rack's 3-lane push, 2026-12-02; Zach's rules "prove in sim before hardware" and "a gate's first test is
every input missing must not pass"):
- on the twin, the same driver runs the whole DAT of pendulum_can11 end to end (servo sub-assembly, then the pendulum);
- each gate's injected fault, applied to the twin, turns that gate red (mutation score 100 %, printed);
- every evaluator fails closed on a missing number; the rack source never moves (motion gates read not_run with a reason) and
  scores a recorded session and the stock diagnostics read when it has them.

Needs robot_skills, robot_bt and robot_diagnostics beside sim2real:
    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/bam_ws/src/core/robot_skills/src:/home/bam/bam_ws/src/core/robot_behaviour_tree/src:/home/bam/bam_ws/src/core/robot_diagnostics/src:/home/bam/robot_metrics/src .venv/bin/python -m pytest tests/test_pendulum_acceptance.py
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("robot_skills.tasks.acceptance", reason="the DAT runner (robot_skills) beside sim2real: see the module docstring")
pytest.importorskip("robot_bt", reason="robot_bt ticks the acceptance tree and PreflightCheck")
pytest.importorskip("robot_diagnostics.stock.health", reason="the stock fault and boot checks (robot_diagnostics)")

from robot_skills.tasks.acceptance import run_acceptance_test, run_ladder  # noqa: E402
from robot_skills.tasks.acceptance import gates as G  # noqa: E402

from sim2real.hardware import pendulum_acceptance as PA  # noqa: E402

SLOW = os.environ.get("SIM2REAL_SLOW") == "1"


@pytest.fixture(autouse=True)
def roots(tmp_path, monkeypatch):
    import robot_bt.session as session

    monkeypatch.setenv("ROBOT_ACCEPTANCE", str(tmp_path / "acceptance"))
    monkeypatch.setenv("DEPLOYMENT_INSTALLS", str(tmp_path / "installs.jsonl"))
    monkeypatch.setattr(session, "STATE_ROOT", tmp_path / "bt")
    return tmp_path


# ---- every input missing must not pass ------------------------------------------------------------------------------
def test_every_evaluator_fails_closed_on_missing_inputs():
    st = PA.station("pendulum_can11")
    missing = [PA.judge_identity(st, None), PA.judge_identity(st, {}), PA.judge_config(st.config, None), PA.judge_config({}, {}),
               PA.judge_gravity(st, None), PA.judge_gravity(st, math.nan), PA.judge_sign(None, None), PA.judge_homing(st, None),
               PA.judge_homing(st, [0.1, 0.1]), PA.judge_hanging_zero(None), PA.judge_faults([]), PA.judge_tracking(st, None),
               PA.judge_bus(st, None), PA.judge_bus(st, [{"voltage": np.array([np.nan])}]), PA.judge_thermal(st, None, None, None),
               PA.judge_ready(None), PA.judge_ready({"preflight": "SUCCESS"}), PA.judge_stamped_state(None),
               PA.answer([])]
    assert [a["status"] for a in missing] == ["fail"] * len(missing)
    # and the motion checks themselves (robot_skills' leaves) refuse an unknown number once a robot is attached
    assert PA._leaf_judges("check_tracking_error", None, 2.0) is False
    assert PA._leaf_judges("check_bus_health", 36.0, None) is False


def test_the_twin_has_a_fault_for_every_gate_with_a_check():
    owned = {g.id for g in G.SERVO + G.PENDULUM + G.PENDULUM_RACK if g.check}
    assert owned == set(PA.FAULTS), "every gate a robot runs needs its fault in the twin (mutation test)"


# ---- the twin: one gate at a time, nominal green and its fault red ----------------------------------------------------
# WHY both stations: CAN 15's 0.13 N.m "link-weight" snag lagged its 48 N.m/rad loop by 0.15 deg and P4 stayed green
# (2026-12-02); a mutation case per station keeps each station's faults sized to that station.
_PENDULUM_GATES = ("S1", "S2", "S3", "S4", "S5", "S6", "S7", "S8", "S9", "P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8", "P9",
                   "P10", "P11")
CASES = ([(station, g) for station in ("pendulum_can11", "pendulum_can15") for g in _PENDULUM_GATES]
         + [("one-dof-test-rack", g) for g in ("R1", "R2", "R3")])


def test_each_injected_fault_turns_its_gate_red_mutation_score_100(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    """Each fault fails its own check. The rigid twin also lacks the output channel needed for nominal S6."""
    caught, missed = 0, []
    for deployment, gate in CASES:
        nominal = PA.driver(deployment, "twin").run_gate(gate)
        faulted = PA.driver(deployment, "twin", faults=[gate]).run_gate(gate)
        if gate == "S6":
            # A rigid hinge has no gear to measure: T5 not_run (the dispatcher's option (b), 2026-12-11), so nominal S6 is
            # partial, never green. The separate friction fault must still be detected by T2.
            assert nominal["evidence"]["T2"]["status"] == "pass"
            assert nominal["evidence"]["T5"]["status"] == "not_run"
            assert nominal["evidence"]["windup"]["rigid_twin"] is True
            assert faulted["evidence"]["T2"]["status"] == "fail"
        if gate in ("R2", "R3"):
            assert set(nominal["evidence"]["missing_slots"]) == {"shoulder_free", "shoulder_hardstop", "wrist_free", "wrist_hardstop"}
            name = "READY measured" if gate == "R2" else "peak_bus_voltage_v"
            def fault_checks(result):
                return [m["outcome"] for m in result["measurements"] if name in m["name"] and
                        (gate == "R3" or m["name"].startswith("shoulder_pendulum:"))]
            assert fault_checks(nominal) == ["pass"] and fault_checks(faulted) == ["fail"]
        # R2 and R3 partial, not fail (rack-s3-r2, 2026-12-11): the four servo slots have no twin, so on the twin they read
        # not_run with a reason; b033ba1 had them fail. The real rack still fails a missing station closed.
        want = {"P11": "partial", "S6": "partial", "R2": "partial", "R3": "partial"}.get(gate, "pass")
        ok = nominal["status"] == want and faulted["status"] == "fail"
        caught += ok
        if not ok:
            missed.append((deployment, gate, nominal["status"], faulted["status"]))
    print(f"\ntwin mutation score: {caught}/{len(CASES)} injected faults caught = {100.0 * caught / len(CASES):.1f} %")
    assert missed == []


# ---- T5 on a rigid twin (the dispatcher's option (b), 2026-12-11) ------------------------------------------------------
@pytest.mark.parametrize("deployment", ["pendulum_can11", "pendulum_can15"])
def test_a_rigid_twin_reads_t5_not_run_and_never_turns_s6_green(deployment):
    s6 = PA.driver(deployment, "twin").run_gate("S6")
    assert s6["evidence"]["T5"]["status"] == "not_run"
    assert s6["evidence"]["T5"]["detail"] == PA.RIGID_TWIN_T5
    assert s6["evidence"]["windup"] == {"rigid_twin": True, "reason": PA.RIGID_TWIN_T5}
    assert s6["status"] in ("partial", "not_run")


def test_a_rigid_twin_cannot_make_s6_green_even_when_every_other_gate_passes():
    facts = {"floor": {"kind": "repeats", "repeats": 5, "mrad": 1.0}, "twin_mrad": 1.0, "drive_gain_error_pct": 0.0,
             "encoder_blind": {"rigid_twin": True, "reason": PA.RIGID_TWIN_T5}}
    out = PA.judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), 1.0)
    assert out["evidence"]["T1"]["status"] == out["evidence"]["T2"]["status"] == out["evidence"]["T6"]["status"] == "pass"
    assert out["status"] == "partial"
    t5 = next(m for m in out["measurements"] if m["name"].startswith("T5"))
    assert t5["outcome"] == "not_run"


def test_a_geared_twin_without_an_output_observation_still_fails_closed(monkeypatch):
    """The analytical plant reports no output angle. Told it carries a gear, T5 must fail, not skip."""
    st = PA.station("pendulum_can11")
    monkeypatch.setattr(PA, "twin_gear", lambda station, backend: {"backlash_rad": 0.004, "gear_stiffness_nm_rad": 300.0})
    blind = PA.encoder_blind_facts(st, "analytical", PA.TwinStation(st, ()).hw)
    assert blind["reason"] == "the twin has no separate output-angle observation" and not blind.get("rigid_twin")
    facts = {"floor": {"kind": "repeats", "repeats": 5, "mrad": 1.0}, "twin_mrad": 1.0, "drive_gain_error_pct": 0.0, "encoder_blind": blind}
    out = PA.judge_servo_gates(facts, ("T1", "T2", "T5", "T6"), 1.0)
    assert out["evidence"]["T5"]["status"] == "fail" and out["status"] == "fail"


def test_whole_twin_dat_of_pendulum_can11_end_to_end():
    """The servo sub-assembly first (its isolated gates are stored), then the pendulum: every gate measured on the twin.

    The rigid analytical twin has no gear to measure: T5 is not_run (the dispatcher's option (b), 2026-12-11), so S6 is partial,
    the verdicts amber, never green, and the later servo stages do not run."""
    servo, pendulum = run_ladder(("pendulum_can11", "pendulum"), robot=PA.driver("pendulum_can11", "twin"))
    assert servo.deployment == "pendulum_can11/servo" and servo.verdict == "amber" and servo.mode == "twin"
    assert pendulum.mode == "twin" and pendulum.verdict == "amber", pendulum.verdict_reason
    assert {g.id for g in pendulum.gates if g.status != "pass"} == {"servo.S6", "servo.S8", "servo.S9", "P11"} and pendulum.gate("P11").status == "partial"
    assert pendulum.gate("servo.S6").status == "partial"
    s7 = pendulum.gate("servo.S7")  # isolated: read from the servo's stored twin result, with its stamp
    assert s7.status == "pass" and s7.evidence["from"] == "pendulum_can11/servo" and s7.evidence["from_mode"] == "twin"
    p4 = pendulum.gate("P4")
    peak = next(m for m in p4.measurements if m["name"] == "peak_tracking_error_deg")
    assert 0.2 < peak["value"] < peak["high"]  # the twin's 1.0x rung tracks like the rack (0.39 - 1.18 deg real, 2026-11-30)
    assert pendulum.unit["serial"] == "moteus:e68d08fb" and pendulum.unit["station"].endswith("(twin)")


@pytest.mark.parametrize("gate", ["S5", "P4", "P10"])
def test_a_twin_fault_through_the_whole_dat_turns_the_verdict_red(gate):
    """A physical fault in the twin, through the whole tree: red, caught by its gate or by an earlier one that sees the same
    fault (a snagged cable also bends the held-torque gravity of P1, at identity), and nothing after the red stage runs."""
    run_acceptance_test(("pendulum_can11/servo", "servo"), robot=PA.driver("pendulum_can11/servo", "twin"))
    planned = gate if gate.startswith("P") else f"servo.{gate}"
    result = run_acceptance_test(("pendulum_can11", "pendulum"), robot=PA.driver("pendulum_can11", "twin", faults=[gate]), save=False)
    # An isolated child failure is carried into the final report after ticking the local tree.
    failed = [g for g in result.gates if g.status == "fail" and "from" not in g.evidence]
    assert result.verdict == "red" and failed
    first = failed[0]
    assert G.STAGES.index(first.stage) <= G.STAGES.index(result.gate(planned).stage)
    assert result.gate(planned).status in ("fail", "not_run")
    later = [g for g in result.gates if G.STAGES.index(g.stage) > G.STAGES.index(first.stage) and "from" not in g.evidence]
    assert all(g.status == "not_run" for g in later)
    print(f"\n{gate}: caught by {', '.join(g.id for g in failed)}")


@pytest.mark.skipif(not SLOW, reason="every fault through the whole DAT (~15 min): SIM2REAL_SLOW=1")
def test_every_twin_fault_through_the_whole_dat_slow():
    run_acceptance_test(("pendulum_can11/servo", "servo"), robot=PA.driver("pendulum_can11/servo", "twin"))
    for _, gate in CASES[:20]:
        planned = gate if gate.startswith("P") else f"servo.{gate}"
        if planned in ("servo.S6", "servo.S7", "servo.S8", "servo.S9"):
            continue  # isolated in the pendulum: read from the servo's stored result, measured in its own run
        result = run_acceptance_test(("pendulum_can11", "pendulum"), robot=PA.driver("pendulum_can11", "twin", faults=[gate]),
                                     save=False)
        assert result.gate(planned).status == "fail" and result.verdict == "red", gate


# ---- the rack: never moves; scores what its owners ran; reads the stock diagnostics -----------------------------------
def test_the_rack_driver_never_moves_and_says_how_each_motion_gate_would_be_measured():
    rack = PA.driver("pendulum_can11", "rack")
    assert rack.home() is False and rack.calibrate() is False
    assert rack.execute_joint_trajectory("warmup_pick_place", 1.0)["ok"] is False
    assert rack.board_boot_verdict() == "UNKNOWN"  # fails safe: PreflightCheck would re-home
    # (servo.S6 / P6 read the station's verdict of record instead: test_the_stations_verdicts_of_record_score_p6_and_s6)
    for gate in ("P1", "servo.S3", "servo.S4", "P2", "P3", "servo.S7", "servo.S8", "P7", "P8", "P9", "P10"):
        out = rack.run_gate(gate)
        assert out["status"] == "not_run", gate
        assert "never moves" in out["evidence"]["reason"] or "not scheduled" in out["evidence"]["reason"], gate
    p4 = rack.run_gate("P4")
    assert p4["status"] == "not_run" and "rack_session" in p4["evidence"]["command"]  # Lane E's launcher, the one every lane uses
    with pytest.raises(ValueError, match="twin only"):
        PA.driver("pendulum_can11", "rack", faults=["P4"])


def _session(folder: Path, can_id: int, peaks_deg: list[float], volts: list[float], reason: str = "complete", kind: str = "samples") -> Path:
    runs = folder / "runs"
    runs.mkdir(parents=True)
    for i, (peak, volt) in enumerate(zip(peaks_deg, volts)):
        t = np.linspace(0.0, 1.0, 101)
        target = np.sin(t)
        measured = target.copy()
        measured[50] -= math.radians(peak)
        voltage = np.full_like(t, 36.0)
        voltage[60] = volt
        np.savez(runs / f"s{i:02d}_can{can_id}_{kind}.npz", t=t, q_target=target, q=measured, voltage=voltage, fault=np.zeros_like(t),
                 mode=np.full_like(t, 10.0))
        (runs / f"s{i:02d}_can{can_id}_{kind}.json").write_text(json.dumps({"reason": reason}))
    return folder


def test_the_rack_scores_a_recorded_session_from_the_runners_own_samples(tmp_path):
    good = _session(tmp_path / "good", 11, [0.4, 0.7], [37.0, 38.5])
    rack = PA.driver("pendulum_can11", "rack", sessions={"P4": good, "P5": good})
    p4, p5 = rack.run_gate("P4"), rack.run_gate("P5")
    assert p4["status"] == "pass" and p5["status"] == "pass"
    assert next(m for m in p4["measurements"] if m["name"] == "peak_tracking_error_deg")["value"] == pytest.approx(0.7, abs=1e-6)
    assert next(m for m in p5["measurements"] if m["name"] == "peak_bus_voltage_v")["value"] == 38.5
    bad = _session(tmp_path / "bad", 11, [2.5], [44.5], reason="guard: overspeed")
    rack = PA.driver("pendulum_can11", "rack", sessions={"P4": bad, "P5": bad})
    assert rack.run_gate("P4")["status"] == "fail" and rack.run_gate("P5")["status"] == "fail"
    empty = tmp_path / "empty"
    (empty / "runs").mkdir(parents=True)
    assert PA.driver("pendulum_can11", "rack", sessions={"P4": empty}).run_gate("P4")["status"] == "not_run"


def test_a_waypoints_session_scores_like_a_samples_one(tmp_path):
    """CAN 15's ladder plays the runner's waypoints kind (s01_can15_waypoints.npz): its session scores, and a camera clip or another
    board's run beside it is not read (2026-12-02, Lane C)."""
    good = _session(tmp_path / "wp", 15, [0.5, 1.2], [36.5, 37.0], kind="waypoints")
    (good / "runs" / "s00_can15_waypoints.cam_218622276036.mp4").write_bytes(b"")
    _session(tmp_path / "other", 11, [9.0], [43.9])
    for npz in (tmp_path / "other" / "runs").glob("*.npz"):
        npz.rename(good / "runs" / npz.name.replace("s00", "s09"))
    rack = PA.driver("pendulum_can15", "rack", sessions={"P4": good, "P5": good})
    p4, p5 = rack.run_gate("P4"), rack.run_gate("P5")
    assert p4["status"] == "pass" and p5["status"] == "pass"
    assert next(m for m in p4["measurements"] if m["name"] == "peak_tracking_error_deg")["value"] == pytest.approx(1.2, abs=1e-6)
    assert next(m for m in p5["measurements"] if m["name"] == "peak_bus_voltage_v")["value"] == 37.0


def _fidelity(path: Path, ratios: list[float], *, twin: str = "can15-r10a", played_s: float = 3600.0, sha: str | None = None) -> Path:
    """A Lane C held-out record with its provenance: the twin file and its sha256, the freeze, a held-out session played `played_s` after."""
    path.parent.mkdir(parents=True, exist_ok=True)
    twin_file = path.with_suffix(".twin.json")
    twin_file.write_text(json.dumps({"version": twin}))
    frozen = 1_764_700_000.0
    session = path.with_suffix(".heldout")
    session.mkdir(exist_ok=True)
    (session / "session.json").write_text(json.dumps({"start_wall": frozen + played_s}))
    path.write_text(json.dumps({"twin": twin, "twin_frozen": {"sha256": sha or PA._sha256(twin_file), "path": str(twin_file),
                                                              "frozen_utc": PA._iso(frozen)},
                                "rungs": [{"fraction": 0.2 * (i + 1), "twin": {"ratio": r}} for i, r in enumerate(ratios)],
                                "runs": [{"kind": "held_out", "session": str(session)} for _ in ratios]}))
    return path


def test_the_rack_reads_p6_from_a_held_out_fidelity_record(tmp_path, monkeypatch):
    """P6 on the rack: the held-out cells' median ratio <= 1.5 and no cell under 1/sqrt(2) (2026-12-02, Lane C), and the record's
    provenance (Lane D, the dispatcher: "twin by sha, plays after its freeze, fail closed on a missing or stale verdict")."""
    def p6(ratios, name="f", **kw):
        return PA.driver("pendulum_can15", "rack", sessions={"P6": _fidelity(tmp_path / name / "r.json", ratios, **kw)}).run_gate("P6")
    good = p6([1.2, 0.9, 1.4, 1.1, 2.4])
    assert good["status"] == "pass", good
    assert next(m for m in good["measurements"] if m["name"].startswith("joint score"))["value"] == pytest.approx(1.2)
    assert p6([2.0, 1.8, 1.6], "slow")["status"] == "fail"
    assert p6([0.5, 1.0, 1.1], "under")["status"] == "fail"  # a cell under the floor check
    assert p6([1.2, 0.9, 1.4], "early", played_s=-60.0)["status"] == "fail"  # played before the twin was frozen
    assert p6([1.2, 0.9, 1.4], "sha", sha="0" * 64)["status"] == "fail"  # the twin file is not the one the verdict names
    assert p6([1.2, 0.9, 1.4], "other", twin="can15-r4c")["status"] == "fail"  # not the station's twin of record
    missing = PA.driver("pendulum_can15", "rack", sessions={"P6": tmp_path / "nowhere.json"}).run_gate("P6")
    assert missing["status"] == "fail" and "fail closed" in missing["evidence"]["reason"]
    monkeypatch.setattr(PA, "FIDELITY_RECORDS", {})
    assert PA.driver("pendulum_can15", "rack").run_gate("P6")["status"] == "not_run"  # no verdict of record: a motion gate


@pytest.mark.skipif(not Path(PA.FIDELITY_RECORDS["pendulum_can11"]["verdict"]).is_file()
                    or not Path(PA.FIDELITY_RECORDS["pendulum_can15"]["verdict"]).is_file(), reason="the 12-02 verdicts are on this machine only")
def test_the_stations_verdicts_of_record_score_p6_and_s6():
    """CAN 15's r10a held-out record passes P6; CAN 11's k800a fails it honestly (6 of 35 cells under 1/sqrt(2), host stalls: the
    dispatcher, 2026-12-02). S6 is red on both until T5 (camera ratio, gap, stiffness) and T6 (a known mass) are measured."""
    can11, can15 = PA.driver("pendulum_can11", "rack"), PA.driver("pendulum_can15", "rack")
    p6_11 = can11.run_gate("P6")
    assert p6_11["status"] == "fail" and len(p6_11["evidence"]["cells_under_floor"]) == 6 and "stalls" in p6_11["evidence"]["note"]
    assert can15.run_gate("P6")["status"] == "pass"
    for rack in (can11, can15):
        s6 = rack.run_gate("S6")
        outcome = {m["name"].split(" ")[0]: m["outcome"] for m in s6["measurements"]}
        assert s6["status"] == "fail" and outcome["T1"] == "pass" and outcome["T2"] == "pass" and outcome["T5"] == "fail"


@pytest.mark.parametrize("deployment", ["pendulum_can11", "pendulum_can15"])
def test_p1_and_s4_score_a_session_of_the_rack_staircase_proved_on_the_twin(tmp_path, deployment):
    """P1 (gravity) and S4 (homing spread) on the rack read the runner's staircase session (dat_holds plan: one +-1 rad staircase, then
    HOMES +-0.5 rad ones). Sim first: the same steps played on the twin, written in the runner's layout, scored by the rack's reader;
    a heavier link turns P1 red, a creeping encoder zero S4 (2026-12-02, Lane D)."""
    st = PA.station(deployment)

    def session(name, faults=()):
        twin = PA.TwinStation(st, faults)
        runs = [twin.staircase("P1", **PA.STAIRCASE_P1)]
        for _ in range(PA.HOMES):
            if "S4" in faults:
                twin.encoder_offset += 2 * st.stop_allocation_mrad / 1000
            runs.append(twin.staircase("home", **PA.STAIRCASE_HOME))
        folder = PA.write_session(tmp_path / name, st.can_id, runs)
        return PA.driver(deployment, "rack", sessions={"P1": folder, "S4": folder})

    good = session("good")
    p1, s4 = good.run_gate("P1"), good.run_gate("S4")
    assert p1["status"] == "pass" and s4["status"] == "pass", (p1, s4)
    assert abs(p1["evidence"]["fit"]["gravity_nm"] - st.gravity_nm) / st.gravity_nm < 0.01
    assert next(m for m in s4["measurements"] if m["name"] == "homes")["value"] == PA.HOMES
    assert session("heavy", ("P1",)).run_gate("P1")["status"] == "fail"
    assert session("creep", ("S4",)).run_gate("S4")["status"] == "fail"
    assert PA.driver(deployment, "rack").run_gate("P1")["status"] == "not_run"  # no session: a motion gate, never a pass


@pytest.mark.parametrize("deployment", ["pendulum_can11", "pendulum_can15"])
def test_s8_p2_and_r2_score_a_reboot_receipt_and_the_sessions_around_it(tmp_path, deployment):
    """S8 / P2 on the rack (reboot_check.py's receipt: classify_boot of the boot stamps around a d reset, the home session before and the
    bring-up session after): REBOOTED, the after-session complete and started after the reboot, and its first home within 1 deg of the
    homes before. Sim first on the twin; red when the boot check says SAME_BOOT (S8's fault) or the frame came back a rotor turn off."""
    st = PA.station(deployment)

    def case(name, verdict="REBOOTED", lose_turn=False):
        twin = PA.TwinStation(st)
        before = PA.write_session(tmp_path / name / "before", st.can_id,
                                  [twin.staircase("home", **PA.STAIRCASE_HOME) for _ in range(3)], start_wall=1000.0)
        twin.power_cycle()
        if not lose_turn:  # booted hanging at its bottom: the absolute rotor encoder lands on the same rotor turn
            twin.encoder_offset -= PA.ROTOR_TURN_RAD
        after = PA.write_session(tmp_path / name / "after", st.can_id,
                                 [twin.staircase("home", **PA.STAIRCASE_HOME) for _ in range(2)], start_wall=2000.0)
        receipt = tmp_path / name / "receipt.json"
        receipt.write_text(json.dumps({"can_id": st.can_id, "verdict": verdict, "reboot_sent_utc": PA._iso(1500.0),
                                       "before_session": str(before), "after_session": str(after)}))
        rack = PA.driver(deployment, "rack", sessions={"S8": receipt})
        return rack.run_gate("servo.S8"), rack.run_gate("P2")

    s8, p2 = case("good")
    assert s8["status"] == "pass" and p2["status"] == "pass", (s8, p2)
    assert case("same", verdict="SAME_BOOT")[0]["status"] == "fail"  # the boot check lies: S8 red
    s8_lost, p2_lost = case("lost", lose_turn=True)
    assert s8_lost["status"] == "fail" and p2_lost["status"] == "fail"  # READY not re-established: a rotor turn off
    assert PA.driver(deployment, "rack").run_gate("P2")["status"] == "not_run"  # no receipt: never a pass
    # the receipt's own position reads (the link untouched through the reboot) decide the frame when present: a rotor turn is red
    for shift, want in ((0.0, "pass"), (0.1, "fail")):
        receipt = tmp_path / "good" / "receipt.json"
        doc = json.loads(receipt.read_text())
        doc.update(q_before=[{"q_rev": 0.0224, "mode": 0}], q_after=[{"q_rev": 0.0224 + shift, "mode": 0}])
        receipt.write_text(json.dumps(doc))
        assert PA.driver(deployment, "rack", sessions={"S8": receipt}).run_gate("servo.S8")["status"] == want


def test_r2_needs_every_station_ready_after_its_reboot(tmp_path, monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    receipts = {}
    for deployment, slot in (("pendulum_can11", "shoulder_pendulum"), ("pendulum_can15", "wrist_pendulum")):
        st = PA.station(deployment)
        twin = PA.TwinStation(st)
        before = PA.write_session(tmp_path / slot / "b", st.can_id, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=1000.0)
        twin.power_cycle()
        twin.encoder_offset -= PA.ROTOR_TURN_RAD
        after = PA.write_session(tmp_path / slot / "a", st.can_id, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=2000.0)
        receipts[f"{slot}.S8"] = tmp_path / slot / "r.json"
        receipts[f"{slot}.S8"].write_text(json.dumps({"can_id": st.can_id, "verdict": "REBOOTED", "reboot_sent_utc": PA._iso(1500.0),
                                                      "before_session": str(before), "after_session": str(after)}))
    result = PA.driver("one-dof-test-rack", "rack", sessions=receipts).run_gate("R2")
    assert result["status"] == "fail"
    assert set(result["evidence"]["missing_slots"]) == {"shoulder_free", "shoulder_hardstop", "wrist_free", "wrist_hardstop"}
    one = {k: v for k, v in receipts.items() if k.startswith("wrist")}
    assert PA.driver("one-dof-test-rack", "rack", sessions=one).run_gate("R2")["status"] == "fail"  # one station left unhomed


def test_p11_on_the_rack_reads_robot_activity_and_never_claims_remote_control(tmp_path, monkeypatch):
    """P11's own computer and fleet presence come from Robot Activity (its sampler heartbeat; the deployed registry's brain), no new
    viewer; remote control has no mechanism for a pendulum station, so P11 is partial at best. A stopped heartbeat (P11's fault) is red."""
    import os
    import time as clock

    registry = tmp_path / "robots.py"
    registry.write_text('def _pendulum(name, can, joint, station):\n    return Robot(name=name, brain="%s workstation")\n'
                        'RACK_WRIST_PENDULUM = _pendulum("rack_wrist_pendulum", 15, "wrist", "can15")\n' % os.uname().nodename)
    monkeypatch.setattr(PA, "ACTIVITY_REGISTRY", registry)
    monkeypatch.setattr(PA, "ACTIVITY", tmp_path / "activity")
    beat = tmp_path / "activity" / "rack_wrist_pendulum" / "latest.json"
    beat.parent.mkdir(parents=True)

    def p11(age_s):
        beat.write_text(json.dumps({"robot": "rack_wrist_pendulum", "t": clock.time() - age_s}))
        return PA.driver("pendulum_can15", "rack").run_gate("P11")

    fresh = p11(5.0)
    outcome = {m["name"].split(":")[0]: m["outcome"] for m in fresh["measurements"]}
    assert fresh["status"] == "partial" and outcome["own computer"] == "pass" and outcome["in the fleet view"] == "pass"
    assert outcome["remote control"] == "not_run"
    assert p11(600.0)["status"] == "fail"  # the heartbeat stopped


# Each station's D405 of record (sim2real.cards.deployments.one_dof_test_rack: the camera that sees the CAN id). Written out here on
# purpose: the test is the ruler, the judge reads them from the record.
SHOULDER_D405, WRIST_D405 = "218622276036", "218622274411"
D405_OF = {11: SHOULDER_D405, 15: WRIST_D405}


def _track(can_id, plumb_deg, gain=0.97, noise=0.05, seed=0, serial="record"):
    rng = np.random.default_rng(seed)
    q = np.radians(np.linspace(-20.0, 50.0, 60))
    serial = D405_OF.get(can_id) if serial == "record" else serial
    # a synthetic track is twin-style: no recording, its camera stand-in in `capture` (capture_serials reads it only for "twin" sessions)
    return {"can_id": can_id, "serial": serial, "session": "twin (synthetic)", "capture": {"serials": [D405_OF.get(can_id)]}, "rows": [
        {"wall": float(i), "q_rad": float(x), "qd_rad_s": 0.0, "strip_deg": float(gain * (np.degrees(x) - plumb_deg) + rng.normal(0, noise))}
        for i, x in enumerate(q)]}


def _recorded(folder, track, **changes):
    """A synthetic track backed by a recording the way rack_session + the recorder write one (a session folder with the capture's
    stamps.npz serial and frame stamps, and the encoder run its rows were read from), so the rack driver judges it as real."""
    session = _session_with_capture(folder, [track["serial"]], track["rows"], can_id=track["can_id"])
    return {**{k: v for k, v in track.items() if k != "capture"}, "session": str(session), **changes}


def test_s3_and_p3_on_the_rack_read_a_camera_track(tmp_path):
    """camera_track.py's rows (CAN 11's tag strip vs the encoder): S3 = the encoder tracks the camera with the station's camera sign of
    record; P3 = where the strip hangs plumb, less the plate's recorded tilt, vs the stored hanging zero, within 1 deg. Red: the
    flipped-motor fault (the strip turns the other way) and the 2 deg stored-zero fault."""
    st = PA.station("pendulum_can11")
    assert st.camera_sign_of_record == 1 and -3.4 < st.camera_plumb_offset_deg < -3.1  # 2026-12-03, from two sessions (sources)
    plumb = math.degrees(st.bottom_rad) + st.camera_plumb_offset_deg
    good, off, flipped = tmp_path / "good.json", tmp_path / "off.json", tmp_path / "flipped.json"
    good.write_text(json.dumps(_recorded(tmp_path / "g", _track(11, plumb + 0.3))))
    off.write_text(json.dumps(_recorded(tmp_path / "o", _track(11, plumb + 2.0))))
    flipped.write_text(json.dumps(_recorded(tmp_path / "f", _track(11, plumb, gain=-0.97))))
    rack = PA.driver("pendulum_can11", "rack", sessions={"S3": good, "P3": good})
    assert rack.run_gate("servo.S3")["status"] == "pass" and rack.run_gate("P3")["status"] == "pass"
    assert PA.driver("pendulum_can11", "rack", sessions={"S3": flipped}).run_gate("servo.S3")["status"] == "fail"
    assert PA.driver("pendulum_can11", "rack", sessions={"P3": off}).run_gate("P3")["status"] == "fail"
    # WHY: without the plate's tilt the same honest track reads 3.2 deg off (the 12-02 P3 FAIL); the tilt is the plate, not the zero
    untilted = dict(_track(11, math.degrees(st.bottom_rad) + 0.3))
    assert PA.judge_camera_zero(st, untilted, rehearsal=True)["status"] == "fail"
    assert PA.judge_camera_sign(st, _track(11, 14.9), description_sign=-1, rehearsal=True)["status"] == "fail"  # an explicit sign still wins
    assert PA.judge_camera_zero(st, {"rows": []})["status"] == "fail"  # no frames: fail closed
    single = dict(_track(11, 14.9), reference="none (a single tag: no plumb)")
    assert PA.judge_camera_zero(st, single, rehearsal=True)["status"] == "not_run"  # no vertical reference: never a P3 pass or fail
    # a station with no camera sign of record keeps S3 partial (CAN 15 had none until 2026-12-11)
    import dataclasses
    st15 = dataclasses.replace(PA.station("pendulum_can15"), camera_sign_of_record=None)
    assert PA.judge_camera_sign(st15, _track(15, 8.6), rehearsal=True)["status"] == "partial"


def test_can15_s3_on_the_rack_reads_its_tag2_track_against_the_measured_camera_sign(tmp_path):
    """CAN 15's camera sign of record is the one measured from November's D405 218622274411 video (bam_dev_pkgs calibration
    2026-12-11-can15-camera-sign.json), never the config's nominal sign. Its tag-2 track passes S3; the flipped-motor track fails."""
    st = PA.station("pendulum_can15")
    assert st.camera_sign_of_record == 1 and "2026-12-11-can15-camera-sign" in st.sources["camera_sign_of_record"]
    good, flipped = tmp_path / "good.json", tmp_path / "flipped.json"
    good.write_text(json.dumps(_recorded(tmp_path / "g", dict(_track(15, 8.6), reference="none (a single tag: no plumb)"))))
    flipped.write_text(json.dumps(_recorded(tmp_path / "f", dict(_track(15, 8.6, gain=-0.97), reference="none (a single tag: no plumb)"))))
    assert PA.driver("pendulum_can15", "rack", sessions={"S3": good}).run_gate("servo.S3")["status"] == "pass"
    assert PA.driver("pendulum_can15", "rack", sessions={"S3": flipped}).run_gate("servo.S3")["status"] == "fail"
    assert PA.driver("pendulum_can15", "rack", sessions={"P3": good}).run_gate("P3")["status"] == "not_run"  # one tag: no plumb


def test_can15_s3_plan_is_slow_inside_the_window_and_cap_and_records_the_d405():
    st = PA.station("pendulum_can15")
    plan = PA.S3_PLAN_CAN15
    assert plan["cameras"] == ["218622274411"] and plan["realtime_loop"] == 1 and plan["escalate"] is True
    assert plan["cameras"] == [st.camera_serial]  # the plan records the camera the judge will hold the track to
    stairs = [s for s in plan["steps"] if s["kind"] == "staircase"]
    assert stairs and all(s["can_id"] == 15 for s in stairs)
    window = (-2.85, 3.32)  # bam_dev_pkgs one_dof_test_rack config/hardware.py wrist_pendulum board_window_rad
    for step in stairs:
        assert step["cap_nm"] <= st.cap_nm == 1.5 and step["speed_rad_s"] <= 0.2
        guard = step["amplitude_rad"] + 0.15  # the runner's staircase travel guard, about the resting q0 (the bottom)
        assert window[0] < st.bottom_rad - guard and st.bottom_rad + guard < window[1]
    # the archive copy the real command reads is this plan, byte for byte in content
    path = Path(PA.S3_PLAN_CAN15_PATH)
    if path.exists():
        assert json.loads(path.read_text()) == plan


def test_can15_s3_real_command_records_tracks_and_judges():
    command = PA.ready_to_run(PA.station("pendulum_can15"))["S3"]
    assert "--station can15" in command and "--speed-fraction 0.1" in command and "rig.slice" in command
    assert PA.S3_PLAN_CAN15_PATH in command
    assert "camera_track.py <dir> <track.json> --serial 218622274411 --can-id 15 --tag 2" in command
    assert "run pendulum_can15 --backend rack --only S3 --session S3=<track.json>" in command
    assert "--session S8=<the reboot receipt> --session P5=" in command  # PreflightCheck's READY + warm-up evidence on the rack
    assert "P3" not in PA.ready_to_run(PA.station("pendulum_can15"))  # a single tag has no plumb


@pytest.mark.parametrize("fault, status", [((), "pass"), (("S3",), "fail")])
def test_can15_s3_plan_on_the_twin_through_the_rack_judge(fault, status):
    """Sim first: the S3 plan's staircases played on the CAN 15 twin, its camera stand-in made into a camera_track.py track, scored
    by the rack's S3 judge. The twin's S3 fault (the board's output sign flipped) turns it red."""
    st = PA.station("pendulum_can15")
    track = PA.twin_s3_track(st, faults=fault)
    assert track["can_id"] == 15 and len(track["rows"]) > 100
    assert PA.judge_camera_sign(st, track, rehearsal=True)["status"] == status


# WHY (2026-12-11, the roadmap coordinator at pinned 58968c6, Zach's finding): judge_camera_sign never checked that a track belongs to
# THIS station. CAN 15's twin track relabelled with the shoulder D405's serial, with can_id 11, or with no serial and no can_id all
# passed S3. A track proves a station's sign only when its recorded camera serial and CAN id are that station's of record.
def _can15_track(**changes):
    track = PA.twin_s3_track(PA.station("pendulum_can15"))
    track.update(changes)
    return track


def test_s3_passes_a_track_from_this_stations_own_d405():
    """Case (b): the recorded physical serial is this station's camera of record -> may pass (CAN 15 and CAN 11 each on their own)."""
    out = PA.judge_camera_sign(PA.station("pendulum_can15"), _can15_track(serial=WRIST_D405, can_id=15), rehearsal=True)
    assert out["status"] == "pass", out
    assert out["evidence"]["identity"]["case"] == "station_serial"
    st11 = PA.station("pendulum_can11")
    own = _track(11, math.degrees(st11.bottom_rad) + st11.camera_plumb_offset_deg + 0.3)
    assert own["serial"] == SHOULDER_D405
    assert PA.judge_camera_sign(st11, own, rehearsal=True)["status"] == "pass"
    assert PA.judge_camera_zero(st11, dict(own, reference="plate 25 -> 26"), rehearsal=True)["status"] == "pass"


def test_s3_fails_a_track_from_the_shoulder_d405():
    """Another station's camera (CAN 11's shoulder D405) cannot prove CAN 15's sign: FAIL, never pass."""
    out = PA.judge_camera_sign(PA.station("pendulum_can15"), _can15_track(serial=SHOULDER_D405), rehearsal=True)
    assert out["status"] == "fail", out
    assert out["evidence"]["identity"]["case"] == "wrong_station"


def test_s3_fails_a_track_recorded_for_another_can_id():
    """CAN 15's judge given CAN 11's track id: FAIL."""
    out = PA.judge_camera_sign(PA.station("pendulum_can15"), _can15_track(can_id=11), rehearsal=True)
    assert out["status"] == "fail", out
    assert out["evidence"]["identity"]["case"] == "wrong_station"


@pytest.mark.parametrize("missing", [{"serial": None, "can_id": None}, {"serial": None}, {"can_id": None}, "absent"])
def test_s3_never_passes_a_track_missing_its_identity(missing):
    """Case (a): no recorded serial or no CAN id is missing evidence: not_run / partial, never a pass."""
    if missing == "absent":
        track = {k: v for k, v in _can15_track().items() if k not in ("serial", "can_id")}
    else:
        track = _can15_track(**missing)
    out = PA.judge_camera_sign(PA.station("pendulum_can15"), track, rehearsal=True)
    assert out["status"] in ("not_run", "partial"), out
    assert out["evidence"]["identity"]["case"] == "missing"


def test_s3_fails_an_empty_track():
    out = PA.judge_camera_sign(PA.station("pendulum_can15"), _can15_track(rows=[]), rehearsal=True)
    assert out["status"] == "fail", out


@pytest.mark.parametrize("label", ["D405", "wrist D405 (tag 2)", "rack_wrist_cam"])
def test_s3_is_partial_when_the_camera_is_a_label_not_a_serial(label):
    """Case (c): a name is not a physical serial, so it cannot prove which camera saw the link: partial, with a reason."""
    out = PA.judge_camera_sign(PA.station("pendulum_can15"), _can15_track(serial=label), rehearsal=True)
    assert out["status"] == "partial", out
    identity = out["evidence"]["identity"]
    assert identity["case"] == "label" and "serial" in identity["reason"]


def test_p3_applies_the_same_station_identity():
    """P3 reads the same camera track: another station's serial or CAN id fails; missing identity never passes."""
    st11 = PA.station("pendulum_can11")
    good = dict(_track(11, math.degrees(st11.bottom_rad) + st11.camera_plumb_offset_deg + 0.3), reference="plate 25 -> 26")
    assert PA.judge_camera_zero(st11, dict(good, serial=WRIST_D405), rehearsal=True)["status"] == "fail"
    assert PA.judge_camera_zero(st11, dict(good, can_id=15), rehearsal=True)["status"] == "fail"
    assert PA.judge_camera_zero(st11, dict(good, serial=None, can_id=None), rehearsal=True)["status"] in ("not_run", "partial")
    assert PA.judge_camera_zero(st11, dict(good, serial="shoulder D405"), rehearsal=True)["status"] == "partial"


def test_the_rack_driver_hands_a_track_without_a_can_id_to_the_judge(tmp_path):
    """The rack driver no longer blanks a track whose can_id is missing: the judge sees it and reads it as missing evidence."""
    path = tmp_path / "track.json"
    path.write_text(json.dumps(_recorded(tmp_path, _can15_track(), can_id=None)))
    out = PA.driver("pendulum_can15", "rack", sessions={"S3": path}).run_gate("servo.S3")
    assert out["status"] in ("not_run", "partial"), out


# WHY (2026-12-11, Zach's replay of the three real 2026-12-02 SHOULDER tracks through 58968c6's RackSource): native on CAN 11 they
# pass S3/P3 and intact on CAN 15 they fail, but relabelled can_id -> 15 they PASSED CAN 15's S3, and relabelled can_id AND serial to
# the wrist D405's they still passed. Each session's capture (cameras/*.stamps.npz, written by the recorder) stores the physical serial
# 218622276036. A row label alone cannot prove identity: S3 holds the track's label to the capture it was read from, and the capture to
# the station's camera of record. Read-only fixtures: the archived tracks and their sessions (referenced, never copied).
DEC2_TRACKS = Path("/archive/datasets/bam_rig/rack_2026-12-02/acceptance_laned/tracks")
DEC2 = ["can11_holdsA.json", "can11_b123_rt_2155.json", "can11_heldout_b5.json"]
needs_dec2 = pytest.mark.skipif(not all((DEC2_TRACKS / name).is_file() for name in DEC2), reason="the archived 2026-12-02 tracks")


def _dec2(name, tmp_path, **relabel):
    """The archived track, relabelled (a copy in tmp_path; its `session` still points at the real archived capture)."""
    track = json.loads((DEC2_TRACKS / name).read_text())
    assert Path(track["session"], "cameras").is_dir()
    path = tmp_path / name
    path.write_text(json.dumps({**track, **relabel}))
    return path


def _gate(deployment, gate, path):
    return PA.driver(deployment, "rack", sessions={gate: path}).run_gate("servo.S3" if gate == "S3" else gate)


@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_shoulder_tracks_pass_can11_and_fail_can15_intact(name, tmp_path):
    path = _dec2(name, tmp_path)
    assert _gate("pendulum_can11", "S3", path)["status"] == "pass"
    assert _gate("pendulum_can15", "S3", path)["status"] == "fail"


@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_shoulder_tracks_relabelled_can_id_only_fail_can15(name, tmp_path):
    """(a) can_id-only forgery: the label still names the shoulder D405, so CAN 15's S3 (and P3) FAIL."""
    path = _dec2(name, tmp_path, can_id=15)
    assert _gate("pendulum_can15", "S3", path)["status"] == "fail"
    assert _gate("pendulum_can15", "P3", path)["status"] == "fail"


@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_shoulder_tracks_forged_can_id_and_serial_fail_can15(name, tmp_path):
    """(b) can_id AND serial relabelled to the wrist's: the capture's stamps.npz says 218622276036, contradicting the label: FAIL."""
    path = _dec2(name, tmp_path, can_id=15, serial=WRIST_D405)
    s3 = _gate("pendulum_can15", "S3", path)
    assert s3["status"] == "fail", s3["evidence"].get("identity")
    identity = s3["evidence"]["identity"]
    assert identity["case"] == "capture_contradicts_label" and identity["capture_serials"] == [SHOULDER_D405]
    assert _gate("pendulum_can15", "P3", path)["status"] == "fail"


# WHY (2026-12-11, Zach, verified on the archive): in the three 12-02 sessions every one of the 2,116 track rows' q_rad is the session's
# own encoder run NPZ (session.json steps[].files) linearly interpolated at the row's wall time, bit for bit, and every row's wall is a
# frame stamp of the recorded camera's stamps.npz (qd is NOT exact, so it is not asserted). That is a second, capture-backed identity
# oracle beside the stamps serial: rows not derivable from their own session's encoder run are forged.
@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_rows_trace_bit_for_bit_to_their_own_encoder_runs(name, tmp_path):
    out = _gate("pendulum_can11", "S3", _dec2(name, tmp_path))
    assert out["status"] == "pass"
    trace = out["evidence"]["identity"]["trace"]
    rows = len(json.loads((DEC2_TRACKS / name).read_text())["rows"])
    assert trace["rows"] == trace["q_traced"] == trace["wall_traced"] == rows


@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_rows_with_q_shifted_one_sample_fail(name, tmp_path):
    """A forged row set: every native label intact, q_rad taken from the next row (shifted by one sample): not derivable: FAIL."""
    track = json.loads((DEC2_TRACKS / name).read_text())
    q = [r["q_rad"] for r in track["rows"]]
    rows = [dict(r, q_rad=q[i + 1]) for i, r in enumerate(track["rows"][:-1])]
    out = _gate("pendulum_can11", "S3", _dec2(name, tmp_path, rows=rows))
    assert out["status"] == "fail" and out["evidence"]["identity"]["case"] == "untraceable_rows"
    assert _gate("pendulum_can11", "P3", _dec2(name, tmp_path, rows=rows))["status"] == "fail"


@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_rows_with_walls_off_the_camera_stamps_fail(name, tmp_path):
    track = json.loads((DEC2_TRACKS / name).read_text())
    rows = [dict(r, wall=r["wall"] + 1e-3) for r in track["rows"]]
    out = _gate("pendulum_can11", "S3", _dec2(name, tmp_path, rows=rows))
    assert out["status"] == "fail" and out["evidence"]["identity"]["case"] == "untraceable_rows"


@needs_dec2
@pytest.mark.parametrize("name", DEC2)
def test_dec2_can15_labels_on_can11_rows_trace_to_nothing(name, tmp_path):
    """CAN 15's labels on CAN 11's rows: no CAN 15 encoder run and no wrist capture in that session back a single row: FAIL."""
    out = _gate("pendulum_can15", "S3", _dec2(name, tmp_path, can_id=15, serial=WRIST_D405))
    assert out["status"] == "fail"
    assert out["evidence"]["identity"]["trace"]["q_traced"] == 0


def _session_with_capture(tmp_path, serials, rows=(), can_id=15):
    """A session folder holding one recorder capture per serial (cameras/cam_<serial>.stamps.npz with its `serial` field and the rows'
    frame stamps) and one encoder run the rows were read from (session.json steps[].files), as rack_session + the recorder write them."""
    session = tmp_path / "session"
    (session / "cameras").mkdir(parents=True)
    (session / "runs").mkdir()
    wall = np.array([r["wall"] for r in rows], float)
    for serial in serials:
        np.savez(session / "cameras" / f"cam_{serial}.stamps.npz", wall=wall, serial=np.array(serial))
    np.savez(session / "runs" / "s01.npz", wall=wall, q=np.array([r["q_rad"] for r in rows], float))
    (session / "session.json").write_text(json.dumps({"steps": [{"can_id": can_id, "files": ["runs/s01.npz"]}]}))
    return session


def test_s3_judges_the_capture_serial_from_the_sessions_stamps(tmp_path):
    """(c) S3 reads the physical serial the recorder stored (stamps.npz `serial`), not the row label: the wrist D405's capture with
    the wrist label passes; the shoulder's capture under a wrist label fails; no capture at all is never a pass."""
    st = PA.station("pendulum_can15")
    track = PA.twin_s3_track(st)
    wrist = _session_with_capture(tmp_path / "w", [WRIST_D405], track["rows"])
    shoulder = _session_with_capture(tmp_path / "s", [SHOULDER_D405], track["rows"])
    own = PA.judge_camera_sign(st, dict(track, session=str(wrist), serial=WRIST_D405))
    assert own["status"] == "pass" and own["evidence"]["identity"]["capture_serials"] == [WRIST_D405]
    forged = PA.judge_camera_sign(st, dict(track, session=str(shoulder), serial=WRIST_D405))
    assert forged["status"] == "fail" and forged["evidence"]["identity"]["case"] == "capture_contradicts_label"
    nothing = PA.judge_camera_sign(st, dict(track, session=str(tmp_path / "no_such_session"), serial=WRIST_D405))
    assert nothing["status"] in ("not_run", "partial") and nothing["evidence"]["identity"]["case"] == "no_capture"
    unreadable = _session_with_capture(tmp_path / "u", [])
    np.savez(unreadable / "cameras" / "cam_x.stamps.npz", wall=np.arange(3.0))  # a capture that recorded no serial
    blank = PA.judge_camera_sign(st, dict(track, session=str(unreadable), serial=WRIST_D405))
    assert blank["status"] in ("not_run", "partial") and blank["evidence"]["identity"]["case"] == "no_capture"


# WHY (2026-12-11, the coordinator, after Zach verified 930ca0f): a track whose session says "twin (...)" carried its own camera
# stand-in and passed through the rack entry point, so twin evidence could stand in for a real proof. On the rack (and in the judge by
# default) a twin-declared track FAILS; a deliberate rehearsal is an explicit flag and stays labelled twin.
def test_the_rack_driver_fails_a_twin_declared_track(tmp_path):
    st = PA.station("pendulum_can15")
    path = tmp_path / "twin.json"
    path.write_text(json.dumps(PA.twin_s3_track(st)))
    out = PA.driver("pendulum_can15", "rack", sessions={"S3": path}).run_gate("servo.S3")
    assert out["status"] == "fail" and out["evidence"]["identity"]["case"] == "twin_evidence"
    # real rows dressed as a twin session with the wrist's stand-in: still a fail
    forged = tmp_path / "forged.json"
    forged.write_text(json.dumps(dict(PA.twin_s3_track(st), session="twin (forged)", capture={"serials": [WRIST_D405]})))
    assert PA.driver("pendulum_can15", "rack", sessions={"S3": forged}).run_gate("servo.S3")["status"] == "fail"


def test_the_judge_fails_a_twin_track_unless_rehearsal_is_asked_for():
    st = PA.station("pendulum_can15")
    assert PA.judge_camera_sign(st, PA.twin_s3_track(st))["status"] == "fail"
    assert PA.judge_camera_zero(PA.station("pendulum_can11"), PA.twin_s3_track(PA.station("pendulum_can11")))["status"] == "fail"


def test_a_twin_rehearsal_still_passes_and_stays_labelled_twin():
    st = PA.station("pendulum_can15")
    out = PA.judge_camera_sign(st, PA.twin_s3_track(st), rehearsal=True)
    assert out["status"] == "pass"
    assert out["evidence"]["identity"]["rehearsal"] is True and out["evidence"]["mode"] == "twin rehearsal"
    assert PA.judge_camera_sign(st, PA.twin_s3_track(st, faults=("S3",)), rehearsal=True)["status"] == "fail"


def test_p9_on_the_rack_reads_a_crash_receipt_and_the_next_session(tmp_path):
    """p9_crash.py: our own session SIGKILLed mid-hold, clear_faults, then the next session (the next preflight). Partial (the guard trip
    is not injected on the rack); red when the recovery failed (P9's fault: recover_to_ready returns False) or the next session did not run."""
    st = PA.station("pendulum_can15")
    twin = PA.TwinStation(st)
    crash = PA.write_session(tmp_path / "crash", 15, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=1000.0)
    doc = json.loads((crash / "session.json").read_text())
    doc["status"] = "interrupted"
    (crash / "session.json").write_text(json.dumps(doc))
    recover = PA.write_session(tmp_path / "recover", 15, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=3000.0)

    def p9(returncode=0, mode=0, recover_session=recover):
        receipt = tmp_path / f"r{returncode}{mode}.json"
        receipt.write_text(json.dumps({"can_id": 15, "crash_session": str(crash), "recover_session": str(recover_session),
                                       "crash_utc": PA._iso(1100.0), "recovered_utc": PA._iso(1200.0),
                                       "recovery_act": {"returncode": returncode}, "after_recovery_q": [{"mode": mode, "fault": 0}]}))
        return PA.driver("pendulum_can15", "rack", sessions={"P9": receipt}).run_gate("P9")

    assert p9()["status"] == "partial"
    assert p9(returncode=1)["status"] == "fail" and p9(mode=11)["status"] == "fail"
    assert p9(recover_session=tmp_path / "never")["status"] == "fail"


def test_s7_on_the_rack_reads_a_thermal_run_and_refuses_one_older_than_the_reassembly(tmp_path):
    st = PA.station("pendulum_can15")

    def s7(peak, residual, mtime):
        run = tmp_path / f"can15_thermal_{peak}_{mtime}.json"
        run.write_text(json.dumps({"kind": "thermal", "can_id": 15, "reason": "complete", "args": {"currents": "2.0"},
                                   "estimates": [{"winding_c": 22.0, "board_c": 22.0}, {"winding_c": peak, "board_c": 30.0}]}))
        run.with_name(run.stem + "_model.json").write_text(json.dumps({"kept_order": 2, "fits": {"2": {"residual_rms_c": residual}}}))
        os.utime(run, (mtime, mtime))
        return PA.driver("pendulum_can15", "rack", sessions={"S7": run}).run_gate("S7")

    fresh = PA._utc(PA.REASSEMBLED_UTC[15]) + 86400.0
    assert s7(70.0, 1.7, fresh)["status"] == "pass"
    assert s7(st.winding_cap_c + 5.0, 1.7, fresh)["status"] == "fail"  # over the cap (S7's fault lowers the cap under the peak)
    assert s7(70.0, 7.0, fresh)["status"] == "fail"  # the thermometer disagrees with its model
    assert s7(70.0, 1.7, fresh - 2 * 86400.0)["status"] == "fail"  # measured before the rack was rebuilt: stale


def test_s9_on_the_rack_reads_a_duty_session_and_needs_its_span(tmp_path):
    """S9 from a duty-cycle session: clean faults, every step complete, a span >= 30 min, homing drift (first vs last home) within the
    allocation; a fault code mid-sweep (S9's fault) or a short session is red."""
    st = PA.station("pendulum_can11")
    twin = PA.TwinStation(st)
    runs = [twin.staircase("home start", **PA.STAIRCASE_HOME), twin.staircase("home end", **PA.STAIRCASE_HOME)]

    def s9(span_s, fault=False):
        folder = PA.write_session(tmp_path / f"s9_{span_s}_{fault}", 11, runs, start_wall=1000.0)
        doc = json.loads((folder / "session.json").read_text())
        doc["end_wall"] = 1000.0 + span_s
        (folder / "session.json").write_text(json.dumps(doc))
        if fault:
            npz = sorted((folder / "runs").glob("*.npz"))[0]
            data = dict(np.load(npz))
            data["fault"][len(data["fault"]) // 2] = 33.0
            np.savez(npz, **data)
        return PA.driver("pendulum_can11", "rack", sessions={"S9": folder}).run_gate("servo.S9")

    assert s9(1900.0)["status"] == "pass"
    assert s9(600.0)["status"] == "fail" and s9(1900.0, fault=True)["status"] == "fail"


def test_s9_drift_reads_sweep_homes_when_the_session_has_them(tmp_path):
    """S9's homing drift from the session's first and last SWEEP homes (S4's method, HomePendulumBottom's sweep_zero) when it has them.
    WHY (2026-12-03, CAN 15 on 24 V): the staircase bottom spreads 2-5 deg within one CAN 15 session (static friction ~ its 0.117 N.m
    gravity), so a clean 30 min duty run read 47 mrad of "drift"; S4 had already moved to sweeps for the same reason."""
    st = PA.station("pendulum_can15")
    twin = PA.TwinStation(st)
    sweep = PA.SWEEP_HOME[15]
    runs = [twin.triangle("DAT S9 sweep home start", sweep["amplitude_rad"], sweep["speed_rad_s"], sweep["cap_nm"]),
            twin.staircase("between", **PA.STAIRCASE_HOME),
            twin.triangle("DAT S9 sweep home end", sweep["amplitude_rad"], sweep["speed_rad_s"], sweep["cap_nm"])]
    folder = PA.write_session(tmp_path / "s9_sweeps", 15, runs, start_wall=1000.0)
    doc = json.loads((folder / "session.json").read_text())
    doc["end_wall"] = 1000.0 + 1900.0
    (folder / "session.json").write_text(json.dumps(doc))
    answer = PA.driver("pendulum_can15", "rack", sessions={"S9": folder}).run_gate("servo.S9")
    drift = [m for m in answer["measurements"] if m["name"].startswith("homing drift")]
    assert drift and "sweep" in drift[0]["name"] and drift[0]["outcome"] == "pass", answer
    assert answer["status"] == "pass", answer


def test_s9_drift_compares_the_mean_of_each_end_s_sweep_group(tmp_path):
    """Three sweep homes at each end: the drift is |mean(end group) - mean(start group)|, so one home's scatter (CAN 15's S4 sigma
    5.5 mrad; two single homes differ by ~7.8 mrad on noise alone, 12.1 mrad on 2026-12-03) cannot fail it, and a real 20 mrad slip
    between the groups still does."""
    st = PA.station("pendulum_can15")
    sweep = PA.SWEEP_HOME[15]

    def session(name, slip_rad):
        twin = PA.TwinStation(st)
        group = lambda tag: [twin.triangle(f"DAT S9 sweep home {tag} {i}", sweep["amplitude_rad"], sweep["speed_rad_s"], sweep["cap_nm"])
                             for i in range(3)]
        runs = group("start") + [twin.staircase("between", **PA.STAIRCASE_HOME)]
        twin.encoder_offset += slip_rad  # the encoder frame slips between the groups
        runs += group("end")
        folder = PA.write_session(tmp_path / name, 15, runs, start_wall=1000.0)
        doc = json.loads((folder / "session.json").read_text())
        doc["end_wall"] = 1000.0 + 1900.0
        (folder / "session.json").write_text(json.dumps(doc))
        answer = PA.driver("pendulum_can15", "rack", sessions={"S9": folder}).run_gate("servo.S9")
        return next(m for m in answer["measurements"] if m["name"].startswith("homing drift"))

    clean = session("clean", 0.0)
    assert "mean" in clean["name"] and clean["outcome"] == "pass", clean
    assert session("slipped", 0.020)["outcome"] == "fail"


def test_p8_on_the_rack_needs_the_update_and_the_rollback(tmp_path):
    st = PA.station("pendulum_can15")
    twin = PA.TwinStation(st)
    upd = PA.write_session(tmp_path / "upd", 15, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=1000.0)
    rb = PA.write_session(tmp_path / "rb", 15, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=2000.0)

    def p8(**doc):
        receipt = tmp_path / f"p8_{len(doc)}_{doc.get('rollback_session') is None}.json"
        receipt.write_text(json.dumps({"previous_tree": "tree_a", "update_tree": "tree_b", "update_session": str(upd), **doc}))
        return PA.driver("pendulum_can15", "rack", sessions={"P8": receipt}).run_gate("P8")

    assert p8(rollback_session=str(rb))["status"] == "pass"
    assert p8()["status"] == "partial"  # the rollback not run: never a pass
    assert p8(rollback_session=str(rb), update_tree="tree_a")["status"] == "fail"  # no new tree
    assert p8(rollback_session=str(tmp_path / "missing"))["status"] == "fail"


def test_the_rack_preflight_is_ready_only_from_a_bring_up_after_the_last_reboot_and_the_same_boot(tmp_path, monkeypatch):
    """Evidence mode (2026-12-02): the rack driver never moves, so its PreflightCheck answers Home / Calibrate / the warm-up only from a
    real bring-up after the last reboot (the S8 receipt and its after-session), a ladder session after that reboot (P5), and a live boot
    stamp that classifies SAME_BOOT against the receipt's (the boards kept power). A reboot since, or no ladder after it: refused."""
    st = PA.station("pendulum_can15")
    twin = PA.TwinStation(st)
    before = PA.write_session(tmp_path / "before", 15, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=1000.0)
    after = PA.write_session(tmp_path / "after", 15, [twin.staircase("h", **PA.STAIRCASE_HOME)], start_wall=2000.0)
    ladder = _session(tmp_path / "ladder", 15, [0.4, 0.6], [36.5, 37.0], kind="waypoints")
    for npz in (ladder / "runs").glob("*.npz"):
        data = dict(np.load(npz))
        data["wall"] = np.full_like(data["t"], 2500.0)
        np.savez(npz, **data)
    stamp = {"board_id": "3d5b7053", "uptime_ms": 2_147_200_000, "host_wall_s": 1600.0, "host_boottime_s": 1600.0, "host_boot_id": "h"}
    receipt = tmp_path / "receipt.json"
    receipt.write_text(json.dumps({"can_id": 15, "verdict": "REBOOTED", "reboot_sent_utc": PA._iso(1500.0), "before_session": str(before),
                                   "after_session": str(after), "after": [stamp],
                                   "q_before": [{"q_rev": 0.0224}], "q_after": [{"q_rev": 0.0224, "mode": 0}]}))

    def rack(now_uptime_ms):
        now = dict(stamp, uptime_ms=now_uptime_ms, host_wall_s=4600.0, host_boottime_s=4600.0)
        monkeypatch.setattr(PA.RackSource, "boot_stamp_now", lambda self, s: now)
        return PA.driver("pendulum_can15", "rack", sessions={"S8": receipt, "P5": ladder})

    same = rack(stamp["uptime_ms"] + 3_000_000)
    assert same.board_boot_verdict() == "SAME_BOOT" and same.home() is True and same.calibrate() is True
    assert same.execute_joint_trajectory("warmup", 1.0)["ok"] is True
    assert same.preflight({}) == "SUCCESS"
    rebooted = rack(2_147_190_000)  # the counter dropped: rebooted since the READY evidence
    assert rebooted.board_boot_verdict() == "REBOOTED" and rebooted.home() is False and "REBOOTED" in rebooted.motion_refused
    no_ladder = PA.driver("pendulum_can15", "rack", sessions={"S8": receipt})
    monkeypatch.setattr(PA.RackSource, "boot_stamp_now", lambda self, s: dict(stamp, uptime_ms=stamp["uptime_ms"] + 3_000_000,
                                                                              host_wall_s=4600.0, host_boottime_s=4600.0))
    assert no_ladder.execute_joint_trajectory("warmup", 0.1)["ok"] is False


def test_a_bring_up_can_be_the_first_steps_of_a_session_whose_last_step_was_crashed(tmp_path):
    folder = tmp_path / "s"
    folder.mkdir()
    (folder / "session.json").write_text(json.dumps({"status": "interrupted", "start_wall": 5.0, "steps": [
        {"kind": "staircase", "status": "complete"}, {"kind": "pause"}, {"kind": "staircase", "status": "complete"},
        {"kind": "pause"}, {"kind": "staircase", "status": "interrupted"}]}))
    rack = PA.RackSource([PA.station("pendulum_can15")])
    assert rack._session_status(folder) == (False, 5.0)
    assert rack._session_status(folder, 3) == (True, 5.0) and rack._session_status(folder, 5) == (False, 5.0)
    # a SIGKILLed session (P9's crash) never writes session.json: its finished runs' own records say which steps completed
    twin = PA.TwinStation(PA.station("pendulum_can15"))
    killed = PA.write_session(tmp_path / "killed", 15, [twin.staircase("h", **PA.STAIRCASE_HOME) for _ in range(3)])
    for npz in (killed / "runs").glob("*.npz"):
        data = dict(np.load(npz))
        data["wall"] = np.full_like(data["t"], 7.0)
        np.savez(npz, **data)
    assert rack._session_status(killed) == (False, 7.0)
    assert rack._session_status(killed, 5) == (True, 7.0) and rack._session_status(killed, 7) == (False, 7.0)


def test_p7_on_the_rack_reads_a_power_cut_receipt(tmp_path):
    """p7_power_cut.py (a person unplugs and replugs the rack; the agent only reads): REBOOTED, stopped and fault-free, the same position
    (frame kept), READY within 120 s. A boot check that missed the cut (P7's fault: SAME_BOOT) or a slow read is red."""
    def p7(verdict="REBOOTED", shift=0.0, ready_s=12.0):
        receipt = tmp_path / f"p7_{verdict}_{shift}_{ready_s}.json"
        receipt.write_text(json.dumps({"ready_read_s": ready_s, "boards": {"15": {
            "verdict": verdict, "q_before": [{"q_rev": 0.0224}], "q_after": [{"q_rev": 0.0224 + shift, "mode": 0, "fault": 0}]}}}))
        return PA.driver("pendulum_can15", "rack", sessions={"P7": receipt}).run_gate("P7")

    assert p7()["status"] == "pass"
    assert p7(verdict="SAME_BOOT")["status"] == "fail" and p7(shift=0.1)["status"] == "fail" and p7(ready_s=200.0)["status"] == "fail"


@pytest.mark.skipif(not Path(PA.FIDELITY_RECORDS["pendulum_can11"]["twin_file"]).is_file(), reason="the twin of record is on this machine only")
def test_p1_reference_is_the_units_twin_of_record():
    """P1 compares against the unit's calibrated value of record (the dispatcher, 2026-12-02), never CAD: the twin of record's gravity."""
    twin = json.loads(Path(PA.FIDELITY_RECORDS["pendulum_can11"]["twin_file"]).read_text())
    assert PA.station("pendulum_can11").gravity_nm == pytest.approx(float(twin["overrides"]["gravity_nm"]))


@pytest.mark.parametrize("deployment", ["pendulum_can11", "pendulum_can15"])
def test_s4_sweep_homes_on_the_rack_proved_on_the_twin(tmp_path, deployment):
    """S4 with homing_agent's winner (HomePendulumBottom's sweep, robot_msgs sweep_zero) from the runner's gravity runs; a creeping zero
    is red. The rack reader prefers a session's sweep homes over its staircase homes."""
    st = PA.station(deployment)
    sweep = PA.SWEEP_HOME[st.can_id]

    def session(name, faults=()):
        twin = PA.TwinStation(st, faults)
        runs = []
        for _ in range(PA.HOMES):
            if "S4" in faults:
                twin.encoder_offset += 2 * st.stop_allocation_mrad / 1000
            runs.append(twin.triangle("sweep", sweep["amplitude_rad"], sweep["speed_rad_s"], sweep["cap_nm"]))
        return PA.driver(deployment, "rack", sessions={"S4": PA.write_session(tmp_path / name, st.can_id, runs)}).run_gate("S4")

    good = session("good")
    assert good["status"] == "pass" and "sweep_zero" in good["evidence"]["how"], good
    assert session("creep", ("S4",))["status"] == "fail"


def test_the_held_gravity_fit_needs_both_sides():
    holds = [{"q_rad": q, "tau_nm": 2.0 * math.sin(q - 0.2), "side": 1.0} for q in (0.0, 0.3, 0.6, 0.9)]
    assert PA.fit_held_gravity(holds) is None and PA.fit_held_gravity([]) is None
    both = holds + [dict(h, side=-1.0) for h in holds]
    fit = PA.fit_held_gravity(both)
    assert fit["gravity_nm"] == pytest.approx(2.0) and fit["bottom_rad"] == pytest.approx(0.2)


REAL_SWEEP = Path("/archive/datasets/bam_rig/rack_2026-11-30/can11_speed_sweep_v2/real/can11_speed_sweep_v2_1130")


@pytest.mark.skipif(not (REAL_SWEEP / "runs").is_dir(), reason="the 2026-11-30 CAN 11 real sweep is on this machine only")
def test_the_real_11_30_sweep_scores_under_both_limits():
    rack = PA.driver("pendulum_can11", "rack", sessions={"P4": REAL_SWEEP, "P5": REAL_SWEEP})
    p4, p5 = rack.run_gate("P4"), rack.run_gate("P5")
    peak = next(m for m in p4["measurements"] if m["name"] == "peak_tracking_error_deg")["value"]
    volts = next(m for m in p5["measurements"] if m["name"] == "peak_bus_voltage_v")["value"]
    print(f"\nreal 11-30 sweep: peak tracking {peak:.3f} deg, peak bus {volts:.2f} V")
    assert 1.1 < peak < 1.2 and volts == 38.5 and p4["status"] == "pass" and p5["status"] == "pass"


def _diagnose_lines(uuid15: str = "3d5b7053-3d4b-4ec5-82a6-5e78b8e27973", fault: str = "0 (none)", firmware: str = "1.1.2") -> str:
    lines = [{"record": "status", "path": "fdcanusb-272813EF/can", "level": "ok", "message": "6 board(s) answer"}]
    for can_id, uuid in ((11, "e68d08fb-bc19-4e80-9d59-26e1c9624cde"), (15, uuid15)):
        where = f"fdcanusb-272813EF/can/{can_id}"
        lines += [{"record": "entity", "path": where, "hardware_id": f"moteus:{uuid}", "identity": {"sw_version": firmware}},
                  {"record": "status", "path": where, "name": f"fdcanusb 272813EF CAN {can_id}: servo", "level": "ok",
                   "message": "stopped, no fault, 20/20 replies", "values": [{"key": "mode", "value": "stopped (0)"},
                                                                             {"key": "fault", "value": fault}],
                   "measurements": [{"key": "voltage", "value": 24.3}, {"key": "reply_loss", "value": 0.0}, {"key": "queries", "value": 20}]},
                  {"record": "status", "path": where, "name": f"fdcanusb 272813EF CAN {can_id}: id", "level": "ok",
                   "message": f"one board answers CAN {can_id}"}]
    return "\n".join(json.dumps(line) for line in lines) + "\n"


def test_the_rack_reads_identity_health_and_the_slots_from_the_stock_diagnostics(tmp_path, monkeypatch):
    calls = []

    def fake_run(command, **kwargs):
        calls.append(command)
        return SimpleNamespace(stdout=fake_run.text, stderr="", returncode=0)

    fake_run.text = _diagnose_lines()
    monkeypatch.setattr(PA.subprocess, "run", fake_run)
    rack = PA.driver("one-dof-test-rack", "rack", evidence_dir=tmp_path / "evidence")
    assert rack.run_gate("shoulder_pendulum.servo.S1")["status"] == "pass"
    assert rack.run_gate("wrist_pendulum.servo.S5")["status"] == "pass"
    assert rack.run_gate("R1")["status"] == "pass"
    assert all("--device" in c and "272813EF" in c and "diagnose" in c for c in calls)  # the gated, read-only diagnose; nothing else
    assert list((tmp_path / "evidence").glob("*diagnose-identity.jsonl"))
    fake_run.text = _diagnose_lines(uuid15="d28a8925-0000-0000-0000-000000000000", fault="33 (motor driver fault)", firmware="1.1.2")
    other = PA.driver("one-dof-test-rack", "rack", evidence_dir=tmp_path / "evidence2")
    assert other.run_gate("wrist_pendulum.servo.S1")["status"] == "fail" and other.run_gate("R1")["status"] == "fail"
    assert other.run_gate("wrist_pendulum.servo.S5")["status"] == "fail"
    fake_run.text = ""  # nobody answered: every read fails closed
    silent = PA.driver("pendulum_can11", "rack", evidence_dir=tmp_path / "evidence3")
    assert silent.run_gate("servo.S1")["status"] == "fail" and silent.run_gate("servo.S5")["status"] == "fail"
    assert silent.run_gate("servo.S2")["status"] == "not_run"  # no record given to diff against


def test_a_rack_ladder_records_unmeasured_bringup_gates_as_not_run_never_fail(roots, monkeypatch):
    """`run --ladder` on the rack (2026-12-02, the dispatcher's bug): the tree's PreflightCheck cannot home a rack this driver never
    moves, and S3 read FAIL with nothing measured. Not measured is not_run: the servo is amber, never red."""
    def fake_run(command, **kwargs):
        if "config-check" in command:
            return SimpleNamespace(stdout="CAN 11 config: OK\n", stderr="", returncode=0)
        return SimpleNamespace(stdout=_diagnose_lines(), stderr="", returncode=0)

    monkeypatch.setattr(PA.subprocess, "run", fake_run)
    record = roots / "record.json"
    record.write_text("{}")
    servo, pendulum = run_ladder(("pendulum_can11", "pendulum"), robot=PA.driver("pendulum_can11", "rack", record=record,
                                                                              evidence_dir=roots / "evidence"))
    assert servo.gate("S3").status == "not_run" and "never moves" in servo.gate("S3").evidence["reason"]
    assert servo.verdict == "amber" and pendulum.verdict == "amber"
    assert not [g.id for r in (servo, pendulum) for g in r.gates if g.status == "fail"]


def test_identity_prefers_the_boards_uuid_over_its_serial_form(tmp_path, monkeypatch):
    """2026-12-03 00:17Z, CAN 15 after its reboot: the stock diagnose listed the board twice, as moteus:<uuid> and as moteus:sn:<serial>,
    and S1 read the serial form against the uuid of record: FAIL. The board's uuid, when it is reported at all, is its identity."""
    lines = _diagnose_lines().splitlines()
    extra = json.dumps({"record": "entity", "path": "fdcanusb-272813EF/can/15", "hardware_id": "moteus:sn:AE4AJjgwUAUgOTdX",
                        "identity": {"sw_version": "1.1.2"}})
    text = "\n".join(lines + [extra]) + "\n"
    monkeypatch.setattr(PA.subprocess, "run", lambda command, **kw: SimpleNamespace(stdout=text, stderr="", returncode=0))
    assert PA.driver("pendulum_can15", "rack", evidence_dir=tmp_path).run_gate("servo.S1")["status"] == "pass"


def test_a_busy_bus_is_not_measured_never_a_fail(tmp_path, monkeypatch):
    """2026-12-02, a rack DAT during another lane's session: the stock diagnose answered PortBusy for every board and S1 / S5 read FAIL.
    Another process holding the bus is "not checked" (as config-check's refusal already is): not_run, never a fail or a pass."""
    busy = "\n".join(json.dumps({"record": "status", "path": f"fdcanusb-272813EF/can/{can}", "name": f"fdcanusb 272813EF CAN {can}: servo",
                                  "level": "unknown", "code": "PortBusy", "message": "blocked: port held by 186014 python3"})
                      for can in (11, 15)) + "\n"
    monkeypatch.setattr(PA.subprocess, "run", lambda command, **kw: SimpleNamespace(stdout=busy, stderr="", returncode=2))
    rack = PA.driver("one-dof-test-rack", "rack", evidence_dir=tmp_path)
    for gate in ("wrist_pendulum.servo.S1", "wrist_pendulum.servo.S5", "R1"):
        out = rack.run_gate(gate)
        assert out["status"] == "not_run" and "busy" in out["evidence"]["reason"], (gate, out)


def test_a_read_only_rack_pass_saves_a_real_partial_result(roots, monkeypatch):
    def fake_run(command, **kwargs):
        if "config-check" in command:
            return SimpleNamespace(stdout="CAN 11 config: OK\n", stderr="", returncode=0)
        return SimpleNamespace(stdout=_diagnose_lines(), stderr="", returncode=0)

    monkeypatch.setattr(PA.subprocess, "run", fake_run)
    record = roots / "record.json"
    record.write_text("{}")
    rack = PA.driver("pendulum_can11", "rack", record=record, evidence_dir=roots / "evidence")
    result = run_acceptance_test(("pendulum_can11", "pendulum"), robot=rack, only=("S1", "S2", "S5", "P11"))
    assert result.mode == "real" and result.only == ("S1", "S2", "S5", "P11")
    assert {g.id: g.status for g in result.gates if g.id in ("servo.S1", "servo.S2", "servo.S5", "P11")} == {
        "servo.S1": "pass", "servo.S2": "pass", "servo.S5": "pass", "P11": "partial"}
    assert result.verdict == "amber" and (roots / "acceptance" / "pendulum_can11" / "latest.json").is_file()
    assert result.unit["serial"] == "moteus:e68d08fb" and not result.unit["station"].endswith("(twin)")


def test_rack_supply_is_shared_across_both_station_models():
    from sim2real.hardware import pendulum_can15
    assert PA.station("pendulum_can11").bus_supply_v == PA.station("pendulum_can15").bus_supply_v == 24.0
    assert pendulum_can15.BUS_V == 36.0  # CAN15's standalone release replays its original supply


def test_shared_gates_require_each_installed_unit_and_simultaneous_motion():
    st = PA.station("pendulum_can15")
    units = {slot: "moteus:" + uuid for slot, uuid in (
        ("shoulder_pendulum", "e68d08fb"), ("wrist_pendulum", "3d5b7053"), ("shoulder_free", "3beb3655"),
        ("shoulder_hardstop", "2c4971e7"), ("wrist_free", "c3414184"), ("wrist_hardstop", "32bb145a"))}
    ready = {slot: PA.answer([PA.measurement("homed", True)]) for slot in units}
    assert PA.judge_rack_ready(ready, expected_units=units, observed_units=units)["status"] == "pass"
    assert PA.judge_rack_ready({}, expected_units={}, observed_units={})["status"] == "fail"
    missing = dict(ready)
    del missing["wrist_free"]
    result = PA.judge_rack_ready(missing, expected_units=units, observed_units=units)
    assert result["status"] == "fail" and result["evidence"]["missing_slots"] == ["wrist_free"]
    wrong = {**units, "wrist_free": "moteus:abcdef12"}
    assert PA.judge_rack_ready(ready, expected_units=units, observed_units=wrong)["status"] == "fail"

    run = dict(t=[0., 1., 2.], q=[0., 0.1, 0.2], voltage=[24., 25., 25.], reason="complete", time_factor=1.0)
    def ladder(**changes):
        return [{**run, "time_factor": speed, **changes} for speed in PA.SPEEDS]
    traces = {slot: ladder() for slot in units}
    def grade(groups, observed=units):
        return PA.judge_shared_bus(st, groups, expected_units=units, observed_units=observed)
    assert grade(traces)["status"] == "pass"
    assert grade(traces, wrong)["status"] == "fail"
    assert grade({})["status"] == "fail"
    for changes in (dict(reason="stalled"), dict(t=[2., 3., 4.]), dict(q=[1., 1., 1.]), dict(voltage=[24., 49., 24.]),
                    dict(voltage=[]), dict(time_factor=0.25)):
        assert grade({**traces, "wrist_free": ladder(**changes)})["status"] == "fail"
    missing = grade({**traces, "wrist_free": []})
    assert missing["status"] == "fail" and missing["evidence"]["missing_slots"] == ["wrist_free"]
    for subset in (ladder()[:-1], ladder(time_factor=0.1), ladder(time_factor=None), [ladder()[0]] * 6):
        assert grade({slot: subset for slot in units})["status"] == "fail"

    # The independent common-bus instrument and every encoder share the same clock.
    motion = {slot: [{k: v for k, v in rung.items() if k != "voltage"} for rung in group] for slot, group in traces.items()}
    motion_only = grade(motion)
    assert motion_only["status"] == "fail"
    assert all(m["outcome"] == "pass" for m in motion_only["measurements"] if "moving together" in m["name"])
    def common(times, **changes):
        bus = [dict(t=times, voltage=[24., 25., 24.], reason="complete", time_factor=speed) | changes for speed in PA.SPEEDS]
        return PA.judge_shared_bus(st, motion, expected_units=units, observed_units=units, shared_runs=bus)
    assert common([0, 1, 2])["status"] == "pass"
    assert common([3, 4, 5])["status"] == "fail"
    assert common([0.5, 1, 1.5])["status"] == "fail"
    assert common([0, 1, 2], time_factor=0.1)["status"] == "fail"


# ---- CAN 15's P5 (2026-12-11, Pendulum M1: the ladder session S3's PreflightCheck reads as warm-up evidence)
DEV_LADDER_CAN15 = Path("/archive/datasets/bam_rig/rack_2026-12-02/can15/round10/plans_v1/dev.json")


def test_can15_p5_plan_is_the_ladder_of_record_one_repeat_per_rung():
    plan = PA.P5_PLAN_CAN15
    assert plan["realtime_loop"] == 1 and plan["escalate"] is True and plan["cameras"] == []
    rungs = [s for s in plan["steps"] if s["kind"] == "waypoints" and not s["label"].startswith("rest-return")]
    assert [PA.p5_fraction(s) for s in rungs] == [0.1, 0.2, 0.4, 0.6, 0.8, 0.9, 1.0]
    assert all(f" f{PA.p5_fraction(s):g} " in s["label"] for s in rungs)  # rack_session's night rule reads the fraction in the label
    assert all(s["can_id"] == 15 and s["cap_nm"] <= PA.station("pendulum_can15").cap_nm for s in plan["steps"] if s["kind"] != "pause")
    assert plan["steps"][-1]["label"] == "rest-return can15"
    if DEV_LADDER_CAN15.exists():  # each rung is the 12-02 dev ladder's (round 10, the P5 of record) first repeat, field for field
        dev = [s for s in json.loads(DEV_LADDER_CAN15.read_text())["steps"] if s["kind"] == "waypoints"]
        first = [s for s in dev if "repeat 1/5" in s["label"]] + [dev[-1]]
        drop = ("label",)
        assert [{k: v for k, v in s.items() if k not in drop} for s in first] == \
               [{k: v for k, v in s.items() if k not in drop} for s in plan["steps"] if s["kind"] == "waypoints"]
    from sim2real.hardware import pendulum_can15 as can15

    tape = {k: can15.TAPE_1X[k] for k in ("origin_rad", "amplitude_rad", "dwell_s")}
    assert PA.P5_TAPE_CAN15 == {**tape, "cap_nm": can15.CAP_NM} and PA.P5_CONTROLLER_CAN15 == can15.CONTROLLER
    path = Path(PA.P5_PLAN_CAN15_PATH)
    if path.exists():
        assert json.loads(path.read_text()) == plan


def test_can15_p5_real_command_runs_the_whole_ladder_on_the_rack_supply_tree():
    command = PA.ready_to_run(PA.station("pendulum_can15"))["P5"]
    assert "--station can15" in command and PA.P5_PLAN_CAN15_PATH in command and "--out <dir>" in command
    assert "--speed-fraction 0.1" not in command  # the ladder's own fractions, up to 1.0x (daytime: rack_session's night rule)
    assert PA.LAUNCHER_TREES[15] in command
    # the launcher tree's runner takes the rack's own 24 V supply (20-28 V), not the 36 V window of the trees before 12-02
    session = Path(PA.LAUNCHER_TREES[15]) / "src/dev/bam_rack_twin/bam_rack_twin/hardware/rack_session.py"
    if session.exists():
        assert "VOLT_RANGE = (20.0, 28.0)" in session.read_text()


@pytest.mark.parametrize("fault, status", [((), "pass"), (("P5",), "fail")])
def test_can15_p5_plan_on_the_twin_through_the_rack_judge(tmp_path, fault, status):
    """Sim first: the P5 plan's rungs played on the CAN 15 twin, written in the rack runner's session layout, judged by the rack's P5
    (every rung complete, peak bus under the board's ceiling). The twin's P5 fault (a rung that did not complete) turns it red."""
    st = PA.station("pendulum_can15")
    folder = PA.twin_p5_session(st, tmp_path / "p5", faults=fault)
    runs = PA.RackSource([st], sessions={"P5": folder}).session("P5", st)
    assert len(runs) == 7 and all(r["started_utc"] for r in runs)
    assert PA.driver("pendulum_can15", "rack", sessions={"P5": folder}).run_gate("P5")["status"] == status


# WHY (2026-12-11, the coordinator): ready_to_run(CAN 15)['S3'] pinned JUDGE_ENV to the git archive of 58968c6, the judge with the
# known false positives, so the production command would score with it. The rack's judge is a FROZEN copy (git archive) of a commit
# carrying the corrected judge: immutable while the rack runs, and independent of the diverged main checkout's editable install.
JUDGE_FUNCTIONS = ("camera_fit", "capture_serials", "trace_rows", "camera_track_identity", "_with_identity", "judge_camera_sign",
                   "judge_camera_zero", "_camera_of_record", "_is_serial")


def test_the_s3_judge_command_imports_a_frozen_copy_of_this_judge():
    import ast
    import inspect
    import re
    command = PA.ready_to_run(PA.station("pendulum_can15"))["S3"]
    assert PA.JUDGE_ENV in command and "sim2real_58968c6" not in command
    found = re.search(r"PYTHONPATH=(\S+?/sim2real_([0-9a-f]{7,40})/src)(?::|\s)", PA.JUDGE_ENV)
    assert found, PA.JUDGE_ENV
    frozen = Path(found.group(1)) / "sim2real" / "hardware" / "pendulum_acceptance.py"
    if not frozen.exists():
        pytest.skip(f"the frozen judge {frozen} is not on this machine")
    tree = ast.parse(frozen.read_text())
    theirs = {node.name: ast.get_source_segment(frozen.read_text(), node) for node in tree.body if isinstance(node, ast.FunctionDef)}
    for name in JUDGE_FUNCTIONS:
        assert theirs.get(name) == inspect.getsource(getattr(PA, name)).rstrip(), f"{name} differs in {frozen}"


# WHY (2026-12-11, CAN 15 S3): Lane D's camera_track.py read tag 2 from one edge of default corners (fit residual 1.22 deg on the
# archived capture, judge limit 0.5) and unwrapped across play gaps (301.75 deg). The fix lives in sim2real tools/camera_track.py; the
# rack's track step runs a FROZEN copy of it (same reason as the judge's pin: immutable while the rack runs), never Lane D's archive.
def test_the_can15_s3_track_step_runs_a_frozen_copy_of_tools_camera_track():
    import re
    command = PA.ready_to_run(PA.station("pendulum_can15"))["S3"]
    assert f"{PA.LANE_D}/camera_track.py" not in command
    found = re.search(r"\s(\S+/camera_track_([0-9a-f]{7,40})/camera_track\.py) <dir> <track\.json> --serial 218622274411 --can-id 15 --tag 2",
                      command)
    assert found, command
    frozen = Path(found.group(1))
    if not frozen.exists():
        pytest.skip(f"the frozen track script {frozen} is not on this machine")
    source = Path(__file__).resolve().parents[1] / "tools" / "camera_track.py"
    assert frozen.read_bytes() == source.read_bytes(), f"{frozen} differs from {source}"


# ---- the rack's four servo stations (rack-s3-r2, 2026-12-11) ----------------------------------------------------------------
# WHY: the 2026-12-12T05:04Z rack twin receipt scored shoulder_free / shoulder_hardstop / wrist_free / wrist_hardstop S1-S4 on CAN 11's
# twin (PendulumAcceptance._route fell back to the first station for a slot it has no station for): wrist_free.S1 "passed" with CAN
# 11's uuid e68d08fb, and the three S3 "fails" were CAN 11 re-stepped to where it already stood (~0 rad of motion). Those four slots
# joined the rack roster in deployment-db 367d150 (2026-12-11); sim2real has no twin of them.
_SERVO_SLOTS = ("shoulder_free", "shoulder_hardstop", "wrist_free", "wrist_hardstop")
NO_MECHANICAL_TWIN = "no fitted mechanical twin of this station"
BOARD_TWIN_PENDING = "awaiting board twin (driver_moteus RackTwinAcceptance)"


@pytest.mark.parametrize("backend", ["twin", "rack"])
@pytest.mark.parametrize("slot", _SERVO_SLOTS)
def test_a_rack_slot_without_a_station_reads_not_run_never_another_stations_answer(slot, backend, monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot = PA.driver("one-dof-test-rack", backend)
    for gate in ("S1", "S2", "S3", "S4", "S5", "S6"):
        out = robot.run_gate(f"{slot}.{gate}")
        assert out["status"] == "not_run", (slot, gate, out)
        # WHY two wordings (the coordinator's contract with Codex and bam_roadmap 15f9be8, 2026-12-11): the board gates await
        # driver_moteus' board twin; the mechanical gates have no fitted twin. "no twin of this station" voids a station's older
        # twin results in the roadmap scorer, so it is never written
        want = BOARD_TWIN_PENDING if gate in ("S1", "S2", "S5") else NO_MECHANICAL_TWIN
        assert slot in out["evidence"]["reason"] and want in out["evidence"]["reason"], (gate, out["evidence"]["reason"])
        assert "e68d08fb" not in json.dumps(out) and "3d5b7053" not in json.dumps(out)


def test_the_rack_twin_r2_reads_stations_without_a_twin_not_run_and_never_passes(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    nominal = PA.driver("one-dof-test-rack", "twin").run_gate("R2")
    slots = nominal["evidence"]["slots"]
    assert set(slots) == {"shoulder_pendulum", "wrist_pendulum", *_SERVO_SLOTS}  # no station dropped from the gate
    for slot in ("shoulder_pendulum", "wrist_pendulum"):
        assert slots[slot]["status"] == "pass" and slots[slot]["has_evidence"]
    for slot in _SERVO_SLOTS:
        assert slots[slot]["status"] == "not_run" and NO_MECHANICAL_TWIN in slots[slot]["reason"]
        outcomes = [m["outcome"] for m in nominal["measurements"] if m["name"].startswith(f"{slot}:")]
        assert outcomes and set(outcomes) == {"not_run"}
    assert nominal["status"] == "partial"  # four stations unmeasured: never a pass
    assert PA.driver("one-dof-test-rack", "twin", faults=["R2"]).run_gate("R2")["status"] == "fail"  # one station left unhomed


def test_the_rack_r2_still_fails_closed_on_missing_real_evidence():
    """On the real rack a missing station is unmeasured evidence of a real install: fail closed (b033ba1), not not_run."""
    units = {"a": "moteus:e68d08fb", "b": "moteus:3d5b7053"}
    ready = {"a": PA.answer([PA.measurement("homed", True)])}
    assert PA.judge_rack_ready(ready, expected_units=units, observed_units=units)["status"] == "fail"
    out = PA.judge_rack_ready(ready, expected_units=units, observed_units=units, without_twin={"b": "no twin of b"})
    assert out["status"] == "partial" and out["evidence"]["slots"]["b"]["status"] == "not_run"


# ---- S3's judge: the observed sign in the evidence; too little motion is not_run, never a pass ----------------------------------
def test_s3_reports_what_it_observed_and_judges_the_sign():
    good = PA.judge_sign(0.30, 0.30, 1)
    assert good["status"] == "pass"
    assert good["evidence"]["encoder_step_rad"] == 0.3 and good["evidence"]["camera_step_rad"] == 0.3
    assert good["evidence"]["observed_sign"] == 1 and good["evidence"]["description_sign"] == 1


def test_s3_a_real_sign_flip_with_enough_motion_stays_red():
    flipped = PA.judge_sign(-0.30, 0.30, 1)
    assert flipped["status"] == "fail" and flipped["evidence"]["observed_sign"] == -1


@pytest.mark.parametrize("encoder, camera", [(-0.000193, -0.000224), (-1.4e-05, -4.5e-05), (-4.5e-05, -9e-06), (0.0, 0.0)])
def test_s3_too_little_motion_to_resolve_reads_not_run(encoder, camera):
    out = PA.judge_sign(encoder, camera, 1)
    assert out["status"] == "not_run" and "insufficient motion" in out["evidence"]["reason"]
    assert out["evidence"]["camera_step_rad"] == round(camera, 6)


def test_s3_an_encoder_that_does_not_follow_a_moving_link_fails():
    assert PA.judge_sign(0.0, 0.30, 1)["status"] == "fail"  # a dead encoder: math.copysign(1, 0.0) == +1 once passed this
    assert PA.judge_sign(1e-5, 0.30, 1)["status"] == "fail"


@pytest.mark.parametrize("deployment", ["pendulum_can11", "pendulum_can15"])
def test_each_pendulum_twin_s3_observes_its_physical_sign_and_a_flip_turns_it_red(deployment):
    nominal = PA.driver(deployment, "twin").run_gate("S3")
    assert nominal["status"] == "pass" and nominal["evidence"]["observed_sign"] == 1
    assert abs(nominal["evidence"]["camera_step_rad"]) > 0.1
    flipped = PA.driver(deployment, "twin", faults=["S3"]).run_gate("S3")
    assert flipped["status"] == "fail" and flipped["evidence"]["observed_sign"] == -1


# ---- R3 on the twin: the same four slots without a twin (rack-s3-r2 step 2, 2026-12-11) ------------------------------------------
def test_the_rack_twin_r3_reads_stations_without_a_twin_not_run_and_its_fault_stays_red(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    nominal = PA.driver("one-dof-test-rack", "twin").run_gate("R3")
    slots = nominal["evidence"]["slots"]
    assert set(slots) == {"shoulder_pendulum", "wrist_pendulum", *_SERVO_SLOTS}  # no station dropped from the gate
    for slot in _SERVO_SLOTS:
        assert NO_MECHANICAL_TWIN in slots[slot]["reason"]
        outcomes = [m["outcome"] for m in nominal["measurements"] if m["name"].startswith(f"{slot}:")]
        assert outcomes and set(outcomes) == {"not_run"}
    for slot in ("shoulder_pendulum", "wrist_pendulum"):
        assert {m["outcome"] for m in nominal["measurements"] if m["name"].startswith(f"{slot}:")} == {"pass"}
    shared = [m for m in nominal["measurements"] if "x: " in m["name"]]
    assert shared and all(m["outcome"] == "not_run" and m["value"] is True for m in shared)  # the twinned pair did move together
    assert nominal["status"] == "partial"  # never a pass while four installed stations are unmeasured
    assert PA.driver("one-dof-test-rack", "twin", faults=["R3"]).run_gate("R3")["status"] == "fail"


def test_r3_twinned_stations_that_do_not_move_together_still_fail_with_slots_without_a_twin():
    st = PA.station("pendulum_can15")
    units = {"a": "moteus:e68d08fb", "b": "moteus:3d5b7053", "c": "moteus:3beb3655"}
    run = dict(t=[0., 1., 2.], q=[0., 0.1, 0.2], voltage=[24., 25., 25.], reason="complete")
    still = dict(run, q=[0., 0., 0.])
    traces = {"a": [{**run, "time_factor": s} for s in PA.SPEEDS], "b": [{**still, "time_factor": s} for s in PA.SPEEDS]}
    out = PA.judge_shared_bus(st, traces, expected_units=units, observed_units=units, without_twin={"c": "no twin of c"})
    assert out["status"] == "fail"
    assert all(m["outcome"] == "fail" for m in out["measurements"] if "moving together" in m["name"])


def test_the_real_rack_r3_still_fails_closed_on_a_missing_station():
    st = PA.station("pendulum_can15")
    units = {"a": "moteus:e68d08fb", "b": "moteus:3d5b7053"}
    run = dict(t=[0., 1., 2.], q=[0., 0.1, 0.2], voltage=[24., 25., 25.], reason="complete")
    traces = {"a": [{**run, "time_factor": s} for s in PA.SPEEDS], "b": []}
    assert PA.judge_shared_bus(st, traces, expected_units=units, observed_units=units)["status"] == "fail"


def test_no_rack_twin_receipt_says_no_twin_of_this_station(monkeypatch):
    """bam_roadmap 15f9be8 voids every older twin result of a station whose newer receipt says "no twin of this station"."""
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot = PA.driver("one-dof-test-rack", "twin")
    result = run_acceptance_test(("one-dof-test-rack", "pendulum_rack"), robot=robot, save=False)
    text = json.dumps([[g.id, g.status, g.evidence, list(g.measurements)] for g in result.gates])
    assert "no twin of this station" not in text
    assert BOARD_TWIN_PENDING in text  # the tree stops at identity, so the mechanical gates there read "an earlier stage ..."
    direct = json.dumps([robot.run_gate(g) for g in ("R2", "R3", *(f"{s}.{x}" for s in _SERVO_SLOTS for x in PA.FAULTS if x[0] == "S"))])
    assert "no twin of this station" not in direct and NO_MECHANICAL_TWIN in direct and BOARD_TWIN_PENDING in direct


# ---- part 2 wiring: the four slots' S1 / S2 from driver_moteus' board twin, only when pinned (2026-12-11) --------------------------
# The roster of record (deployment-db 367d150, links.py slots + installs.jsonl): CAN 12 shoulder_free 3beb3655, CAN 13
# shoulder_hardstop 2c4971e7, CAN 14 wrist_free c3414184, CAN 1 wrist_hardstop 32bb145a.
ROSTER = {"shoulder_free": "3beb3655", "shoulder_hardstop": "2c4971e7", "wrist_free": "c3414184", "wrist_hardstop": "32bb145a"}


class StubBoardTwin:
    """Stands in for driver_moteus.installed_rack.InstalledRackElectronics: run_gate("<slot>.<gate>") -> {status, measurements, evidence}."""

    def __init__(self, answers):
        self.answers, self.asked = answers, []

    def run_gate(self, gate_id):
        self.asked.append(gate_id)
        return self.answers(gate_id)


def _board(status, uuid=None, measurements=None):
    def answers(gate_id):
        slot = gate_id.split(".")[0]
        if status == "not_run":
            return {"status": "not_run", "evidence": {"reason": f"{slot}: no record row"}}
        m = measurements if measurements is not None else [PA.measurement("board uuid == record", True)]
        return {"status": status, "measurements": m,
                "evidence": {} if uuid is False else {"record_uuid": uuid or ROSTER[slot]}}
    return answers


def _rack_with(answers):
    stub = StubBoardTwin(answers)
    return PA.driver("one-dof-test-rack", "twin", board_twin=stub), stub


def test_the_roster_of_record_matches_deployment_db(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    assert {slot: unit.removeprefix("moteus:") for slot, unit in PA.installed_rack_units().items() if slot in ROSTER} == ROSTER


def test_without_a_pin_s1_s2_stay_awaiting_the_board_twin(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    assert PA.BOARD_TWIN_PIN is None  # lands unpinned: the coordinator sends the final driver_moteus SHA
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in ROSTER:
        for gate in ("S1", "S2"):
            out = robot.run_gate(f"{slot}.{gate}")
            assert out["status"] == "not_run" and BOARD_TWIN_PENDING in out["evidence"]["reason"]


@pytest.mark.parametrize("status", ["pass", "partial", "fail"])
def test_a_pinned_board_twin_answers_s1_only_with_its_status_unchanged_when_the_uuid_is_the_rosters(status, monkeypatch):
    # changed after it first ran (2026-12-11, the coordinator): delegate S1 only; S2 stays "awaiting board twin" until he says
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot, stub = _rack_with(_board(status))
    for slot in ROSTER:
        out = robot.run_gate(f"{slot}.S1")
        assert out["status"] == status, (slot, out)
        assert out["evidence"]["roster_unit"] == f"moteus:{ROSTER[slot]}"
        s2 = robot.run_gate(f"{slot}.S2")
        assert s2["status"] == "not_run" and BOARD_TWIN_PENDING in s2["evidence"]["reason"]
    assert sorted(stub.asked) == sorted(f"{s}.S1" for s in ROSTER)


def test_a_board_twin_uuid_that_is_not_the_rosters_fails(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot, _ = _rack_with(_board("pass", uuid="e68d08fb"))  # CAN 11's board answering in shoulder_free's slot
    for slot in ROSTER:
        assert robot.run_gate(f"{slot}.S1")["status"] == "fail"


@pytest.mark.parametrize("status", ["pass", "partial"])
def test_a_board_twin_answer_without_a_uuid_never_passes(status, monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot, _ = _rack_with(_board(status, uuid=False))
    assert robot.run_gate("wrist_free.S1")["status"] == "fail"  # S1: the only delegated gate since the S1-only ruling


def test_the_board_twins_not_run_passes_through_and_other_gates_never_ask_it(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot, stub = _rack_with(_board("not_run"))
    out = robot.run_gate("wrist_hardstop.S1")
    assert out["status"] == "not_run" and "no record row" in out["evidence"]["reason"]
    for gate in ("S3", "S4", "S5", "S6"):
        assert robot.run_gate(f"wrist_hardstop.{gate}")["status"] == "not_run"
    assert PA.BOARD_TWIN_PENDING in robot.run_gate("wrist_hardstop.S5")["evidence"]["reason"]
    assert stub.asked == ["wrist_hardstop.S1"]
    assert robot.run_gate("shoulder_pendulum.servo.S1")["status"] == "pass"  # a twinned station never asks the board twin


def test_the_board_twin_is_never_asked_on_the_real_rack(monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    with pytest.raises(ValueError):
        PA.driver("one-dof-test-rack", "rack", board_twin=StubBoardTwin(_board("pass")))


# ---- the pin from config (env SIM2REAL_BOARD_TWIN), S1 only, provisional, faults on that station only ---------------------------
def _pin_env(monkeypatch, sha="4fd9b784dd5aa2c0a053ec947340cbc0ebf2780a", **extra):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    monkeypatch.setenv("SIM2REAL_BOARD_TWIN", json.dumps({"driver_moteus_sha": sha, "record": "/r/record.json",
                                                         "installs": "/r/installs.jsonl", "provisional": "pin 4fd9b784 local-only",
                                                         **extra}))
    made = []

    def factory(pin, faults):
        made.append((pin, tuple(faults)))
        board_faults = set(faults)
        def answers(gate_id):
            if gate_id in board_faults:  # Codex's address fault: the board answers on another CAN id
                return {"status": "fail", "measurements": [PA.measurement("answered_on_can_id", None)],
                        "evidence": {"record_uuid": ROSTER[gate_id.split(".")[0]]}}
            return _board("pass")(gate_id)
        return StubBoardTwin(answers)
    monkeypatch.setattr(PA, "board_twin_from_pin", factory)
    monkeypatch.setattr(PA, "installed_driver_moteus_sha", lambda: "4fd9b784dd5aa2c0a053ec947340cbc0ebf2780a")
    return made


def test_the_pin_comes_from_config_delegates_s1_only_and_marks_it_provisional(monkeypatch):
    _pin_env(monkeypatch)
    assert PA.BOARD_TWIN_PIN is None  # never a default in code
    robot = PA.driver("one-dof-test-rack", "twin")
    for slot in ROSTER:
        out = robot.run_gate(f"{slot}.S1")
        assert out["status"] == "pass" and out["evidence"]["provisional"] == "pin 4fd9b784 local-only"
        assert out["evidence"]["driver_moteus"] == "4fd9b784dd5aa2c0a053ec947340cbc0ebf2780a"
        assert BOARD_TWIN_PENDING in robot.run_gate(f"{slot}.S2")["evidence"]["reason"]
        for gate in ("S3", "S4", "S6"):
            assert NO_MECHANICAL_TWIN in robot.run_gate(f"{slot}.{gate}")["evidence"]["reason"]


@pytest.mark.parametrize("faulted", list(ROSTER))
@pytest.mark.parametrize("kind", ["uuid_mismatch", "address"])
def test_each_stations_s1_fault_turns_only_that_station_red(faulted, kind, monkeypatch):
    made = _pin_env(monkeypatch)
    fault = f"{faulted}.S1" + (".uuid_mismatch" if kind == "uuid_mismatch" else "")
    robot = PA.driver("one-dof-test-rack", "twin", faults=[fault])
    statuses = {slot: robot.run_gate(f"{slot}.S1")["status"] for slot in ROSTER}
    assert statuses == {slot: "fail" if slot == faulted else "pass" for slot in ROSTER}
    # the address fault is the board twin's own; the uuid mismatch is this driver's and never reaches it
    assert made[-1][1] == ((fault,) if kind == "address" else ())


def test_a_board_twin_at_another_commit_than_the_pin_is_not_run(monkeypatch):
    _pin_env(monkeypatch)
    monkeypatch.setattr(PA, "installed_driver_moteus_sha", lambda: "503e6eb000000000000000000000000000000000")
    out = PA.driver("one-dof-test-rack", "twin").run_gate("wrist_free.S1")
    assert out["status"] == "not_run" and "503e6eb" in out["evidence"]["reason"] and "4fd9b784" in out["evidence"]["reason"]


class MoteusDependencyError(ImportError):
    """Stands in for driver_moteus.hardware.MoteusDependencyError (an ImportError) without importing driver_moteus."""


@pytest.mark.parametrize("error", [ImportError("No module named 'moteus'"),
                                   MoteusDependencyError("The real backend needs the optional `moteus` package; install `driver-moteus`."),
                                   RuntimeError("renode exited before the board answered")])
def test_a_board_twin_that_raises_reads_not_run_harness_never_fail_or_pass(error, monkeypatch):
    """06:06:04Z pinned run: the board twin raised MoteusDependencyError and the tree recorded S1 fail on all four boards. A board
    twin that cannot run says nothing about the board: not_run "harness: <ExceptionType: message>", never fail, never pass.
    Changed after it first ran: the coordinator's wording ("harness: ...") and the MoteusDependencyError / RuntimeError cases."""
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)

    def answers(gate_id):
        raise error
    robot, _ = _rack_with(answers)
    for slot in ROSTER:
        out = robot.run_gate(f"{slot}.S1")
        assert out["status"] == "not_run"
        assert out["evidence"]["reason"] == f"harness: {type(error).__name__}: {error}"


def test_the_rack_twin_runner_never_resolves_or_opens_a_device_path(monkeypatch):
    """Tonight is no-motion and no device opens: a full rack twin run with a board twin attached must never open, stat or list
    anything under /dev (os.open / io.open / os.stat / os.listdir / serial.Serial patched to fail the test)."""
    import builtins
    import io

    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    touched = []

    def guard(real):
        def wrapped(path, *args, **kwargs):
            if str(getattr(path, "__fspath__", lambda: path)()).startswith("/dev"):
                touched.append(str(path))
                raise AssertionError(f"touched a device path: {path}")
            return real(path, *args, **kwargs)
        return wrapped
    for owner, name in ((os, "open"), (os, "stat"), (os, "listdir"), (builtins, "open"), (io, "open")):
        monkeypatch.setattr(owner, name, guard(getattr(owner, name)))
    try:
        import serial  # noqa: PLC0415
        monkeypatch.setattr(serial, "Serial", lambda *a, **k: touched.append(f"serial.Serial{a}") or (_ for _ in ()).throw(
            AssertionError("serial.Serial opened")))
    except ImportError:
        pass
    robot, _ = _rack_with(_board("pass"))
    run_acceptance_test(("one-dof-test-rack", "pendulum_rack"), robot=robot, save=False)
    assert touched == []


def test_importing_and_running_the_rack_twin_never_resolves_a_device_path(tmp_path):
    """06:11Z pinned run: the harness saw /dev/serial/by-id statted. sim2real.hardware.pendulum and pendulum_can15 resolved their
    adapter's by-id path at import (DEVICE / ROBOT_CONFIG), and the twin plant took that config. A fresh interpreter guards every
    path call from before the first sim2real import; a whole rack twin run (stub board twin) must touch nothing under /dev."""
    import subprocess
    import sys

    script = tmp_path / "guard.py"
    script.write_text(f'''
import os, sys
touched = []
def guard(real):
    def wrapped(path, *args, **kwargs):
        try:
            text = os.fsdecode(os.fspath(path))
        except TypeError:
            text = ""
        if text.startswith("/dev") and not text.startswith(("/dev/null", "/dev/urandom", "/dev/shm", "/dev/fd")):
            touched.append(text)
        return real(path, *args, **kwargs)
    return wrapped
for name in ("open", "stat", "lstat", "listdir", "scandir"):
    setattr(os, name, guard(getattr(os, name)))
import json
sys.path.insert(0, {str(Path(__file__).parent)!r})
from robot_skills.tasks.acceptance import run_acceptance_test
from sim2real.hardware import pendulum_acceptance as PA
from test_pendulum_acceptance import StubBoardTwin, _board
robot = PA.driver("one-dof-test-rack", "twin", board_twin=StubBoardTwin(_board("pass")))
run_acceptance_test(("one-dof-test-rack", "pendulum_rack"), robot=robot, save=False)
print("TOUCHED", json.dumps(sorted(set(touched))))
''')
    env = {**os.environ, "ROBOT_ACCEPTANCE": str(tmp_path / "acceptance"), "ROBOT_BT_STATE_TWIN": str(tmp_path / "bt")}
    env.pop("DEPLOYMENT_INSTALLS", None)
    out = subprocess.run([sys.executable, str(script)], capture_output=True, text=True, env=env, timeout=600)
    line = next((l for l in out.stdout.splitlines() if l.startswith("TOUCHED ")), None)
    assert line is not None, out.stderr[-2000:]
    assert json.loads(line.removeprefix("TOUCHED ")) == []


# driver_moteus 337e5851's timeout grading (the coordinator, 2026-12-11): S1 whose uuid answered then timed out is partial (the
# unread identity rows not_run); S2 whose config read timed out is not_run (all 16 rows). The writer carries both unchanged.
@pytest.mark.parametrize("slot", list(ROSTER))
def test_the_board_twins_timeout_partial_and_not_run_are_carried_unchanged(slot, monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)

    def answers(gate_id):
        s, _, gate = gate_id.partition(".")
        if gate == "S1":
            return {"status": "partial", "evidence": {"record_uuid": ROSTER[s], "reason": "timeout after the uuid answered"},
                    "measurements": [PA.measurement("board_uuid_vs_record", True),
                                     PA.measurement("firmware_of_record", None, outcome="not_run")]}
        return {"status": "not_run", "evidence": {"record_uuid": ROSTER[s], "reason": "config read timed out"},
                "measurements": [PA.measurement(f"key{i}", None, outcome="not_run") for i in range(16)]}
    stub = StubBoardTwin(answers)
    robot = PA.driver("one-dof-test-rack", "twin", board_twin=stub)
    robot.board_twin_gates = frozenset({"S1", "S2"})
    s1, s2 = robot.run_gate(f"{slot}.S1"), robot.run_gate(f"{slot}.S2")
    assert s1["status"] == "partial" and s1["evidence"]["reason"] == "timeout after the uuid answered"
    assert s2["status"] == "not_run" and s2["evidence"]["reason"] == "config read timed out"
    assert len(s2["measurements"]) == 16 and {m["outcome"] for m in s2["measurements"]} == {"not_run"}


# driver_moteus 3cb60ef (rack-stray-reply, 2026-12-12): a stray reply on a free CAN id is charged to the station whose uuid it
# carries (`misaddressed_onto_free_can_<id>`), the bus keeps `bus_unidentified_replies_on_free_can_<id>`; the old
# `replies_to_free_can_<id>` rows are gone. The writer carries the new rows and the charge unchanged, and an address fault on one
# slot turns only that slot red.
def _stray(misaddressed):
    def answers(gate_id):
        slot = gate_id.split(".")[0]
        replies = [{"id": 16, "uuid": f"{ROSTER[misaddressed]}-full", "charged_to": misaddressed}]
        mine = slot == misaddressed
        rows = [PA.measurement("answered_on_can_id", not mine),
                PA.measurement("misaddressed_onto_free_can_16", 1 if mine else 0, high=0),
                PA.measurement("bus_unidentified_replies_on_free_can_16", 0, high=0)]
        return {"status": "fail" if mine else "pass", "measurements": rows,
                "evidence": {"record_uuid": ROSTER[slot], "free_can_replies": replies, "stray_reply_ids": None if mine else [16]}}
    return answers


@pytest.mark.parametrize("misaddressed", list(ROSTER))
def test_the_stray_reply_rows_are_carried_and_charge_only_the_misaddressed_slot(misaddressed, monkeypatch):
    monkeypatch.delenv("DEPLOYMENT_INSTALLS", raising=False)
    robot, _ = _rack_with(_stray(misaddressed))
    for slot in ROSTER:
        out = robot.run_gate(f"{slot}.S1")
        names = [m["name"] for m in out["measurements"]]
        assert "misaddressed_onto_free_can_16" in names and "bus_unidentified_replies_on_free_can_16" in names
        assert not any(n.startswith("replies_to_free_can_") for n in names)
        assert out["evidence"]["free_can_replies"] == [{"id": 16, "uuid": f"{ROSTER[misaddressed]}-full", "charged_to": misaddressed}]
        assert out["status"] == ("fail" if slot == misaddressed else "pass"), (slot, out)
