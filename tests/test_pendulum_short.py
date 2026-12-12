"""The pendulum's short acceptance suite (sim2real.hardware.pendulum_short): one command, twin first, then the rack.

What it must prove (Zach, 2026-12-09: "close the pendulum by Friday Dec 11"; his rules "prove in sim before hardware" and "a gate's
first test is every input missing must not pass"):
- on the twin, the nine short gates (S1 S2 P1 S3 S4 S5 P4 P5 S9) run end to end through the stock acceptance tree and come back green;
- each short gate's injected twin fault turns that gate red (asked directly: mutation score 100 %, printed) and the suite red;
- the suite is never green on a missing gate, a not_run or an empty rack; S5 on the rack reads the sessions' fault channels too;
- the real plans are slow first (the ladder starts at 0.1x) and S9's spans 30 min; the rack refuses to move while HOLD_RACK is set.

Same PYTHONPATH as tests/test_pendulum_acceptance.py:
    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/bam_ws/src/core/robot_skills/src:/home/bam/bam_ws/src/core/robot_behaviour_tree/src:/home/bam/bam_ws/src/core/robot_diagnostics/src:/home/bam/robot_metrics/src .venv/bin/python -m pytest tests/test_pendulum_short.py
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("robot_skills.tasks.acceptance", reason="the DAT runner (robot_skills) beside sim2real")
pytest.importorskip("robot_bt", reason="robot_bt ticks the acceptance tree and PreflightCheck")
pytest.importorskip("robot_diagnostics.stock.health", reason="the stock fault and boot checks (robot_diagnostics)")

from sim2real.hardware import pendulum_acceptance as PA  # noqa: E402
from sim2real.hardware import pendulum_short as PS  # noqa: E402


@pytest.fixture(autouse=True)
def roots(tmp_path, monkeypatch):
    import robot_bt.session as session

    monkeypatch.setenv("ROBOT_ACCEPTANCE", str(tmp_path / "acceptance"))
    monkeypatch.setenv("DEPLOYMENT_INSTALLS", str(tmp_path / "installs.jsonl"))
    monkeypatch.setattr(session, "STATE_ROOT", tmp_path / "bt")
    return tmp_path


def test_the_short_suite_is_the_nine_gates_and_the_full_dat_keeps_all_twenty():
    from robot_skills.tasks.acceptance import gates as G

    assert PS.SUITES["short"] == ("S1", "S2", "P1", "S3", "S4", "S5", "P4", "P5", "S9")
    assert len([g for g in G.SERVO + G.PENDULUM]) == 20  # nothing deleted from the full DAT


def test_the_short_suite_on_the_twin_is_green_and_saved(roots):
    out = PS.run_twin()
    assert out["mode"] == "twin" and out["verdict"] == "green", [(r["gate"], r["status"]) for r in out["rows"]]
    assert [r["gate"] for r in out["rows"]] == list(PS.SHORT) and out["counts"]["pass"] == 9
    saved = Path(out["saved"])
    assert saved.parent == roots / "acceptance" / "pendulum_can11" / "short"
    assert json.loads((saved.parent / "latest.json").read_text())["verdict"] == "green"
    s9 = next(r for r in out["rows"] if r["gate"] == "S9")
    assert s9["id"] == "S9" and any(m["name"] == "homing drift" for m in s9["measurements"])  # S9 from the servo run, measured


def test_each_short_gates_twin_fault_turns_it_red_mutation_score_100():
    """With a gate's physical fault in the twin, that gate fails when asked (the stage order can stop the tree at an earlier gate that
    sees the same fault: a snag also bends P1), and the suite is red."""
    caught, missed = 0, []
    for gate in PS.SHORT:
        out = PS.score(PA.driver("pendulum_can11", "twin", faults=[gate]), save=False, direct=True)
        row = next(r for r in out["rows"] if r["gate"] == gate)
        ok = out["verdict"] == "red" and row["direct"]["status"] == "fail" and row["status"] in ("fail", "not_run")
        caught += ok
        if not ok:
            missed.append((gate, out["verdict"], row["status"], row["direct"]["status"]))
    print(f"\nshort suite twin mutation score: {caught}/{len(PS.SHORT)} = {100.0 * caught / len(PS.SHORT):.1f} %")
    assert missed == []


def test_the_suite_is_never_green_on_a_missing_or_unmeasured_gate(tmp_path, monkeypatch):
    assert PS.suite_verdict([]) == "red"
    assert PS.suite_verdict(["pass"] * 8) == "red"  # a gate missing from the rows
    assert PS.suite_verdict(["pass"] * 8 + ["not_run"]) == "amber"
    assert PS.suite_verdict(["pass"] * 8 + ["partial"]) == "amber"
    assert PS.suite_verdict(["pass"] * 8 + ["fail"]) == "red"
    # the rack with nothing to read (no sessions, a silent bus): never green, nothing moved
    monkeypatch.setattr(PA.subprocess, "run", lambda *a, **k: type("Done", (), {"stdout": "", "stderr": "", "returncode": 1})())
    out = PS.score(PA.driver("pendulum_can11", "rack", evidence_dir=tmp_path / "evidence"), save=False, direct=True)
    assert out["verdict"] != "green" and out["counts"]["pass"] == 0


def test_s5_on_the_rack_reads_every_sessions_fault_channel(tmp_path, monkeypatch):
    """S5's "over the run": a hard fault mid-session is red even when the board reads clean at rest afterwards."""
    from test_pendulum_acceptance import _diagnose_lines, _session

    monkeypatch.setattr(PA.subprocess, "run", lambda *a, **k: type("Done", (), {"stdout": _diagnose_lines(), "stderr": "", "returncode": 0})())
    clean = _session(tmp_path / "clean", 11, [0.4], [24.5])
    assert PA.driver("pendulum_can11", "rack", sessions={"P4": clean}, evidence_dir=tmp_path / "e1").run_gate("servo.S5")["status"] == "pass"
    faulted = _session(tmp_path / "faulted", 11, [0.4], [24.5])
    npz = next((faulted / "runs").glob("*.npz"))
    data = dict(np.load(npz))
    data["fault"][40] = 33.0
    np.savez(npz, **data)
    s5 = PA.driver("pendulum_can11", "rack", sessions={"P4": faulted}, evidence_dir=tmp_path / "e2").run_gate("servo.S5")
    assert s5["status"] == "fail" and any(m["name"].startswith("over the run") and m["outcome"] != "pass" for m in s5["measurements"])


def test_s5_reads_the_bus_against_the_racks_own_24_v_window(tmp_path, monkeypatch):
    from test_pendulum_acceptance import _diagnose_lines

    for volts, want in ((23.5, "pass"), (36.5, "fail"), (19.0, "fail")):
        text = _diagnose_lines().replace('"value": 24.3', f'"value": {volts}')
        monkeypatch.setattr(PA.subprocess, "run", lambda *a, _t=text, **k: type("Done", (), {"stdout": _t, "stderr": "", "returncode": 0})())
        assert PA.driver("pendulum_can11", "rack", evidence_dir=tmp_path / f"e{volts}").run_gate("servo.S5")["status"] == want, volts


def test_the_real_plans_are_slow_first_and_s9_spans_30_min(tmp_path):
    if not (PS.PLANS / "dat_p4_can11_sweep_rt.json").is_file():
        pytest.skip("Lane D's plans are not on this machine (/archive)")
    plans = PS.build_plans(tmp_path / "plans", camera=False)
    ladder = json.loads(plans["ladder"].read_text())
    tapes = [s for s in ladder["steps"] if s["kind"] == "samples"]
    fractions = [float(s["label"].split(" f")[1].split(":")[0]) for s in tapes]
    assert fractions == sorted(fractions) and fractions[0] == 0.1 and fractions[-1] == 1.0
    durations = [len(s["samples_q"]) / 100.0 for s in tapes]
    assert durations[0] == pytest.approx(10 * durations[-1], rel=0.01)  # the 0.1x rung is the 1.0x tape played 10x slower
    peaks = [float(np.max(np.abs(np.diff(s["samples_q"])))) * 100.0 for s in tapes]
    assert peaks[0] == pytest.approx(0.1 * peaks[-1], rel=0.02)
    s9 = json.loads(plans["s9"].read_text())
    homes = [s for s in s9["steps"] if s["kind"] == "gravity"]
    assert len(homes) == 6 and "start" in homes[0]["label"] and "end" in homes[-1]["label"]
    seconds = sum(len(s["samples_q"]) / 100.0 for s in s9["steps"] if s["kind"] == "samples") + sum(
        s["seconds"] for s in s9["steps"] if s["kind"] == "pause") + sum(4 * s["amplitude_rad"] / s["speed_rad_s"] for s in homes)
    assert seconds >= PS.S9_MIN_S
    assert all(json.loads(p.read_text()).get("cameras") == [] for k, p in plans.items() if k != "s4")  # no D405: no camera asked


def test_the_rack_does_not_move_while_held_or_silent(tmp_path, monkeypatch):
    hold = tmp_path / "HOLD_RACK"
    hold.write_text("held by another session")
    monkeypatch.setattr(PS, "HOLD_RACK", hold)
    monkeypatch.setattr(PS, "foreign_holders", lambda: [])
    monkeypatch.setattr(PA, "board_io", lambda verb, st, **k: [{"q_rev": 0.04, "mode": 0, "fault": 0, "voltage": 23.5}])
    st = PA.station("pendulum_can11")
    assert any("HOLD_RACK" in why for why in PS.guards(st))
    hold.unlink()
    assert PS.guards(st) == []
    monkeypatch.setattr(PA, "board_io", lambda verb, st, **k: None)  # unpowered: the 24 V brick tripped
    assert any("does not answer" in why for why in PS.guards(st))
    monkeypatch.setattr(PA, "board_io", lambda verb, st, **k: [{"q_rev": 0.04, "mode": 10, "fault": 0, "voltage": 23.5}])
    assert any("not stopped" in why for why in PS.guards(st))


def test_the_adapter_path_follows_the_firmwares_interface(tmp_path):
    (tmp_path / "usb-mjbots_fdcanusb_272813EF-if01").touch()
    assert PA.adapter_path("272813EF", tmp_path).endswith("272813EF-if01")
    assert PA.adapter_path("0607623A", tmp_path).endswith("0607623A-if00")  # absent: the legacy spelling (a refusal downstream)
