"""One conformance suite over every hardware folder x every backend it declares (robot_msgs hwc/1, PEP 0003).

    BAM_LANE_NO_DEVICES=1 uv run --frozen --directory /home/bam/sim2real --extra sim --extra test pytest -q -p no:cacheprovider tests/test_hardware_conformance.py

Every cell builds through `HardwareInterface.from_hardware_folder` (sim2real.hwi.backends.connect) and runs the gates of
sim2real.hardware.conformance: G1 rate/drops, G2 datasheet range + unit, G3 config of record + set/read back, G4 sign, G5
identity, plus the channels (status walks to operational, diagnostics ok, logs non-empty).

WHY generic over folders (Zach, 2026-12-09: "the robot-level HardwareInterface is just a wrapper; each part has its own hardware
interface"): the cells come from the folders on disk and the backends each folder declares, never from a robot's name, so a new folder
(the five-bar, a single part) runs through the same gates with no edit here. `real` is never built in this suite (it opens a bus).

WHY mutants: a gate that cannot fail proves nothing (Zach's independent-oracle rule). Each gate is run once more on a backend broken in
exactly the way that gate exists to catch, and must FAIL.
"""

from __future__ import annotations

import pytest

pytest.importorskip("mujoco", reason="the mjcf backend needs the sim extra")

from sim2real.hardware import conformance  # noqa: E402
from sim2real.hwi import backends  # noqa: E402

CELLS = [(folder, backend) for folder in conformance.folders() for backend in backends.names(folder) if backend != "real"]
CELL_IDS = [f"{folder.name}-{backend}" for folder, backend in CELLS]


def test_there_is_at_least_one_folder_and_cell():
    assert conformance.folders(), "no hardware folder found: the suite would be vacuously green"
    assert CELLS


@pytest.mark.parametrize("gate", conformance.GATES)
@pytest.mark.parametrize(("folder", "backend"), CELLS, ids=CELL_IDS)
def test_cell(folder, backend, gate, request):
    expected = conformance.expected_failure(folder, backend, gate)
    if expected:
        # WHY by capability, not by a name list: the lane that adds the capability flips this cell without editing this file
        request.applymarker(pytest.mark.xfail(strict=True, reason=expected))
    result = conformance.run_gate(gate, folder, backend)
    assert result["gate"] == gate and result["verdict"] in conformance.VERDICTS, result
    if result["verdict"] == "NA":
        reason = result["evidence"].get("reason")
        assert reason, f"an NA cell must name its reason: {result}"
        pytest.skip(f"NA: {reason}")
    assert result["verdict"] == "PASS", result


def test_range_gate_lists_fields_with_no_datasheet_as_not_checked():
    folder = conformance.folders()[0]
    result = conformance.run_gate("G2_range", folder, "kinematic")
    assert result["verdict"] == "PASS", result
    not_checked = result["evidence"]["not_checked"]
    # every component's fields that have no datasheet source are listed, never counted as passed
    assert isinstance(not_checked, list)
    checked = result["evidence"]["checked"]
    assert checked and all(entry["unit"] for entry in checked)
    assert not set(map(tuple, ((e["component"], e["field"]) for e in checked))) & set(
        map(tuple, ((e["component"], e["field"]) for e in not_checked)))


def test_real_raises_backend_unavailable_without_opening_anything(monkeypatch):
    from robot_msgs.control import BackendUnavailable

    from sim2real.hardware import real

    monkeypatch.setenv("BAM_LANE_NO_DEVICES", "1")
    touched = []
    # WHY both: building a RealConfig is the first step towards a bus, and rack_stack() is what opens it; neither may run
    monkeypatch.setattr(real.RealConfig, "build", lambda *a, **k: touched.append("RealConfig.build"))
    monkeypatch.setattr(real, "rack_stack", lambda *a, **k: touched.append("rack_stack"))
    monkeypatch.setattr(real.RealConfig, "__post_init__", lambda self: touched.append("RealConfig()"), raising=False)
    seen = 0
    for folder in conformance.folders():
        if "real" not in backends.names(folder):
            continue
        seen += 1
        with pytest.raises(BackendUnavailable, match="BAM_LANE_NO_DEVICES"):
            backends.backend_config("real", folder)
        result = conformance.run_gate("G1_rate", folder, "real")
        assert result["verdict"] == "NA" and "BAM_LANE_NO_DEVICES" in result["evidence"]["reason"], result
    assert seen and not touched, touched


# ------------------------------------------------------------------------------------------------------------------ mutants

MUTANTS = {
    "G1_rate": conformance.mutants.drop_every_50th,
    "G2_range": conformance.mutants.scaled_beyond_range,
    "G3_config/live!=record": conformance.mutants.live_setting_off_record,
    "G3_config/ignored": conformance.mutants.configure_ignores_value,
    "G4_sign": conformance.mutants.encoder_sign_flip,
    "G5_identity": conformance.mutants.wrong_can_id,
}


@pytest.mark.parametrize("mutant", list(MUTANTS))
@pytest.mark.parametrize(("folder", "backend"), CELLS, ids=CELL_IDS)
def test_every_gate_fails_on_its_mutant(folder, backend, mutant):
    gate = mutant.split("/")[0]
    if conformance.expected_failure(folder, backend, gate):
        pytest.skip(f"{gate} on {backend} is already an expected FAIL ({conformance.expected_failure(folder, backend, gate)}): "
                    "a mutant there proves nothing")
    result = conformance.run_gate(gate, folder, backend, wrap=MUTANTS[mutant])
    if result["verdict"] == "NA":
        pytest.skip(f"NA: {result['evidence'].get('reason')}")
    assert result["verdict"] == "FAIL", result


@pytest.mark.parametrize("folder", [f for f in conformance.folders() if "remote" in backends.names(f)], ids=lambda f: f.name)
def test_identity_fails_on_a_remote_client_with_the_wrong_description_hash(folder):
    result = conformance.run_gate("G5_identity", folder, "remote", options={"client_description": "sha256:" + "0" * 64})
    assert result["verdict"] == "FAIL", result
    assert "DescriptionMismatch" in str(result["evidence"]), result


def test_the_mutant_wrappers_stay_hardware_backends():
    from robot_msgs.control import HardwareBackend

    folder = conformance.folders()[0]
    with backends.connect(folder, "kinematic") as hw:
        for make in MUTANTS.values():
            assert isinstance(make(hw), HardwareBackend)


def test_analytical_builds_from_the_folder_description_without_bam_rack_twin():
    """The analytical plant's values come from the folder's own description (its Actuator, through its MJCF), in a fresh process
    where bam_rack_twin is never imported (pendulum.servo_values' design branch; the board gains are sim2real.generic's stock Gains,
    sim2real.hwi.backends.board_gains' WHY)."""
    import json
    import subprocess
    import sys

    probe = """
import json, sys
from sim2real.hardware import pendulum
from sim2real.hwi import backends
from sim2real.hwi.checkouts import ensure_checkouts
ensure_checkouts(*backends.DESCRIPTION_CHECKOUTS)
values = pendulum.servo_values(backends.load(sys.argv[1]).description())
print(json.dumps({"values": values, "rack_twin": any(m.startswith("bam_rack_twin") for m in sys.modules)}))
"""
    cells = [folder for folder in conformance.folders() if "analytical" in backends.names(folder)]
    assert cells
    for folder in cells:
        run = subprocess.run([sys.executable, "-c", probe, str(folder)], capture_output=True, text=True, timeout=120)
        assert run.returncode == 0, run.stderr
        found = json.loads(run.stdout.strip().splitlines()[-1])
        assert not found["rack_twin"], "bam_rack_twin was imported"
        assert found["values"]["armature_kg_m2"] > 0 and found["values"]["gravity_nm"] > 0, found
