"""The per-unit record contract: what a calibration found for ONE unit, and whether / when that unit was homed.

    /usr/bin/python3 -I /home/bam/arm_motion_bench/scripts/no_device_run.py -- env -u VIRTUAL_ENV uv run --isolated --project /home/bam/sim2real --extra test pytest -q /home/bam/sim2real/tests/test_unit_record.py

Decision record: docs/peps/0002-per-unit-calibration-and-homed-record.md. Written and committed BEFORE the module (Milestone 2,
lane record-contract, 2026-12-10); the implementing commit does not edit it. Every gate below is a way the record could lie:

  G1  a round trip through a NEW process reproduces every value exactly
  G2  deleting the record gives back the nominal parameters exactly, and calibrated / homed read false
  G3  a record for another unit is refused
  G4  a record fitted against another nominal description is stale
  G5  a missing or corrupt file never reads fresh (the all-inputs-missing test)
  G6  a newer boot id invalidates homed, never calibration
  G7  the latest pointer never names a half-written file
  G8  hidden ground truth: a record holding a seeded hidden truth gives back the truth's gravity torque at horizontal (1e-9)

No test here writes into a real hardware folder: each builds a tmp folder of the same shape (<hardware folder>/calibration/).
"""

from __future__ import annotations

import ast
import dataclasses
import json
import math
import os
import random
import subprocess
import sys
from datetime import datetime, timedelta, timezone
from pathlib import Path

import pytest

from sim2real import unit_record
from sim2real.unit_record import (
    CalibrationRecord,
    FittedValue,
    Freshness,
    HomedJoint,
    HomedRecord,
    RecordRefused,
    UnitIdentity,
    apply,
    calibration_dir,
    is_fresh,
    load_latest,
    params_hash,
    read_state,
    write,
)
from sim2real.unit_record import store

REPO = Path(__file__).resolve().parents[1]
SRC = REPO / "src"
PACKAGE = SRC / "sim2real" / "unit_record"

JOINT = "can11_hinge"
G = 9.80665  # m/s^2, standard gravity

# The CAN 11 pendulum's identity of record (bam_ws hardware/pendulum_can11/hardware.py): board uuid prefix + the three parts.
UNIT = UnitIdentity(
    unit_id="moteus:e68d08fb",
    board_uuid_prefix="e68d08fb",
    part_ids=("mjbots-moteus-r4-11", "jmc-60asm200-5-1024c", "stepperonline-ad60-g10-d14"),
)
OTHER_UNIT = dataclasses.replace(UNIT, unit_id="moteus:0badc0de", board_uuid_prefix="0badc0de")

# A nominal parameter set of the twin's shape: "<joint>.<parameter>" -> SI value. Numbers are illustrative, not the twin of record.
NOMINAL = {
    f"{JOINT}.encoder_zero_offset": 0.0,
    f"{JOINT}.joint_sign": 1.0,
    f"{JOINT}.kt_scale": 1.0,
    f"{JOINT}.coulomb_friction": 0.05,
    f"{JOINT}.viscous_friction": 0.004,
    f"{JOINT}.armature": 0.0610,
    f"{JOINT}.gravity_moment": 3.70 * 0.128,
    f"{JOINT}.backlash": 0.0,
}
NOMINAL_HASH = params_hash(NOMINAL)

NOW = datetime(2026, 12, 10, 18, 30, 0, tzinfo=timezone.utc)
RUN = "calibrate-sim-20261210T181500Z"


def fitted(value: float, unit: str, basis: str = "identified") -> FittedValue:
    return FittedValue(value=value, unit=unit, basis=basis, source_run=RUN, date="2026-12-10")


def calibration_record(**changes) -> CalibrationRecord:
    record = CalibrationRecord(
        unit=UNIT,
        description_hash=NOMINAL_HASH,
        created_utc="2026-12-10T18:20:00Z",
        values={
            # awkward floats on purpose: a round trip that goes through a rounded text form loses these
            f"{JOINT}.encoder_zero_offset": fitted(0.1 + 0.2, "rad", "measured"),
            f"{JOINT}.joint_sign": fitted(-1.0, "1", "measured"),
            f"{JOINT}.kt_scale": fitted(1.0 + 2**-52, "1"),
            f"{JOINT}.coulomb_friction": fitted(math.pi / 50, "N.m"),
            f"{JOINT}.viscous_friction": fitted(4.2e-3, "N.m.s/rad"),
            f"{JOINT}.armature": fitted(1 / 3, "kg.m^2", "estimated"),
            f"{JOINT}.gravity_moment": fitted(0.47360000000000004, "kg.m"),
            f"{JOINT}.backlash": fitted(5e-324, "rad"),  # the smallest subnormal double
        },
        source_run=RUN,
        note="fitted on the twin with a sealed truth",
    )
    return dataclasses.replace(record, **changes)


def homed_record(**changes) -> HomedRecord:
    record = HomedRecord(
        unit=UNIT,
        description_hash=NOMINAL_HASH,
        boot_id="boot-7f3a",
        zero_generation=2**53 + 1,  # an int no double holds
        homed_utc="2026-12-10T18:25:00Z",
        joints=(HomedJoint(joint=JOINT, zero_offset_rad=0.26 + 1e-17 + 0.1, spread_rad=1.7453292519943296e-4,
                           method="hanging bottom: slow torque sweep both ways + two-sided release", n_evidence=4),),
        source_run="home-sim-20261210T182400Z",
    )
    return dataclasses.replace(record, **changes)


@pytest.fixture
def slot(tmp_path: Path) -> Path:
    """A tmp hardware folder of the pendulum folder's shape; returns its calibration/ slot."""
    folder = tmp_path / "pendulum_can11"
    (folder / "calibration").mkdir(parents=True)
    (folder / "hardware.py").write_text("# stand-in\n")
    (folder / "calibration" / "README.md").write_text("# calibration/\n")
    assert calibration_dir(folder) == folder / "calibration"
    return calibration_dir(folder)


def fresh(record, *, unit=UNIT, description_hash=NOMINAL_HASH, max_age=None, now=NOW, boot_id_now="boot-7f3a") -> Freshness:
    return is_fresh(record, unit, description_hash, max_age, now=now, boot_id_now=boot_id_now)


# --- the control: a good record DOES read fresh (so every refusal below is a real difference) ----------------------------------


def test_a_good_record_reads_fresh_and_applies(slot):
    write(slot, calibration_record())
    write(slot, homed_record())
    calibration = load_latest(slot, CalibrationRecord)
    homed = load_latest(slot, HomedRecord)
    assert calibration.record == calibration_record() and homed.record == homed_record()
    assert fresh(calibration).fresh and fresh(calibration).code == "fresh"
    assert fresh(homed).fresh
    state = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert state.calibrated is True and state.homed is True
    params = state.params(NOMINAL)
    assert params[f"{JOINT}.coulomb_friction"] == math.pi / 50
    # homed is the newer statement about where zero is on THIS boot: it wins over the calibration's offset
    assert params[f"{JOINT}.encoder_zero_offset"] == homed_record().joints[0].zero_offset_rad


# --- G1 ---------------------------------------------------------------------------------------------------------------------


READER = """
import sys
sys.path.insert(0, sys.argv[1])
from pathlib import Path
from sim2real.unit_record import CalibrationRecord, HomedRecord, load_latest
slot = Path(sys.argv[2])
calibration = load_latest(slot, CalibrationRecord).record
homed = load_latest(slot, HomedRecord).record
for key, item in calibration.values.items():
    print("C", key, item.value.hex(), item.unit, item.basis, item.source_run, item.date)
print("CH", calibration.description_hash, calibration.created_utc, calibration.unit.unit_id, ",".join(calibration.unit.part_ids))
for joint in homed.joints:
    print("H", joint.joint, joint.zero_offset_rad.hex(), joint.spread_rad.hex(), joint.n_evidence, joint.method)
print("HH", homed.boot_id, homed.zero_generation, homed.homed_utc)
# stdlib only: nothing outside the standard library was loaded to read a record
import sysconfig
stdlib = Path(sysconfig.get_paths()["stdlib"]).resolve()
foreign = sorted(name for name, module in sys.modules.items()
                 if getattr(module, "__file__", None) and not name.startswith("sim2real")
                 and stdlib not in Path(module.__file__).resolve().parents
                 and "lib-dynload" not in module.__file__)
print("FOREIGN", foreign)
"""


def test_g1_round_trip_in_a_new_process_is_exact(slot):
    calibration, homed = calibration_record(), homed_record()
    write(slot, calibration)
    write(slot, homed)
    # -I -S: no site-packages, no user site, no PYTHON* variables: the reader runs on the standard library alone
    out = subprocess.run([sys.executable, "-I", "-S", "-c", READER, str(SRC), str(slot)], capture_output=True, text=True, check=True)
    lines = out.stdout.splitlines()
    expected = [f"C {key} {item.value.hex()} {item.unit} {item.basis} {item.source_run} {item.date}"
                for key, item in calibration.values.items()]
    assert [line for line in lines if line.startswith("C ")] == expected and len(expected) == 8
    assert f"CH {NOMINAL_HASH} 2026-12-10T18:20:00Z moteus:e68d08fb {','.join(UNIT.part_ids)}" in lines
    joint = homed.joints[0]
    assert f"H {JOINT} {joint.zero_offset_rad.hex()} {joint.spread_rad.hex()} 4 {joint.method}" in lines
    assert f"HH boot-7f3a {2**53 + 1} 2026-12-10T18:25:00Z" in lines
    assert "FOREIGN []" in lines, out.stdout


def test_g1_the_module_imports_only_the_standard_library():
    names = set()
    for path in PACKAGE.glob("*.py"):
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Import):
                names.update(alias.name.split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                names.add(node.module.split(".")[0])
    assert names, "no files found"
    assert names - set(sys.stdlib_module_names) - {"sim2real"} == set()
    assert "sim2real" not in names, "the record core reaches for nothing else in sim2real (relative imports within the folder only)"


def test_g1_a_value_that_cannot_round_trip_is_refused_at_construction():
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            fitted(bad, "rad")
    with pytest.raises((TypeError, ValueError)):
        fitted("0.3", "rad")  # a numeric string is not a number
    with pytest.raises((TypeError, ValueError)):
        fitted(True, "1")  # nor is a bool
    with pytest.raises(ValueError):
        fitted(0.3, "rad", basis="guessed")  # basis is one of measured / identified / estimated
    with pytest.raises(ValueError):
        calibration_record(values={f"{JOINT}.backlash": fitted(0.001, "deg")})  # SI in data: degrees only at display
    with pytest.raises(ValueError):
        calibration_record(values={f"{JOINT}.joint_sign": fitted(0.5, "1")})  # a sign is +1 or -1


def test_records_are_frozen():
    record = calibration_record()
    with pytest.raises(dataclasses.FrozenInstanceError):
        record.description_hash = "sha256:other"
    with pytest.raises(TypeError):
        record.values[f"{JOINT}.backlash"] = fitted(1.0, "rad")
    with pytest.raises(dataclasses.FrozenInstanceError):
        homed_record().boot_id = "x"


# --- G2 ---------------------------------------------------------------------------------------------------------------------


def test_g2_deleting_the_record_restores_nominal_exactly(slot):
    write(slot, calibration_record())
    write(slot, homed_record())
    before = dict(NOMINAL)
    with_record = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert with_record.params(NOMINAL) != NOMINAL
    assert NOMINAL == before, "apply mutated the nominal parameters"

    for path in slot.iterdir():
        if path.name != "README.md":
            path.chmod(0o644)
            path.unlink()
    state = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert state.calibrated is False and state.homed is False
    assert state.calibration.code == "missing" and state.homing.code == "missing"
    params = state.params(NOMINAL)
    assert params == NOMINAL and params is not NOMINAL
    assert [(k, v.hex()) for k, v in params.items()] == [(k, v.hex()) for k, v in NOMINAL.items()]


def test_g2_apply_returns_new_parameters_and_leaves_nominal_alone():
    before = dict(NOMINAL)
    out = apply(NOMINAL, calibration_record())
    assert NOMINAL == before and out is not NOMINAL
    assert out[f"{JOINT}.armature"] == 1 / 3 and out[f"{JOINT}.joint_sign"] == -1.0
    assert set(out) == set(NOMINAL)
    # a value nothing fitted keeps its nominal value
    partial = calibration_record(values={f"{JOINT}.armature": fitted(0.07, "kg.m^2")})
    assert apply(NOMINAL, partial) == {**NOMINAL, f"{JOINT}.armature": 0.07}
    # a record value that names no nominal parameter is never a silent skip
    with pytest.raises(KeyError, match="elbow.armature"):
        apply(NOMINAL, calibration_record(values={"elbow.armature": fitted(0.07, "kg.m^2")}))
    # and apply refuses a record fitted against another description when told which description this is
    with pytest.raises(RecordRefused):
        apply(NOMINAL, calibration_record(description_hash="sha256:" + "0" * 64), description_hash=NOMINAL_HASH)


# --- G3 ---------------------------------------------------------------------------------------------------------------------


def test_g3_a_record_for_another_unit_is_refused(slot):
    write(slot, calibration_record())
    write(slot, homed_record())
    for kind in (CalibrationRecord, HomedRecord):
        verdict = fresh(load_latest(slot, kind), unit=OTHER_UNIT)
        assert verdict.fresh is False and verdict.code == "wrong_unit" and "0badc0de" in verdict.reason
    state = read_state(slot, OTHER_UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert state.calibrated is False and state.homed is False and state.params(NOMINAL) == NOMINAL
    # a swapped part (a new gearbox on the same board) is a different unit too
    swapped = dataclasses.replace(UNIT, part_ids=UNIT.part_ids[:2] + ("harmonic-csf-17-100",))
    verdict = fresh(load_latest(slot, CalibrationRecord), unit=swapped)
    assert verdict.fresh is False and verdict.code == "wrong_unit" and "harmonic-csf-17-100" in verdict.reason


# --- G4 ---------------------------------------------------------------------------------------------------------------------


def test_g4_a_description_hash_mismatch_is_stale(slot):
    write(slot, calibration_record())
    write(slot, homed_record())
    changed = params_hash({**NOMINAL, f"{JOINT}.armature": 0.0611})
    assert changed != NOMINAL_HASH and NOMINAL_HASH.startswith("sha256:") and len(NOMINAL_HASH) == 7 + 64
    assert params_hash(dict(reversed(list(NOMINAL.items())))) == NOMINAL_HASH, "the hash depends on key order"
    for kind in (CalibrationRecord, HomedRecord):
        verdict = fresh(load_latest(slot, kind), description_hash=changed)
        assert verdict.fresh is False and verdict.code == "description_changed"
    state = read_state(slot, UNIT, changed, now=NOW, boot_id_now="boot-7f3a")
    assert state.calibrated is False and state.homed is False


def test_g4_an_old_record_is_stale_only_past_max_age(slot):
    write(slot, calibration_record())
    loaded = load_latest(slot, CalibrationRecord)
    assert fresh(loaded, max_age=timedelta(minutes=11)).fresh  # written 10 minutes before NOW
    verdict = fresh(loaded, max_age=timedelta(minutes=9))
    assert verdict.fresh is False and verdict.code == "too_old"
    # a record dated after now is a clock fault, not a fresh record
    verdict = fresh(loaded, now=NOW - timedelta(hours=1))
    assert verdict.fresh is False and verdict.code == "from_the_future"


# --- G5 ---------------------------------------------------------------------------------------------------------------------


def test_g5_every_input_missing_never_reads_fresh(tmp_path):
    nowhere = tmp_path / "no_such_folder" / "calibration"
    for kind in (CalibrationRecord, HomedRecord):
        loaded = load_latest(nowhere, kind)
        assert loaded.record is None and loaded.code == "missing"
        assert fresh(loaded).fresh is False
        assert fresh(None).fresh is False and fresh(None).code == "missing"
    state = read_state(nowhere, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert (state.calibrated, state.homed) == (False, False) and state.params(NOMINAL) == NOMINAL
    # an empty slot (the pendulum folder today: README.md only)
    empty = tmp_path / "pendulum_can11" / "calibration"
    empty.mkdir(parents=True)
    (empty / "README.md").write_text("# calibration/\n")
    state = read_state(empty, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert (state.calibrated, state.homed) == (False, False)
    # a verdict is a typed object, never a bare truthy value
    assert isinstance(state.calibration, Freshness) and state.calibration.reason
    with pytest.raises(TypeError):
        bool(state.calibration)


CORRUPTIONS = {
    "pointer is not JSON": lambda slot, target: (slot / "latest.json").write_text("{ not json"),
    "pointer is empty": lambda slot, target: (slot / "latest.json").write_text(""),
    "pointer is a list": lambda slot, target: (slot / "latest.json").write_text("[]"),
    "pointer names a file that is gone": lambda slot, target: (target.chmod(0o644), target.unlink()),
    "record file is truncated": lambda slot, target: (target.chmod(0o644), target.write_bytes(target.read_bytes()[: len(target.read_bytes()) // 2])),
    "record file is empty": lambda slot, target: (target.chmod(0o644), target.write_bytes(b"")),
    # 4.2e-3 is the viscous friction, stored as 0.0042: one digit off is still a well-formed record, only the sha256 can tell
    "one digit of a value was edited": lambda slot, target: (target.chmod(0o644), target.write_text(target.read_text().replace('"value": 0.0042', '"value": 0.0043'))),
    "pointer escapes the folder": lambda slot, target: (slot / "latest.json").write_text(json.dumps(
        {**json.loads((slot / "latest.json").read_text()), "calibration": {"file": "../" + target.name, "sha256": "0" * 64}})),
}


@pytest.mark.parametrize("name", sorted(CORRUPTIONS))
def test_g5_a_corrupt_file_never_reads_fresh(slot, name):
    target = write(slot, calibration_record())
    assert fresh(load_latest(slot, CalibrationRecord)).fresh, "control: fresh before the corruption"
    before = (slot / "latest.json").read_bytes(), target.read_bytes()
    CORRUPTIONS[name](slot, target)
    after = (slot / "latest.json").read_bytes(), (target.read_bytes() if target.exists() else None)
    assert after != before, "the corruption changed nothing on disk, so this case would prove nothing"
    loaded = load_latest(slot, CalibrationRecord)
    assert loaded.record is None and loaded.code in ("corrupt", "missing"), (name, loaded)
    verdict = fresh(loaded)
    assert verdict.fresh is False and verdict.reason
    state = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert state.calibrated is False and state.params(NOMINAL) == NOMINAL


def test_g5_a_record_of_the_wrong_kind_or_schema_is_corrupt(slot):
    target = write(slot, calibration_record())
    pointer = json.loads((slot / "latest.json").read_text())
    pointer["homed"] = pointer["calibration"]  # the homed slot pointed at a calibration file
    (slot / "latest.json").write_text(json.dumps(pointer))
    loaded = load_latest(slot, HomedRecord)
    assert loaded.record is None and loaded.code == "corrupt"
    assert target.exists()


def repoint(slot: Path, kind: str, path: Path, name: str) -> None:
    """Point `kind` at `name` with the CORRECT sha256 of `path`: only the reader's own checks stand between it and the file."""
    import hashlib

    pointer = json.loads((slot / "latest.json").read_text())
    pointer[kind] = {"file": name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    (slot / "latest.json").write_text(json.dumps(pointer))


def test_g5_a_pointer_may_not_reach_outside_the_folder_even_at_a_whole_record(slot, tmp_path):
    # mutation survivor (2026-12-10): with a wrong sha256 the hash check hid a missing folder check. Here the outside file is a
    # whole, valid record and the pointer's sha256 is right; only "a dated file in this folder" can refuse it.
    write(slot, calibration_record())
    elsewhere = tmp_path / "another_unit" / "calibration"
    outside = write(elsewhere, second_calibration())
    for name in (f"../../another_unit/calibration/{outside.name}", str(outside)):
        repoint(slot, "calibration", outside, name)
        loaded = load_latest(slot, CalibrationRecord)
        assert loaded.record is None and loaded.code == "corrupt", name
        assert fresh(loaded).fresh is False


def test_g5_a_record_of_another_schema_version_is_corrupt(slot):
    # mutation survivor (2026-12-10): a calibration file in the homed slot was refused by its field names alone. Here every
    # field is right and only the schema line differs, as a file written by a later version of the contract would.
    for record, kind in ((calibration_record(), CalibrationRecord), (homed_record(), HomedRecord)):
        target = write(slot, record)
        assert load_latest(slot, kind).record == record
        later = slot / ("2027-01-01T000000Z-" + kind.KIND + "-ffffffff.json")
        later.write_text(target.read_text().replace(kind.SCHEMA, kind.SCHEMA[:-1] + "2"))
        assert later.read_text() != target.read_text()
        repoint(slot, kind.KIND, later, later.name)
        loaded = load_latest(slot, kind)
        assert loaded.record is None and loaded.code == "corrupt" and "schema" in loaded.reason
        with pytest.raises(RecordRefused):
            unit_record.point_latest(slot, later)


# --- G6 ---------------------------------------------------------------------------------------------------------------------


def test_g6_a_newer_boot_invalidates_homed_but_not_calibration(slot):
    write(slot, calibration_record())
    write(slot, homed_record())
    same = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-7f3a")
    assert (same.calibrated, same.homed) == (True, True)

    rebooted = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now="boot-9c21")
    assert rebooted.calibrated is True, "a power cycle must not throw the calibration away"
    assert rebooted.homed is False and rebooted.homing.code == "new_boot"
    assert "boot-7f3a" in rebooted.homing.reason and "boot-9c21" in rebooted.homing.reason
    # after the power cycle the homed zero is not applied; the calibration's own offset is
    assert rebooted.params(NOMINAL)[f"{JOINT}.encoder_zero_offset"] == 0.1 + 0.2
    assert rebooted.params(NOMINAL)[f"{JOINT}.coulomb_friction"] == math.pi / 50

    # boards that cannot tell their boot count as a power cycle (robot_skills power_on.homing_stale_reason's rule)
    unknown = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now=None)
    assert unknown.calibrated is True and unknown.homed is False and unknown.homing.code == "boot_unknown"
    # and the boot id plays no part in a calibration verdict
    assert fresh(load_latest(slot, CalibrationRecord), boot_id_now=None).fresh
    assert fresh(load_latest(slot, CalibrationRecord), boot_id_now="anything").fresh


def test_g6_writing_one_kind_keeps_the_other(slot):
    write(slot, calibration_record())
    write(slot, homed_record())
    rehomed = homed_record(boot_id="boot-9c21", zero_generation=3, homed_utc="2026-12-10T18:29:00Z")
    write(slot, rehomed)
    assert load_latest(slot, CalibrationRecord).record == calibration_record()
    assert load_latest(slot, HomedRecord).record == rehomed


# --- G7 ---------------------------------------------------------------------------------------------------------------------


def second_calibration() -> CalibrationRecord:
    return calibration_record(created_utc="2026-12-10T18:28:00Z", values={f"{JOINT}.armature": fitted(0.0625, "kg.m^2")})


def record_files(slot: Path) -> list[str]:
    return sorted(p.name for p in slot.iterdir() if p.name not in ("README.md", "latest.json") and not p.name.startswith("."))


def test_g7_dated_files_are_immutable_and_the_pointer_moves(slot):
    first = write(slot, calibration_record())
    assert first.parent == slot and first.name.startswith("2026-12-10T182000Z-calibration-") and first.suffix == ".json"
    assert write(slot, calibration_record()) == first, "writing the same record again is the same file"
    body = first.read_bytes()
    second = write(slot, second_calibration())
    assert second != first and first.read_bytes() == body, "an old dated file was edited"
    assert record_files(slot) == sorted([first.name, second.name])
    assert load_latest(slot, CalibrationRecord).record == second_calibration()
    # undo = point it back
    unit_record.point_latest(slot, first)
    assert load_latest(slot, CalibrationRecord).record == calibration_record()
    # a different record may never take an existing file's name
    clash = slot / second.name
    clash.chmod(0o644)
    clash.write_text("{}")
    with pytest.raises(RecordRefused):
        write(slot, second_calibration())


@pytest.mark.parametrize("failing", ["replace", "link", "fsync", "write"])
def test_g7_a_crash_at_any_step_leaves_the_last_complete_record(slot, monkeypatch, failing):
    write(slot, calibration_record())
    write(slot, homed_record())
    pointer_before = (slot / "latest.json").read_bytes()

    def boom(*args, **kwargs):
        raise OSError(f"injected crash in {failing}")

    if failing == "write":
        monkeypatch.setattr(store, "_write_all", boom)
    else:
        monkeypatch.setattr(store.os, failing, boom)
    with pytest.raises(OSError, match="injected crash"):
        write(slot, second_calibration())
    monkeypatch.undo()

    assert (slot / "latest.json").read_bytes() == pointer_before
    loaded = load_latest(slot, CalibrationRecord)
    assert loaded.record == calibration_record() and fresh(loaded).fresh
    assert load_latest(slot, HomedRecord).record == homed_record()
    # whatever the crash left behind, every dated file that exists under a final name is whole
    for name in record_files(slot):
        json.loads((slot / name).read_text())
    # and the write can simply be run again
    write(slot, second_calibration())
    assert load_latest(slot, CalibrationRecord).record == second_calibration()


def test_g7_the_pointer_only_moves_once_the_record_file_is_whole_on_disk(slot, monkeypatch):
    """Watch every rename and link the write makes: at the instant latest.json is replaced, the file it will name already exists
    under its final name, is complete, and has the sha256 the new pointer carries."""
    write(slot, calibration_record())
    real_replace = os.replace
    seen = []

    def watching_replace(source, destination, *args, **kwargs):
        if Path(destination).name == "latest.json":
            pointer = json.loads(Path(source).read_text())
            entry = pointer["calibration"]
            target = slot / entry["file"]
            import hashlib

            assert target.is_file(), "pointer written before its record file exists"
            assert hashlib.sha256(target.read_bytes()).hexdigest() == entry["sha256"], "pointer written before the record file is whole"
            json.loads(target.read_text())
            seen.append(entry["file"])
        return real_replace(source, destination, *args, **kwargs)

    monkeypatch.setattr(store.os, "replace", watching_replace)
    second = write(slot, second_calibration())
    assert seen == [second.name]
    # and the pointer itself is never written in place: it arrives by one atomic rename from a temp file in the same folder
    assert not [p for p in slot.iterdir() if p.name.startswith(".") and p.name.endswith(".tmp")], "a temp file was left behind"


# --- G8 ---------------------------------------------------------------------------------------------------------------------


def gravity_torque_at_horizontal(params: dict[str, float]) -> float:
    """N.m the hinge must hold with the pendulum horizontal: g x (mass x distance to the centre of mass)."""
    return G * params[f"{JOINT}.gravity_moment"]


@pytest.mark.parametrize("seed", [0, 1, 2, 3, 4])
def test_g8_hidden_truth_gravity_torque_is_recovered(slot, seed):
    rng = random.Random(seed)
    truth = {key: value * (1.0 + rng.gauss(0.0, 0.08)) + rng.gauss(0.0, 1e-3) for key, value in NOMINAL.items()}
    truth[f"{JOINT}.joint_sign"] = 1.0
    truth_torque = gravity_torque_at_horizontal(truth)
    assert abs(truth_torque - gravity_torque_at_horizontal(NOMINAL)) > 1e-3, "the truth must sit away from nominal or the test proves nothing"

    record = CalibrationRecord(unit=UNIT, description_hash=NOMINAL_HASH, created_utc="2026-12-10T18:20:00Z", source_run=f"hidden-truth-seed-{seed}",
                               values={key: fitted(value, unit_record.unit_of(key)) for key, value in truth.items()})
    write(slot, record)
    del truth  # from here on only the file on disk knows it

    state = read_state(slot, UNIT, NOMINAL_HASH, now=NOW, boot_id_now=None)
    assert state.calibrated is True
    recovered = gravity_torque_at_horizontal(state.params(NOMINAL))
    assert abs(recovered - truth_torque) <= 1e-9
    # without the record the nominal torque is wrong by more than the gate: the record is what recovers it
    assert abs(gravity_torque_at_horizontal(NOMINAL) - truth_torque) > 1e-9


# --- what people read -------------------------------------------------------------------------------------------------------


def test_angles_are_shown_in_degrees_and_stored_in_radians(slot):
    path = write(slot, calibration_record(values={f"{JOINT}.encoder_zero_offset": fitted(math.radians(15.0), "rad", "measured")}))
    stored = json.loads(path.read_text())
    assert stored["values"][f"{JOINT}.encoder_zero_offset"]["unit"] == "rad"
    assert stored["values"][f"{JOINT}.encoder_zero_offset"]["value"] == math.radians(15.0)
    text = unit_record.describe(load_latest(slot, CalibrationRecord).record)
    assert "15.000 deg" in text and "rad" not in text and "measured" in text
    homed_text = unit_record.describe(homed_record())
    assert "deg" in homed_text and "rad" not in homed_text.replace("radians", "")
