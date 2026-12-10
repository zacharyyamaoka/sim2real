"""Conformance gates for any hardware folder on any backend it declares (robot_msgs hwc/1, PEP 0003).

    from sim2real.hardware import conformance
    conformance.run("pendulum_can11", "mujoco")          # [{gate, verdict, evidence, measurements}, ...] one per gate
    conformance.run_gate("G4_sign", folder, "kinematic", wrap=conformance.mutants.encoder_sign_flip)   # must FAIL

Every gate opens its own interface through `HardwareInterface.from_hardware_folder` (sim2real.hwi.backends.connect) and returns
``{"gate", "verdict": PASS | FAIL | NA, "evidence", "measurements"}`` (pendulum_acceptance's measurement / answer: a missing or
non-finite number fails, no measurement fails closed):

| gate         | passes when                                                                                                    |
|--------------|----------------------------------------------------------------------------------------------------------------|
| G1_rate      | RATE_TICKS ticks of write-hold + read: drops (source-stamp gaps > 1.5 x period) < 1 % and the mean rate within 1 % of 1/period (on the host wall clock for real hardware, the source clock for any simulated plant, remote included); robot_diagnostics' stock.sample_rate agrees when it imports; late wall-clock deliveries are reported |
| G2_range     | every finite state value `samples()` reports, through a hold and a jog, is inside its datasheet range (sim2real.hwi.datasheet, robotparts) in the datasheet's unit; fields without a datasheet are listed NOT CHECKED, never passed |
| G3_config    | the folder's settings of record read back from the live interface (judge_config, failing closed on a key the backend does not declare), then each key configure()d to another in-range value, read back equal, and restored |
| G4_sign      | per joint, verbs.jog(+2 deg): the encoder step agrees with the truth step (GroundTruth on a simulated backend, else the commanded step) as the folder's sign says (judge_sign), and the joint-frame step is > 0 |
| G5_identity  | hw.identity() matches the folder: contract, bus, each joint's can_id / sign / offset, the description hash, and each board's uuid / firmware when the backend reports boards (judge_identity); on remote the like_keras description-fingerprint handshake is the check |
| channels     | status walks initialization -> operational, diagnostics level ok, logs non-empty                                 |

NA (with its reason) only when the backend cannot be built here (BackendUnavailable: a one-joint plant for a multi-joint folder, real
with BAM_LANE_NO_DEVICES=1). WHY gates over folders and never over a robot's name (Zach, 2026-12-09: "each part has its own hardware
interface"): a single-part folder runs through the same gates.
"""

from __future__ import annotations

import math
import traceback
from collections.abc import Callable, Mapping
from pathlib import Path
from typing import Any

import numpy as np

GATES = ("G1_rate", "G2_range", "G3_config", "G4_sign", "G5_identity", "channels")
VERDICTS = ("PASS", "FAIL", "NA")
RATE_TICKS = 500
DROP_GAP = 1.5  # a gap longer than this many periods is a dropped sample
MAX_DROP_PCT = 1.0
MAX_RATE_ERROR_PCT = 1.0
JOG_RAD = math.radians(2.0)
SETTLE_S = 1.0
# WHY a tenth of the datasheet's top output speed (robot_msgs verbs.jog's WHY: a speed is never agent-picked): the jog speed is
# referenced from the joint's datasheet (motor max_speed / reduction, robotparts), and a tenth keeps a 2 deg step inside a few ticks.
SPEED_FRACTION = 0.1
REMOTE_CONFIGURE = "I-016 remote configure, lane L6"


def folders() -> list[Path]:
    """Every hardware folder (a directory with hardware.py) directly under sim2real.paths.HARDWARE_FOLDERS, sorted by name."""
    from .. import paths  # noqa: PLC0415

    root = paths.HARDWARE_FOLDERS
    return sorted(p.parent for p in root.glob("*/hardware.py")) if root.is_dir() else []


def expected_failure(folder: Any, backend: str, gate: str) -> str | None:
    """The named reason a cell is expected to FAIL today, found by capability, else None.

    G3 on a remote backend: like_keras's AttachedBackend carries no configure (the attach socket has no params write), so the
    client cannot set the core's settings; when it grows one (lane L6), this returns None and the cell must pass."""
    from ..hwi import backends  # noqa: PLC0415

    if gate == "G3_config" and backends.key_of(backend, folder) == "remote" and not _remote_configure_supported():
        return REMOTE_CONFIGURE
    return None


def _remote_configure_supported() -> bool:
    from ..hwi.checkouts import ensure_checkouts  # noqa: PLC0415

    ensure_checkouts("like_keras")
    try:
        from like_keras.hardware_interface import AttachedBackend  # noqa: PLC0415
    except ImportError:
        return False
    return callable(getattr(AttachedBackend, "configure", None))


def run(folder: Any, backend: str, *, options: Mapping[str, Any] | None = None) -> list[dict]:
    """Every gate on `backend`, in GATES order."""
    return [run_gate(gate, folder, backend, options=options) for gate in GATES]


def run_gate(gate: str, folder: Any, backend: str, *, wrap: Callable[[Any], Any] | None = None,
             options: Mapping[str, Any] | None = None) -> dict:
    """One gate on a fresh interface (module docstring). `wrap(hw)` -> a backend replaces hw.backend right after the build (a
    mutant); `options` go to sim2real.hwi.backends.connect (core_backend, client_description)."""
    from robot_msgs.control import BackendUnavailable  # noqa: PLC0415

    from ..hwi import backends  # noqa: PLC0415

    if gate not in GATE_FUNCTIONS:
        raise KeyError(f"no gate {gate!r}; the gates are {GATES}")
    try:
        loaded = backends.load(folder)
    except Exception as error:  # noqa: BLE001  a stale lock fails every gate, loudly
        return _result(gate, "FAIL", {"error": f"{type(error).__name__}: {error}", "backend": backend})
    context = backends.connect(loaded, backend, wrap=wrap, **dict(options or {}))
    try:
        hw = context.__enter__()
    except BackendUnavailable as error:
        return _result(gate, "NA", {"reason": f"BackendUnavailable: {error}", "backend": backend})
    except Exception as error:  # noqa: BLE001  e.g. a remote core refusing the client (DescriptionMismatch) is a FAIL with evidence
        return _result(gate, "FAIL", {"error": f"{type(error).__name__}: {error}", "backend": backend, "at": "build"})
    try:
        out = GATE_FUNCTIONS[gate](hw, loaded)
    except Exception as error:  # noqa: BLE001  fail closed with the evidence
        out = _result(gate, "FAIL", {"error": f"{type(error).__name__}: {error}",
                                     "traceback": traceback.format_exc(limit=6).splitlines()[-6:]})
    finally:
        context.__exit__(None, None, None)
    out["evidence"].setdefault("backend", backend)
    out["evidence"].setdefault("interface", repr(hw))
    expected = expected_failure(loaded, backend, gate)
    if expected:
        out["expected_failure"] = expected
    return out


# ------------------------------------------------------------------------------------------------------------------- helpers


def _judges():
    from . import pendulum_acceptance as judges  # noqa: PLC0415  (answer, measurement, judge_config, judge_sign, judge_identity)

    return judges


def _result(gate: str, verdict: str, evidence: dict, measurements: list | None = None) -> dict:
    return {"gate": gate, "verdict": verdict, "evidence": evidence, "measurements": list(measurements or [])}


def _from_answer(gate: str, answer: dict) -> dict:
    return _result(gate, "PASS" if answer["status"] == "pass" else "FAIL", answer["evidence"], answer["measurements"])


def _is_remote(hw: Any) -> bool:
    from .remote import RemoteConfig  # noqa: PLC0415

    return isinstance(hw.backend_config, RemoteConfig)


def _positions(state: Any, names: tuple[str, ...]) -> np.ndarray:
    index = {name: i for i, name in enumerate(state.name)}
    return np.array([float(state.position[index[name]]) for name in names])


def _truth(state: Any, names: tuple[str, ...]) -> np.ndarray | None:
    truth = getattr(state, "truth", None)
    if truth is None or truth.position is None:
        return None
    return _positions(truth, names)


def _command(names: tuple[str, ...], position: np.ndarray, velocity: np.ndarray | None = None) -> Any:
    from robot_msgs.control import ServoCommand  # noqa: PLC0415

    return ServoCommand(name=names, position=np.asarray(position, dtype=float),
                        velocity=np.zeros(len(names)) if velocity is None else np.asarray(velocity, dtype=float),
                        mode=("position",) * len(names))


def _hold(hw: Any, command: Any, seconds: float) -> Any:
    state = None
    for _ in range(max(1, round(seconds / hw.period_s))):
        hw.write(command)
        state = hw.read()
    return state


def jog_speed(folder: Any, joint: str) -> tuple[float | None, str]:
    """SPEED_FRACTION x the joint's datasheet top speed (SI per s), and its source; (None, why) without a datasheet speed."""
    from ..hwi.datasheet import velocity_high  # noqa: PLC0415

    high, source = velocity_high(folder.flat().component(joint))
    if high is None:
        return None, source
    return SPEED_FRACTION * float(high), f"{SPEED_FRACTION:g} x {source}"


# --------------------------------------------------------------------------------------------------------------------- gates


def gate_rate(hw: Any, folder: Any) -> dict:
    judges = _judges()
    from robot_msgs.control import verbs  # noqa: PLC0415

    period = float(hw.period_s)
    # WHY two clocks (measured 2026-12-09 on the remote cell: 5-6 of 499 wall gaps > 1.5 periods, of which 1 was a sample the client
    # never got, the rest samples delivered late and the next one early): a DROP is a sample that never arrived, which the source
    # stamps (sim time, or the core's / board's own clock) show as a gap; the achieved RATE is what the host sees, so on a backend
    # that runs on its own clock (real hardware, or a remote whose core drives real hardware) it is measured on the host's wall
    # clock. Late deliveries are reported beside them.
    # WHY not the wall clock for a remote core over a SIMULATED plant (2026-12-09 final acceptance: remote G1 failed 4 of 7 runs at
    # 2.7 % vs 1 % with load average 12-14, while drops stayed 0): that core is a Python loop paced by this same loaded host, so its
    # wall rate measures the host's scheduler, not the contract. The core's own stamps carry the rate it achieved; a sample the
    # client never got still shows as a drop. Real hardware keeps the wall clock.
    rate_clock = "header.stamp" if hw.simulated else "wall_s"
    command = verbs.enable(hw)
    stamps, walls = [], []
    for _ in range(RATE_TICKS):
        hw.write(command)
        state = hw.read()
        stamps.append(float(state.header.stamp))
        walls.append(float(hw.last_read_wall_s))
    t, wall = np.asarray(stamps), np.asarray(walls)
    gaps = np.diff(t)
    drops = int(np.sum(gaps > DROP_GAP * period))
    drop_pct = 100.0 * drops / len(gaps)
    paced = wall if rate_clock == "wall_s" else t
    span = float(paced[-1] - paced[0])
    rate = (len(paced) - 1) / span if span > 0 else float("nan")
    rate_error = 100.0 * abs(rate * period - 1.0) if math.isfinite(rate) else float("nan")
    late = int(np.sum(np.diff(wall) > DROP_GAP * period))
    measurements = [
        judges.measurement("dropped samples (source stamps)", drop_pct, "%", high=MAX_DROP_PCT,
                           outcome=None if not math.isfinite(drop_pct) else ("pass" if drop_pct < MAX_DROP_PCT else "fail")),
        judges.measurement(f"|mean rate x period - 1| ({rate_clock})", rate_error, "%", high=MAX_RATE_ERROR_PCT),
    ]
    evidence = {"drop_clock": "header.stamp", "rate_clock": rate_clock, "ticks": RATE_TICKS, "period_s": period, "rate_hz": rate,
                "drops": drops, "max_stamp_gap_s": float(gaps.max()), "drop_gap": f"> {DROP_GAP} x period_s",
                "late_deliveries_wall": late, "max_wall_gap_s": float(np.diff(wall).max())}
    diagnostics = _stock_sample_rate(t, period, allowed_gaps=max(0, math.ceil(len(gaps) * MAX_DROP_PCT / 100.0) - 1))
    if diagnostics is not None:
        verdict, message = diagnostics
        evidence["robot_diagnostics"] = f"on the source stamps: {message}"
        measurements.append(judges.measurement("robot_diagnostics stock.sample_rate (source stamps)", verdict == "pass"))
    else:
        evidence["robot_diagnostics"] = "not importable: the two numbers above are the gate"
    return _from_answer("G1_rate", judges.answer(measurements, evidence))


def _stock_sample_rate(t: np.ndarray, period: float, allowed_gaps: int) -> tuple[str, str] | None:
    """robot_diagnostics' stock.sample_rate on these stamps (tolerance 1 %, a gap = 1.5 periods), or None when it does not import."""
    from ..hwi.checkouts import ensure_checkouts  # noqa: PLC0415

    ensure_checkouts("robot_diagnostics")
    try:
        from robot_diagnostics import registry  # noqa: PLC0415
        from robot_diagnostics.stock.health import RateConfig, Stamps  # noqa: PLC0415
    except ImportError:
        return None
    config = RateConfig(expected_hz=1.0 / period, tolerance=MAX_RATE_ERROR_PCT / 100.0, gap_factor=DROP_GAP, max_gaps=allowed_gaps)
    found = registry.evaluate("stock.sample_rate", config, [Stamps(t - t[0], "state")], subject="hwi")
    return str(found.verdict), str(found.message)


def gate_range(hw: Any, folder: Any) -> dict:
    judges = _judges()
    from robot_msgs.control import samples, verbs  # noqa: PLC0415

    from ..hwi.datasheet import ranges  # noqa: PLC0415

    specs = {spec.name: spec for spec in folder.flat().components}
    table = {(name, field): entry for name, spec in specs.items() for field, entry in ranges(spec).items()}
    names = tuple(hw.joint_names)
    rows: list[Any] = []
    hold = verbs.enable(hw)
    start = np.asarray(hold.position, dtype=float)
    for _ in range(10):
        hw.write(hold)
        rows.extend(samples(hw))
    # a jog of every joint at once, sampled every tick, so velocity and effort are exercised (a hold reads ~0 on a kinematic plant)
    speeds = np.array([jog_speed(folder, joint)[0] or 0.0 for joint in names])
    steps = max(1, math.ceil(JOG_RAD / (float(np.max(speeds)) * hw.period_s) - 1e-12)) if np.any(speeds > 0) else 0
    for k in range(1, steps + 1):
        hw.write(_command(names, start + JOG_RAD * (k / steps), np.where(speeds > 0, JOG_RAD / (steps * hw.period_s), 0.0)))
        rows.extend(samples(hw))
    end_hold = _command(names, start + (JOG_RAD if steps else 0.0))
    for _ in range(20):
        hw.write(end_hold)
        rows.extend(samples(hw))
    checked, not_checked, violations = {}, {}, []
    for row in rows:
        if row.channel != "state" or (row.component, row.field) not in table:
            continue
        low, high, unit, source = table[(row.component, row.field)]
        key = (row.component, row.field)
        if low is None:
            not_checked.setdefault(key, {"component": row.component, "field": row.field, "unit": unit, "source": source})
            continue
        value = float(row.value)
        if not math.isfinite(value):
            continue
        entry = checked.setdefault(key, {"component": row.component, "field": row.field, "unit": unit, "low": low, "high": high,
                                         "source": source, "n": 0, "min": value, "max": value, "unit_ok": True, "in_range": True})
        entry["n"] += 1
        entry["min"], entry["max"] = min(entry["min"], value), max(entry["max"], value)
        if row.unit != unit:
            entry["unit_ok"] = False
        if not (low - 1e-9 <= value <= high + 1e-9):
            entry["in_range"] = False
            if len(violations) < 10:
                violations.append({"component": row.component, "field": row.field, "value": value, "unit": row.unit,
                                   "low": low, "high": high})
    measurements = []
    for entry in checked.values():
        measurements.append(judges.measurement(f"{entry['component']}.{entry['field']} in datasheet range", entry["in_range"]))
        measurements.append(judges.measurement(f"{entry['component']}.{entry['field']} unit == {entry['unit']}", entry["unit_ok"]))
    evidence = {"checked": list(checked.values()), "not_checked": list(not_checked.values()), "violations": violations,
                "rows": len(rows), "note": "NOT CHECKED fields have no datasheet limit (robotparts) and are not counted as passed"}
    return _from_answer("G2_range", judges.answer(measurements, evidence))


def gate_config(hw: Any, folder: Any) -> dict:
    judges = _judges()
    from dataclass_values import meta, plain  # noqa: PLC0415

    record = dict(folder.flat().settings)
    live = {name: plain(value) for name, value in hw.settings().items()}
    judged = judges.judge_config(record, live, source="hw.settings() vs the folder's HARDWARE.settings")
    measurements = list(judged["measurements"])
    evidence = {**judged["evidence"], "live": live, "record": record, "round_trips": {}}
    if judged["status"] != "pass":
        return _from_answer("G3_config", judges.answer(measurements, evidence))
    for key, want in record.items():
        declared = hw.settings()[key]
        found = meta(declared) or {}
        low, high = found.get("low"), found.get("high")
        value = float(plain(declared))
        other = next((v for v in (2.0 * value, 0.5 * value, value + 1.0) if v != value and (low is None or v >= low)
                      and (high is None or v <= high)), None)
        trip: dict[str, Any] = {"from": value, "to": other, "low": low, "high": high}
        if other is None:
            measurements.append(judges.measurement(f"{key}: another in-range value exists", False))
            evidence["round_trips"][key] = trip
            continue
        try:
            back = hw.configure(**{key: other})
            trip["read_back"] = back.get(key)
            set_ok = back.get(key) is not None and math.isclose(float(back[key]), other, rel_tol=1e-9, abs_tol=1e-12)
        except Exception as error:  # noqa: BLE001
            trip["error"] = f"{type(error).__name__}: {error}"
            set_ok = False
        try:
            restored = hw.configure(**{key: value})
            trip["restored"] = restored.get(key)
            restore_ok = math.isclose(float(restored[key]), float(want), rel_tol=1e-6, abs_tol=1e-9)
        except Exception as error:  # noqa: BLE001
            trip["restore_error"] = f"{type(error).__name__}: {error}"
            restore_ok = False
        measurements.append(judges.measurement(f"configure({key}={other:g}) reads back", set_ok))
        measurements.append(judges.measurement(f"configure({key}={value:g}) restores the record", restore_ok))
        evidence["round_trips"][key] = trip
    return _from_answer("G3_config", judges.answer(measurements, evidence))


def gate_sign(hw: Any, folder: Any) -> dict:
    judges = _judges()
    from robot_msgs.control import verbs  # noqa: PLC0415

    names = tuple(hw.joint_names)
    specs = {spec.name: spec for spec in folder.flat().components}
    measurements, joints = [], {}
    for joint in names:
        speed, source = jog_speed(folder, joint)
        if speed is None:
            return _result("G4_sign", "NA", {"reason": f"{joint}: no datasheet speed to jog at ({source})"})
        hold = verbs.enable(hw)
        before = _hold(hw, hold, SETTLE_S)
        start, start_truth = _positions(before, names), _truth(before, names)
        verbs.jog(hw, joint, JOG_RAD, speed=speed)
        target = np.asarray(hold.position, dtype=float).copy()
        index = names.index(joint)
        target[index] = start[index] + JOG_RAD
        after = _hold(hw, _command(names, target), SETTLE_S)
        end, end_truth = _positions(after, names), _truth(after, names)
        read_delta = float(end[index] - start[index])
        if hw.simulated and start_truth is not None and end_truth is not None:
            truth_delta, truth_source = float(end_truth[index] - start_truth[index]), "GroundTruth (simulated)"
        else:
            truth_delta, truth_source = JOG_RAD, "the commanded step (no independent sensor on this backend)"
        sign = specs[joint].sign
        # the encoder's own step (servo frame) is the table's mapping undone: servo = sign * (joint - offset)
        judged = judges.judge_sign(sign * read_delta, truth_delta, sign)
        for item in judged["measurements"]:
            measurements.append({**item, "name": f"{joint}: {item['name']}"})
        measurements.append(judges.measurement(f"{joint}: joint-frame step > 0", read_delta, "rad", low=1e-6))
        joints[joint] = {"read_delta_deg": math.degrees(read_delta), "truth_delta_deg": math.degrees(truth_delta),
                         "truth": truth_source, "sign": sign, "speed": speed, "speed_source": source}
    return _from_answer("G4_sign", judges.answer(measurements, {"joints": joints, "jog_deg": math.degrees(JOG_RAD)}))


def gate_identity(hw: Any, folder: Any) -> dict:
    judges = _judges()
    from types import SimpleNamespace  # noqa: PLC0415

    from robot_msgs.control import CONTRACT_VERSION  # noqa: PLC0415

    flat = folder.flat()
    seen = hw.identity()
    measurements = [
        judges.measurement("contract", seen.get("contract") == CONTRACT_VERSION),
        judges.measurement("bus == folder", seen.get("bus") == flat.bus),
        judges.measurement("description_hash == folder content_hash", seen.get("description_hash") == folder.content_hash),
        judges.measurement("joints == folder components", sorted(seen.get("joints", {})) == sorted(c.name for c in flat.components)),
    ]
    boards = seen.get("boards") or {}
    for spec in flat.components:
        got = (seen.get("joints") or {}).get(spec.name) or {}
        want = {"can_id": spec.can_id, "sign": spec.sign, "offset_rad": spec.offset_rad}
        same = all(got.get(k) is not None and float(got[k]) == float(v) for k, v in want.items())
        measurements.append(judges.measurement(f"{spec.name}: can_id / sign / offset == folder", same))
        if spec.name in boards and spec.identity:
            station = SimpleNamespace(can_id=spec.can_id, board_uuid=spec.identity.get("uuid_prefix", ""),
                                      firmware=spec.identity.get("firmware"))
            board = {"can_id": got.get("can_id"), **dict(boards[spec.name])}
            for item in judges.judge_identity(station, board)["measurements"]:
                measurements.append({**item, "name": f"{spec.name}: {item['name']}"})
    evidence = {"identity": _plain(seen), "folder": {"bus": flat.bus, "content_hash": folder.content_hash},
                "boards": "reported" if boards else "not reported by this backend (a simulated board has no uuid / firmware)"}
    if _is_remote(hw):
        # the client was built: the core's fingerprint (robot, joints, the folder hash it serves) matched what this client claims
        claimed = hw.backend_config.description
        measurements.append(judges.measurement("remote: the core accepted the client's description fingerprint",
                                               claimed == folder.content_hash))
        evidence["remote_handshake"] = f"RemoteConfig(description={claimed}) accepted (like_keras description_fingerprint)"
    return _from_answer("G5_identity", judges.answer(measurements, evidence))


def gate_channels(hw: Any, folder: Any) -> dict:
    judges = _judges()
    from robot_msgs.control import verbs  # noqa: PLC0415

    at_build = hw.status()
    command = verbs.enable(hw)
    _hold(hw, command, 5 * hw.period_s)
    after = hw.status()
    record = hw.diagnostics()
    logs = hw.logs()
    measurements = [
        judges.measurement("status at build", at_build == "initialization"),
        judges.measurement("status after reads", after == "operational"),
        judges.measurement("diagnostics level", record.level == "ok"),
        judges.measurement("logs", len(logs), "records", low=1),
    ]
    evidence = {"status": [at_build, after], "diagnostics": {"level": record.level, "code": record.code, "message": record.message},
                "logs": [r.message for r in logs[-5:]]}
    return _from_answer("channels", judges.answer(measurements, evidence))


GATE_FUNCTIONS: dict[str, Callable[[Any, Any], dict]] = {
    "G1_rate": gate_rate, "G2_range": gate_range, "G3_config": gate_config, "G4_sign": gate_sign, "G5_identity": gate_identity,
    "channels": gate_channels,
}


def _plain(value: Any) -> Any:
    if isinstance(value, Mapping):
        return {str(k): _plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain(v) for v in value]
    return value if isinstance(value, (int, float, str, bool)) or value is None else str(value)


# ------------------------------------------------------------------------------------------------------------------- mutants


class _Wrapped:
    """A backend around hw.backend that changes one thing; everything else passes through (`__getattr__`)."""

    def __init__(self, hw: Any) -> None:
        self.inner, self.hw = hw.backend, hw
        self.simulated = self.inner.simulated

    @property
    def period_s(self) -> float:
        return float(self.inner.period_s)

    def read(self) -> Any:
        return self.inner.read()

    def write(self, command: Any, defines: Any = None) -> Any:
        return self.inner.write(command, defines)

    def close(self) -> None:
        close = getattr(self.inner, "close", None)
        if callable(close):
            close()

    def __getattr__(self, name: str) -> Any:
        return getattr(self.__dict__["inner"], name)


class _DropEvery(_Wrapped):
    n = 50

    def __init__(self, hw: Any) -> None:
        super().__init__(hw)
        self._writes = 0

    def write(self, command: Any, defines: Any = None) -> Any:
        self._writes += 1
        if self._writes % self.n == 0:  # one sample lost: the plant (or the core) moves on a tick nobody reads
            self.inner.write(command, defines)
            self.inner.read()
        return self.inner.write(command, defines)


class _Scaled(_Wrapped):
    factor = 1e3

    def read(self) -> Any:
        state = self.inner.read()
        changes = {name: np.asarray(getattr(state, name), dtype=float) * self.factor for name in ("position", "velocity", "effort")
                   if getattr(state, name) is not None}
        return state.replace(**changes)


class _LiveOffRecord(_Wrapped):
    def settings(self) -> dict[str, float]:
        inner = getattr(self.inner, "settings", None)
        live = dict(inner()) if callable(inner) else {}
        record = dict(self.hw.hardware.flat().settings)
        key = next(iter(record))
        live[key] = float(live.get(key, record[key])) * 0.5 + 1e-3  # the board runs another value than the record says
        return live


class _IgnoresConfigure(_Wrapped):
    def configure(self, **values: Any) -> None:
        return None  # accepted, applied nowhere: the read back must catch it


class _EncoderFlip(_Wrapped):
    def read(self) -> Any:
        state = self.inner.read()  # truth (an independent sensor) is left alone: only the encoder is flipped
        changes = {name: -np.asarray(getattr(state, name), dtype=float) for name in ("position", "velocity")
                   if getattr(state, name) is not None}
        return state.replace(**changes)


class _WrongCanId(_Wrapped):
    def identity(self) -> dict[str, Any]:
        inner = getattr(self.inner, "identity", None)
        found = dict(inner()) if callable(inner) else {}
        found["joints"] = {name: {"can_id": servo.can_id + 1, "sign": servo.sign, "offset_rad": servo.offset_rad}
                           for name, servo in self.hw.joints.joints.items()}
        return found


class mutants:  # noqa: N801  a namespace: conformance.mutants.<name>(hw) -> a broken backend
    """Each takes the built HardwareInterface and returns a backend broken the way one gate exists to catch."""

    drop_every_50th = _DropEvery
    scaled_beyond_range = _Scaled
    live_setting_off_record = _LiveOffRecord
    configure_ignores_value = _IgnoresConfigure
    encoder_sign_flip = _EncoderFlip
    wrong_can_id = _WrongCanId


__all__ = ["GATES", "REMOTE_CONFIGURE", "VERDICTS", "expected_failure", "folders", "jog_speed", "mutants", "run", "run_gate"]
