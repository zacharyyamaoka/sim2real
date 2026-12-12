"""S6 (T1 T2) on the rack's four servo slots by fixture-free encoder replay of the current install's recorded plays.

The procedure is the CAN 16 bench rotor's (``/archive/datasets/bam_rig/servo_m2_sim/bench-recorded-pid-0xCAlj``: run_disconnected.py,
motion_fit.py, closed_integrator.c), each file checked against its SHA256 before use (``verify_procedure``), applied here to REAL plays:

- the replay plant is the procedure's own ``closed_trace`` (closed_integrator.c, compiled from the verified source into a cache folder;
  never the archive's prebuilt .so): a rotor and an output body through a gear gap and stiffness, Coulomb (tanh) + viscous friction,
  the board's PD on the encoder;
- each play is replayed on the command the board actually got, tick by tick: the run's as-sent columns (t_cmd, q_cmd, qd_cmd, ff_cmd;
  pendulum_twin.as_sent's WHY: a send-time run's plan columns keep the tick's plan, not what went out) where it logged them, else the
  plan columns; the position target advanced at the commanded velocity, the feed-forward torque, the run's kp / kd scales and torque
  cap, all at the station's own board gains of record and its drive (the November twin's torque_scale);
- the twin is fitted the procedure's way (motion_fit.fit_motion: the 7 parameters, its start grid, bounds and least squares), from the
  station's November twin (``pendulum_acceptance.station(slot)``) on a seed's draw of HELD-OUT-split plays only;
- T1: the rack against itself, the median pairwise RMS of the tracking error over each same-input repeat group (one round's rung: same
  commands, same gains), pooled over the groups; T2: the median twin error over the same plays, pooled the same way, over the floor;
  each rung is a dataset class (T2's per-class limit).

WHY repeats recorded after the twin's adoption only (judge_held_out's rule: every scored play after the freeze): the November twins were
hand-fitted on rounds 1-6 repeat plays (each twin_json's fit.runs), so an earlier repeat group is not held out from the prior.
WHY round 0 never: the as-found 4 A / 8 A boards (not the current install's power config).
WHY no fixture credit: T5 (gear stiffness / gap) and T6 (known-mass drive gain) need output-side or known-mass evidence; here they read
not_run with the reason, so S6 is partial at best.

Replay limits, said in every answer: the board's position integrator (ki; CAN 12 / 13 run ki 16000 with ilimit 0.8 N.m) is not in the
procedure's integrator, and the board's PD runs at CONTROL_DT here (the firmware's loop is faster).
"""

from __future__ import annotations

import ctypes
import dataclasses
import hashlib
import json
import math
import subprocess
import time
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

PROCEDURE_DIR = Path("/archive/datasets/bam_rig/servo_m2_sim/bench-recorded-pid-0xCAlj")
# The coordinator's SHA256s (2026-12-12): the procedure is used only when every file matches
PROCEDURE_SHA256 = {
    "run_disconnected.py": "7ee0279ed71e7eedb967e6f94931d7318bdf620b9b6cda742f52249a2fdfaec1",
    "motion_fit.py": "345ee1282d955f0f30bff144c5d3160d18c228f1638cc727142ba4d9c8a936bd",
    "closed_integrator.c": "ecf87529a1f388486cf8f49a3de05a685ec493f3d00578662bfbfbd7c8ce26cb",
}
CACHE = Path("~/.cache/sim2real/rack_servo_replay").expanduser()
DATA_ROOT = Path("/archive/datasets/bam_rig/onedof_2026-11-15")
ROUNDS = tuple(range(1, 10))  # round 0 excluded: the as-found 4 A / 8 A boards
DT = 5e-5  # plant step (the gear spring at 1280 N.m/rad on a 1e-4 kg.m^2 output body stays well inside the step's stability)
CONTROL_DT = 2.5e-4  # board PD step here (4 kHz); the 100 Hz commands are advanced between ticks at their commanded velocity
STOP_CLEARANCE_RAD = 0.05  # a hardstop station's play that comes this close to a stop of record is not replayed (no stop in the plant)
FLOOR_REPEATS = 5  # T1's minimum (cards.servo_gates.FLOOR_REPEATS): a group with fewer cannot make a floor, so it is not scored
TRAIN_PLAYS = 4  # held-out-split plays per seed's fit (the procedure fits on a few tapes: CAN 16 used two motion tapes)
OUTPUT_SHARE = 0.1  # the fit's starting output body: this share of the station's inertia and of its friction (no output body on record)
T5_NOT_RUN = "no gear stiffness on record; the D405 can't resolve it (sim2real 2eeead4)"
T6_NOT_RUN = "no non-fixture drive-gain measurement on record (fixture-based measurements earn no credit)"
LIMITS = ("the board's position integrator (ki, ilimit) is not in the procedure's integrator; CAN 12 and CAN 13 run ki 16000 with "
          "ilimit 0.8 N.m", f"the board's PD runs at {CONTROL_DT * 1e3:g} ms here; the firmware's loop is faster",
          "the fitted gap and stiffness are effective, encoder-only values: nothing here measures them (T5 not_run)")


class ProcedureMismatch(RuntimeError):
    """A procedure file is missing or does not hash to its SHA256 of record: the procedure answers nothing."""


def verify_procedure(folder: Path = PROCEDURE_DIR, expected: Mapping[str, str] = PROCEDURE_SHA256) -> dict[str, str]:
    """{name: sha256} of every procedure file, each checked against `expected`; raises ProcedureMismatch otherwise."""
    found = {}
    for name, sha in expected.items():
        path = Path(folder) / name
        try:
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError as error:
            raise ProcedureMismatch(f"{path}: {error}") from error
        if digest != sha:
            raise ProcedureMismatch(f"{path}: sha256 {digest}, not the procedure's {sha}")
        found[name] = digest
    return found


def build_integrator(folder: Path = PROCEDURE_DIR, cache: Path = CACHE) -> Callable[..., None]:
    """The procedure's closed_trace, compiled from the VERIFIED closed_integrator.c (copied into `cache` first: what is compiled is the
    file that was hashed). The archive's prebuilt .so is never loaded: nothing pins its bytes."""
    verify_procedure(folder)
    source = (Path(folder) / "closed_integrator.c").read_bytes()
    sha = hashlib.sha256(source).hexdigest()
    if sha != PROCEDURE_SHA256["closed_integrator.c"]:
        raise ProcedureMismatch(f"closed_integrator.c changed while it was read ({sha})")
    where = Path(cache) / sha[:16]
    library = where / "closed_integrator.so"
    if not library.is_file():
        where.mkdir(parents=True, exist_ok=True)
        (where / "closed_integrator.c").write_bytes(source)
        subprocess.run(["cc", "-O2", "-shared", "-fPIC", "-o", str(library), str(where / "closed_integrator.c"), "-lm"], check=True,
                       capture_output=True)
    lib = ctypes.CDLL(str(library))
    arr = np.ctypeslib.ndpointer(dtype=np.float64, ndim=1, flags="C_CONTIGUOUS")
    lib.closed_trace.argtypes = [arr, arr, ctypes.c_size_t, ctypes.c_double, ctypes.c_int, arr, ctypes.c_double, ctypes.c_double,
                                 ctypes.c_double, arr]
    lib.closed_trace.restype = None
    return lib.closed_trace


# =========================================================================== the recorded plays
@dataclass(frozen=True)
class Play:
    """One board's part of one recorded run: the commands it got (per 100 Hz tick, as sent) and what its encoder read; the plan's target
    (q_target, on the tick clock) is the floor's ruler, the sent command (t_cmd, q_cmd, qd_cmd, ff_cmd) is what the replay plays."""

    round: int
    session: str
    file: str
    split: str  # "repeat" | "held_out"
    trajectory: str  # the plan's trajectory name (same name + same session = same input)
    rung: str  # "f0.2" ... "f1"
    start_utc: float  # the session's start
    t: np.ndarray
    q: np.ndarray
    q_target: np.ndarray
    qd_target: np.ndarray
    ff_nm: np.ndarray
    t_cmd: np.ndarray
    q_cmd: np.ndarray
    qd_cmd: np.ndarray
    ff_cmd: np.ndarray
    as_sent: bool  # the run logged its sent commands (else the plan columns are what was sent)
    kp_scale: float
    kd_scale: float
    cap_nm: float
    tape_tick: int

    @property
    def tracking_error(self) -> np.ndarray:
        return self.q - self.q_target


def _board_gains_match(gains: Mapping[str, Any] | None, config: Mapping[str, float]) -> bool:
    if not gains:
        return False
    return all(abs(float(gains.get(key, math.nan)) - float(config[key])) <= 1e-9 * max(1.0, abs(float(config[key])))
               for key in ("servo.pid_position.kp", "servo.pid_position.ki", "servo.pid_position.kd") if key in config)


_PLAYS: dict[tuple, tuple[list, dict]] = {}


def load_plays(st: Any, root: Path = DATA_ROOT, rounds: Iterable[int] = ROUNDS, *,
               stops_board_rad: Sequence[float | None] | None = None) -> tuple[list[Play], dict[str, int]]:
    """load_plays_uncached, kept per process (the archive is a slow disk; every seed and every control reads the same plays)."""
    stops = None if stops_board_rad is None else tuple(stops_board_rad)
    key = (st.can_id, tuple(sorted(st.config.items())), stops, str(root), tuple(rounds))
    if key not in _PLAYS:
        _PLAYS[key] = load_plays_uncached(st, root, key[-1], stops_board_rad=stops)
    plays, excluded = _PLAYS[key]
    return list(plays), dict(excluded)


def load_plays_uncached(st: Any, root: Path = DATA_ROOT, rounds: Iterable[int] = ROUNDS, *,
                        stops_board_rad: Sequence[float | None] | None = None) -> tuple[list[Play], dict[str, int]]:
    """Every complete, fault-free play of station `st` (a pendulum_acceptance.Station) in `rounds`, and {why excluded: count}.

    Kept: a samples / samples_multi step of a complete session step whose board outcome is complete, mode never 1 (fault) and fault 0
    throughout, the board's gains as recorded in the run = the station's config of record, a feed-forward column on record, and (a
    hardstop station) the whole play at least STOP_CLEARANCE_RAD from every stop of record, in the BOARD frame the encoder reports:
    `stops_board_rad` (the frozen twin's stops_board_rad). WHY given and never derived (a first real run, 2026-12-12): CAN 13's joint
    frame has an origin (-0.2185 rad board), so sign x its joint stops put the bolt at board 0.0 and excluded 259 good plays."""
    cid = str(st.can_id)
    if stops_board_rad is None:
        raise ValueError(f"{st.slot}: the stops in the board frame are needed (stops_board_rad); joint stops need the frame's origin")
    stops_board = list(stops_board_rad)
    plays: list[Play] = []
    excluded: dict[str, int] = {}

    def skip(why: str) -> None:
        excluded[why] = excluded.get(why, 0) + 1

    for number in rounds:
        for session_path in sorted((Path(root) / f"round{number}" / "real").glob("*/session.json")):
            session = json.loads(session_path.read_text())
            base = session_path.parent
            for step in session.get("steps", []):
                can_ids = [str(c) for c in (step.get("can_ids") or [step.get("can_id")])]
                schedule = step.get("schedule") or {}
                split = schedule.get("split")
                if step.get("kind") not in ("samples", "samples_multi") or not step.get("files"):
                    if split in ("repeat", "held_out") and (cid in can_ids or f"can{cid}_" in str(schedule.get("trajectory", ""))):
                        # round 1's waypoints plays: the board's own trajectory, no per-tick command or feed-forward on record
                        skip(f"a {step.get('kind')} play: no per-tick command on record to replay")
                    continue
                if cid not in can_ids:
                    continue
                if split not in ("repeat", "held_out"):
                    skip("not a ladder play (no repeat / held_out split)")
                    continue
                if step.get("status") != "complete" or (step.get("boards") or {}).get(cid, "complete") != "complete":
                    skip("step not complete")
                    continue
                npz = next((f for f in step["files"] if f.endswith(".npz")), None)
                if npz is None:
                    skip("no run file")
                    continue
                meta = json.loads((base / npz).with_suffix(".json").read_text())
                data = np.load(base / npz)
                suffix = f"_can{cid}" if f"q_can{cid}" in data.files else ""
                if suffix == "" and len(can_ids) > 1:
                    skip("no columns for this board")
                    continue
                board = (meta.get("boards") or {}).get(cid, meta)
                gains = (meta.get("gains") or {}).get(cid)
                if f"ff_nm{suffix}" not in data.files:
                    skip("no feed-forward column: the command the board got is not on record")
                    continue
                if not _board_gains_match(gains, st.config):
                    skip("board gains in the run are not the station's config of record")
                    continue
                mode, fault = data[f"mode{suffix}"], data[f"fault{suffix}"]
                if np.any(fault[1:] != 0) or np.any(mode == 1) or board.get("outcome", "complete") != "complete":
                    skip("a fault or a non-complete board outcome during the play")
                    continue
                q = np.asarray(data[f"q{suffix}"], dtype=float)
                if any(s is not None and np.min(np.abs(q - s)) < STOP_CLEARANCE_RAD for s in stops_board):
                    skip(f"within {STOP_CLEARANCE_RAD} rad of a stop of record (the replay plant has no stop)")
                    continue
                plan = (np.asarray(data["t"], dtype=float), np.asarray(data[f"q_target{suffix}"], dtype=float),
                        np.asarray(data[f"qd_target{suffix}"], dtype=float), np.nan_to_num(np.asarray(data[f"ff_nm{suffix}"], dtype=float)))
                sent = plan
                if f"q_cmd{suffix}" in data.files:
                    columns = [np.asarray(data[f"{k}{suffix}"], dtype=float) for k in ("t_cmd", "q_cmd", "qd_cmd", "ff_cmd")]
                    # a row without a sent command (NaN) plays as logged (pendulum_twin.as_sent)
                    sent = tuple(np.where(np.isfinite(c), c, p) for c, p in zip(columns, plan))
                trajectory = str(schedule.get("trajectory", ""))
                part = next((p for p in trajectory.split("+") if p.startswith(f"can{cid}_")), trajectory)
                rung = next((w for w in part.split("_") if w.startswith("f") and w[1:].replace(".", "").isdigit()), "")
                plays.append(Play(
                    round=number, session=str(base), file=str(base / npz), split=split, trajectory=part, rung=rung,
                    start_utc=float(session["start_wall"]), t=plan[0], q=q, q_target=plan[1], qd_target=plan[2], ff_nm=plan[3],
                    t_cmd=sent[0], q_cmd=sent[1], qd_cmd=sent[2], ff_cmd=sent[3], as_sent=sent is not plan,
                    kp_scale=float(board.get("kp_scale", 1.0)),
                    kd_scale=float(board.get("kd_scale", 1.0)), cap_nm=float(board["cap_nm"]), tape_tick=int(meta.get("tape_tick") or 0)))
    return plays, excluded


def repeat_groups(plays: Sequence[Play], *, after_utc: float | None) -> tuple[list[list[Play]], int]:
    """Same-input repeat groups (one session's trajectory: same commands, same gains) with at least FLOOR_REPEATS plays, recorded after
    `after_utc` (the twin's adoption); and how many groups were left out for predating it (a short group is dropped silently: its
    count is in load_plays' exclusions or the session's own faults)."""
    groups: dict[tuple[str, str], list[Play]] = {}
    for play in plays:
        if play.split == "repeat":
            groups.setdefault((play.session, play.trajectory), []).append(play)
    kept, early = [], 0
    for group in groups.values():
        if after_utc is not None and min(p.start_utc for p in group) <= after_utc:
            early += 1
        elif len(group) >= FLOOR_REPEATS:
            kept.append(group)
    return kept, early


# =========================================================================== the replay
@dataclass(frozen=True)
class ReplayTwin:
    """The procedure's 7 parameters (closed_trace's p, in its order) and where they came from."""

    rotor_inertia_kg_m2: float
    output_inertia_kg_m2: float
    rotor_coulomb_nm: float
    output_coulomb_nm: float
    viscous_nm_s_rad: float
    gap_rad: float
    stiffness_nm_rad: float
    source: str = ""

    def p(self) -> np.ndarray:
        return np.array([self.rotor_inertia_kg_m2, self.output_inertia_kg_m2, self.rotor_coulomb_nm, self.output_coulomb_nm,
                         self.viscous_nm_s_rad, self.gap_rad, self.stiffness_nm_rad], dtype=float)

    def with_friction(self, scale: float) -> "ReplayTwin":
        """Every friction term (rotor Coulomb, output bearing, viscous) times `scale`: S6's injected fault at 4."""
        return dataclasses.replace(self, rotor_coulomb_nm=self.rotor_coulomb_nm * scale, output_coulomb_nm=self.output_coulomb_nm * scale,
                                   viscous_nm_s_rad=self.viscous_nm_s_rad * scale, source=f"{self.source}; friction x{scale:g}")


@dataclass(frozen=True)
class Drive:
    """The station's board and drive as the replay applies them: gains of record (N.m/rad at the output) and the drive's torque scale."""

    kp_nm_rad: float
    kd_nm_s_rad: float
    torque_scale: float

    @classmethod
    def of(cls, st: Any) -> "Drive":
        return cls(st.kp_nm_rad, st.kd_nm_s_rad, float(getattr(st, "torque_scale", None) or 1.0))


@dataclass
class Commands:
    """One play's board command on the replay's control grid, in the play's own frame (its first encoder reading is 0)."""

    position: np.ndarray  # the target advanced at its velocity between ticks, with the feed-forward folded in (exact for a PD)
    velocity: np.ndarray
    kp: float
    kd: float
    cap: float
    rows: np.ndarray  # the control step each recorded row reads at
    q0: float


def commands(play: Play, drive: Drive) -> Commands:
    """The board's command at each CONTROL_DT step: the latest sent command (at its send time) advanced at its velocity (the board
    integrates the commanded velocity between commands), its feed-forward folded into the position (kp (x + ff / kp - q) = kp (x - q)
    + ff), the run's kp / kd scales on the station's gains, the drive's torque scale on the whole effort and on the run's torque cap.
    The encoder is read at each row's own stamp (t)."""
    origin = float(min(play.t[0], play.t_cmd[0]))
    t, sent = play.t - origin, play.t_cmd - origin
    rows = np.round(t / CONTROL_DT).astype(int)
    steps = int(max(rows.max(), math.floor(sent[-1] / CONTROL_DT))) + 1  # the grid reaches every recorded row
    grid = np.arange(steps) * CONTROL_DT
    order = np.argsort(sent, kind="stable")
    tick = order[np.clip(np.searchsorted(sent[order], grid, side="right") - 1, 0, len(sent) - 1)]
    kp_board = drive.kp_nm_rad * play.kp_scale
    q0 = float(play.q[0])
    position = play.q_cmd[tick] + play.qd_cmd[tick] * np.maximum(grid - sent[tick], 0.0) + play.ff_cmd[tick] / kp_board - q0
    return Commands(np.ascontiguousarray(position), np.ascontiguousarray(play.qd_cmd[tick].astype(float)),
                    kp_board * drive.torque_scale, drive.kd_nm_s_rad * play.kd_scale * drive.torque_scale,
                    play.cap_nm * drive.torque_scale, rows, q0)


def replay(trace: Callable[..., None], twin: ReplayTwin, cmd: Commands) -> np.ndarray:
    """The twin's encoder at the play's recorded rows (absolute frame)."""
    encoder = np.empty_like(cmd.position)
    trace(twin.p(), cmd.position, len(encoder), DT, round(CONTROL_DT / DT), cmd.velocity, cmd.kp, cmd.kd, cmd.cap, encoder)
    return encoder[cmd.rows] + cmd.q0


# =========================================================================== T1 / T2
def _rms(x: np.ndarray) -> float:
    return float(np.sqrt(np.mean(np.square(x))))


def score(trace: Callable[..., None], twin: ReplayTwin, groups: Sequence[Sequence[Play]], drive: Drive) -> dict[str, Any]:
    """T1 / T2 facts over the repeat groups, mrad. Per group (same input): floor = median pairwise RMS of the tracking errors on the
    tape rows, twin = median over its plays of RMS(twin - encoder) on the same rows (bench_rotor_m2.replay_score's two medians). Pooled
    over groups as the RMS of each; each rung's pooled ratio is a dataset class."""
    rows = []
    for group in groups:
        tape = max(p.tape_tick for p in group)
        n = min(len(p.q) for p in group)
        errors = [p.tracking_error[tape:n] for p in group]
        pairs = [_rms(errors[i] - errors[k]) for i in range(len(errors)) for k in range(i + 1, len(errors))]
        twins = [_rms(replay(trace, twin, commands(p, drive))[tape:n] - p.q[tape:n]) for p in group]
        rows.append({"round": group[0].round, "trajectory": group[0].trajectory, "rung": group[0].rung, "repeats": len(group),
                     "floor_mrad": 1e3 * float(np.median(pairs)), "twin_mrad": 1e3 * float(np.median(twins))})
    if not rows:
        return {"floor": None, "twin_mrad": None, "groups": [], "class_ratio": {}}
    floor = float(np.sqrt(np.mean([r["floor_mrad"] ** 2 for r in rows])))
    twin_mrad = float(np.sqrt(np.mean([r["twin_mrad"] ** 2 for r in rows])))
    classes = {}
    for rung in sorted({r["rung"] for r in rows}):
        mine = [r for r in rows if r["rung"] == rung]
        classes[rung] = math.sqrt(np.mean([r["twin_mrad"] ** 2 for r in mine])) / math.sqrt(np.mean([r["floor_mrad"] ** 2 for r in mine]))
    return {"floor": {"kind": "repeats", "repeats": min(r["repeats"] for r in rows), "mrad": floor, "groups": len(rows)},
            "twin_mrad": twin_mrad, "class_ratio": classes, "groups": rows}


# =========================================================================== the fit (motion_fit.fit_motion on recorded commands)
def prior_of(st: Any) -> ReplayTwin:
    """The fit's start: the station's November twin (station(slot): inertia, LuGre Coulomb, viscous), its output body OUTPUT_SHARE of
    each, and the procedure's own gap / stiffness start (15 arcmin, 64 N.m/rad): no gear term of record for these stations."""
    inertia, friction = float(st.inertia_kg_m2), float(st.coulomb_nm)
    return ReplayTwin(inertia * (1 - OUTPUT_SHARE), inertia * OUTPUT_SHARE, friction * (1 - OUTPUT_SHARE), friction * OUTPUT_SHARE,
                      max(float(st.damping_nm_s_rad), 1e-4), math.radians(15 / 60), 64.0,
                      source=f"prior: station {st.slot} ({Path(st.twin_json).stem if st.twin_json else 'no twin_json'})")


def fit(trace: Callable[..., None], prior: ReplayTwin, training: Sequence[Play], drive: Drive) -> tuple[ReplayTwin, float]:
    """motion_fit.fit_motion's fit on recorded commands: the same 7 log-parameters (total inertia, output share, total friction, bearing,
    viscous, gap, stiffness), the same start grid and bounds, three least-squares polishes of the best starts. The residual is the
    replay minus the encoder on every recorded row (the procedure's [::4] of a 1 kHz trace is 250 Hz; the rows here are 100 Hz)."""
    from scipy.optimize import least_squares  # noqa: PLC0415

    data = [(commands(p, drive), p.q) for p in training]
    total = prior.rotor_inertia_kg_m2 + prior.output_inertia_kg_m2
    friction = prior.rotor_coulomb_nm + prior.output_coulomb_nm
    out_guess, bearing_guess = prior.output_inertia_kg_m2, prior.output_coulomb_nm
    initial = np.array([total, out_guess, friction, bearing_guess, prior.viscous_nm_s_rad, prior.gap_rad, prior.stiffness_nm_rad])

    def unpack(point: np.ndarray) -> ReplayTwin:
        mass, out, fc, bearing, visc, gap, stiff = initial * np.exp(point)
        return ReplayTwin(mass - out, out, fc - bearing, bearing, visc, gap, stiff)

    size = sum(len(q) for _, q in data)

    def residual(point: np.ndarray) -> np.ndarray:
        twin = unpack(point)
        if np.min(twin.p()) <= 0:
            return np.full(size, 1e3)
        return np.concatenate([replay(trace, twin, cmd) - q for cmd, q in data])

    def loss(point: np.ndarray) -> float:
        r = residual(point)
        return float(r @ r) if np.all(np.isfinite(r)) else 1e8

    starts = []
    for share in (.6, 1., 1.6, 2.):
        for gap in (.25, 1., 2.):
            for stiff in (.25, 1., 4., 16.):
                point = np.log([1., share, 1., 1., 1., gap, stiff])
                starts.append((loss(point), point))

    def jac(point: np.ndarray) -> np.ndarray:
        delta = .002
        return np.column_stack([(residual(point + axis * delta) - residual(point - axis * delta)) / (2 * delta) for axis in np.eye(7)])

    limits = (np.log([.75, .25, .6, .2, .02, .05, .1]),
              np.log([1.25, min(4., .7 * total / out_guess), 1.5, min(5., .55 * friction / bearing_guess), 10., 4., 20.]))
    candidates = []
    for _, start in sorted(starts, key=lambda r: r[0])[:3]:
        result = least_squares(residual, np.clip(start, limits[0], limits[1]), jac=jac, bounds=limits, max_nfev=28)
        candidates.append((loss(result.x), result.x))
    best, point = min(candidates, key=lambda c: c[0])
    twin = dataclasses.replace(unpack(point), source=f"fitted (motion_fit's recipe) on {len(training)} held-out-split plays from {prior.source}")
    return twin, math.sqrt(best / size)


# =========================================================================== S6 for one station
def unit_s6(st: Any, seeds: Sequence[int], *, friction_scale: float = 1.0, root: Path = DATA_ROOT, rounds: Iterable[int] = ROUNDS,
            adopted_utc: float | None = None, stops_board_rad: Sequence[float | None] | None = None,
            trace: Callable[..., None] | None = None, procedure: Path = PROCEDURE_DIR) -> dict[str, Any]:
    """Every seed's T1 / T2 facts for station `st`: the procedure verified, the station's plays loaded, per seed a fit on TRAIN_PLAYS
    held-out-split plays drawn by the seed, then the repeat groups recorded after `adopted_utc` scored (the twin's friction x
    `friction_scale`: 4 is S6's injected fault). Each seed also scores its twin at friction x4 (the must-fail control's ratio)."""
    hashes = verify_procedure(procedure)
    trace = trace or build_integrator(procedure)
    drive = Drive.of(st)
    started = time.time()
    plays, excluded = load_plays(st, root, rounds, stops_board_rad=stops_board_rad)
    groups, early = repeat_groups(plays, after_utc=adopted_utc)
    training_pool = [p for p in plays if p.split == "held_out"]
    base = {"procedure": {"folder": str(procedure), "sha256": hashes}, "station": st.slot, "can_id": st.can_id, "unit": st.unit,
            "board_uuid": getattr(st, "board_uuid_full", None) or st.board_uuid, "twin_json": st.twin_json,
            "drive": dataclasses.asdict(drive), "config": dict(st.config), "stops_rad": list(st.stops_rad),
            "stops_board_rad": None if stops_board_rad is None else list(stops_board_rad),
            "plays": len(plays), "excluded": excluded, "repeat_groups": len(groups), "repeat_groups_before_adoption": early,
            "adopted_utc": adopted_utc, "rounds": list(rounds), "limits": list(LIMITS), "friction_scale": friction_scale}
    if not groups:
        return {**base, "reason": "no same-input repeat group recorded after the twin's adoption", "per_seed": []}
    if len(training_pool) < TRAIN_PLAYS:
        return {**base, "reason": f"{len(training_pool)} held-out-split plays, the fit needs {TRAIN_PLAYS}", "per_seed": []}
    prior = prior_of(st)
    per_seed = []
    for seed in seeds:
        rng = np.random.default_rng(156000 + int(seed))
        training = [training_pool[i] for i in sorted(rng.choice(len(training_pool), TRAIN_PLAYS, replace=False))]
        twin, training_rms = fit(trace, prior, training, drive)
        scored = twin.with_friction(friction_scale) if friction_scale != 1.0 else twin
        facts = score(trace, scored, groups, drive)
        x4 = score(trace, twin.with_friction(4.0), groups, drive)
        per_seed.append({"seed": int(seed), "training": [f"{p.file}#{p.trajectory}" for p in training],
                         "training_rms_mrad": 1e3 * training_rms, "twin": dataclasses.asdict(scored), "facts": facts,
                         "ratio": facts["twin_mrad"] / facts["floor"]["mrad"],
                         "friction_x4_ratio": x4["twin_mrad"] / x4["floor"]["mrad"]})
    return {**base, "per_seed": per_seed, "took_s": round(time.time() - started, 1)}


__all__ = ["CONTROL_DT", "DATA_ROOT", "DT", "Drive", "FLOOR_REPEATS", "load_plays_uncached", "LIMITS", "PROCEDURE_DIR", "PROCEDURE_SHA256", "Play", "ProcedureMismatch",
           "ReplayTwin", "ROUNDS", "STOP_CLEARANCE_RAD", "T5_NOT_RUN", "T6_NOT_RUN", "build_integrator", "commands", "fit", "load_plays",
           "prior_of", "repeat_groups", "replay", "score", "unit_s6", "verify_procedure"]
