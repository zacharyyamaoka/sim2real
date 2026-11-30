"""The real CAN 11 board behind a robot_msgs HardwareInterface: a thin layer over the rack's OWN guarded board stack.

    hw = HardwareInterface.from_robot_description(rd, RealConfig(), config=pendulum.ROBOT_CONFIG)   # the rack owner, the bus free

WHY over bam_rack_twin.hardware and never a raw moteus opener (the coordinator's ruling on a Codex review, 2026-11-28): the bench's
real backend (like_keras examples/hw_backends, before its fix) took only the adapter's lock file and opened moteus itself, skipping
the rack's stock guard. This one opens the board exactly the way the rack's session runner does (bam_rack_twin.hardware.session.run),
every step its own, in its order, and nothing else:

0. the station record (bam_rack_twin.stations, the record the rack's tools read): an id the record does not hold is refused, and a
   retired station (``configcheck.refuse_retired``: CAN 4 and 21 were removed; an id may name another board now) is refused, before
   anything is opened; the board is named by the record's adapter serial, board uuid (controller_uuid_full), deployment and frame
   (`station_identity`), and a record that names no board uuid is refused (it cannot say WHICH board answers);
1. ``board.refuse_port`` (a device-free lane never opens a bus), the record's adapter for the CAN id (rackmap.port_of), which must be
   the device the RobotConfig names for the joint's bus (a config that disagrees with the record is refused);
2. ``board.hold_bus_lock`` on the station adapter's own lock (``bus_lock_for``: always a Path; on a tree with the real-open guard, ``open_real_fdcanusb`` then also requires this
   process to hold that lock or run inside a rackq lease, and no other process on the port);
3. ``configcheck.check_boards([can_id], frame_reference=True)``: the board's live config against the deployment record, and its frame
   against its last known frame (the admission; it records the frame pass), then ``board.require_frame_pass``;
4. ``session.open_session_transport`` (the one guarded, non-blocking transport), ``board._real_controller`` and ``board.Board`` (the
   port-holder check, the record's voltage window), all inside this backend's own event loop;
5. ``board.preflight(..., allow_holding=True)``: fault, voltage and mode before anything is written; a board found in its latched
   watchdog timeout (mode 11, left by the last session's final hold) is taken over (``board.take_over``: stop + hold), once.

Any failure on the way releases what was opened (transport, its reader task, the loop, the lock this backend took) and re-raises, so
a new instance can open at once. Every reply is checked before it is returned (ReadInvalid: empty, partial, non-finite, another
board's, out of order) and run past the stock abort guard (``board.abort_reason``: fault, watchdog, travel, overspeed), which holds and
raises GuardAbort. close() holds where the arm is (``board.hold_here``: a rack tool never ends limp) and is idempotent, with or without
a current event loop (Python 3.14 has none by default).

What it does NOT do: plan, check a step's limits or run a session (the rack runner's), or move anything in a test (tests use a fake
stack). Dry run stays the default one level up: twin.calibrate(on="real", hardware=RealConfig(...)) writes the submission and opens
nothing unless execute=True (sim2real.hardware.transport).
"""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
from robot_msgs.control import BackendUnavailable, ServoCommand, ServoState
from robot_msgs.std import Header

from .commands import capped, optional, servo_mode

# WHY 1 mrad in board radians: bam_rack_twin.hardware.frame_reference allows this
# for the board's 2^-16 revolution output register and its resting encoder PLL.
_DEFINE_READBACK_TOLERANCE_BOARD_RAD = 0.001


class ReadInvalid(RuntimeError):
    """A board reply that cannot be a sample of this joint: empty, partial, non-finite, another board's, or out of order."""


@dataclass(frozen=True)
class RealConfig:
    """How a real run happens. `travel_rad`: the stock travel guard around the opening position (default 3 deg: Zach's "hold in place,
    no motion beyond a few degrees" for a probe; a calibration tape names its own), `overspeed_rad_s` the stock overspeed guard
    (10-sample mean); `cap_nm` the board's torque cap when a command names none; `integral_scale` the moteus ilimit_scale sent (0 =
    the integral never acts unless asked: board.position's default); `period_s` the loop period the caller keeps.
    `allow_define` opts into assigning an encoder coordinate through the admitted board."""

    can_id: int = 11
    cap_nm: float = 3.0
    travel_rad: float = math.radians(3.0)
    overspeed_rad_s: float = 2.0
    integral_scale: float = 0.0
    period_s: float = 0.01
    lock_path: str | Path | None = None  # None = the station's adapter lock (board.rack_bus_lock) where the tree has one, else its BUS_LOCK

    allow_define: bool = False

    def build(self, rd: Any, config: Any, parameters: Any = None, *, stack: Any = None) -> RackBoardBackend:
        if parameters is not None:
            raise ValueError("RealConfig: the robot is the parameters; connect with parameters=None")
        if len(config.joints) != 1:
            raise BackendUnavailable(f"RealConfig drives one board; {config.name!r} has {list(config.joints.names)}")
        joint = config.joints.names[0]
        bus, can_id = config.joints.address(joint)
        if can_id != self.can_id:
            raise BackendUnavailable(f"RealConfig is for CAN {self.can_id}; {config.name!r} puts {joint} on CAN {can_id}")
        device = config.transport(bus) if bus is not None else None
        return RackBoardBackend(self, key=config.joints.key(joint), device=device, stack=stack or rack_stack())


def rack_stack() -> SimpleNamespace:
    """The rack's own modules (bam_rack_twin.hardware: board, configcheck, session, rackmap) and its station record (stations: the
    record every rack tool reads, BAM_RACK_TWIN_RECORD honoured)."""
    from bam_rack_twin import stations  # noqa: PLC0415
    from bam_rack_twin.hardware import board, configcheck, rackmap, session  # noqa: PLC0415

    record = Path(stations.DEFAULT_RECORD_PATH)

    def all_stations() -> dict[int, Any]:
        return {s.can_id: s for s in stations.load_stations(record)}

    return SimpleNamespace(board=board, configcheck=configcheck, session=session, rackmap=rackmap, stations=all_stations,
                           record_path=record, station=lambda can_id: all_stations()[can_id])


def station_identity(can_id: int, *, stack: Any = None) -> dict[str, Any]:
    """How every run and evidence record names the station: adapter serial, board uuid, deployment and frame (never the CAN id alone).

    WHY (Robot Activity, 2026-11-28): a CAN id is reused (CAN 11 on 0607623A has named the five-bar's J1 since 2026-11-10), so an id
    alone does not say which board answered. The values are the stock station record's (bam_rack_twin's deployment.json, which keys
    boards by uuid: ``controller_uuid_full``, else ``controller_uuid``); a field the record does not state is None, never guessed."""
    import json  # noqa: PLC0415

    stack = stack or rack_stack()
    record = Path(stack.record_path)
    document = json.loads(record.read_text(encoding="utf-8"))
    component = next((c for c in document.get("components", []) if c.get("type") == "moteus_servo" and c.get("can_id") == int(can_id)), None)
    if component is None:
        return {"can_id": int(can_id), "known": False, "deployment": document.get("id"), "record": str(record)}
    return {"can_id": int(can_id), "known": True, "station": component.get("id"), "adapter_serial": component.get("adapter_serial"),
            "board_uuid": component.get("controller_uuid_full") or component.get("controller_uuid"), "deployment": document.get("id"),
            "frame": component.get("frame"), "retired": component.get("retired"), "record": str(record)}


class RackBoardBackend:
    """One rack board as a HardwareBackend (module WHY). Servo-keyed, in the joint OUTPUT frame (the station's output_per_board)."""

    simulated = False

    def __init__(self, config: RealConfig, *, key: str, device: str | None, stack: Any) -> None:
        self.config, self.key, self.stack, self.period_s = config, key, stack, float(config.period_s)
        self._loop: asyncio.AbstractEventLoop | None = None
        self._transport = self.board = None
        self._took_lock = False
        self._closed = False
        b, can_id = stack.board, int(config.can_id)
        self._lock_path: Path | None = None  # set once the record names the adapter (below); _release() reads it
        # 0. the record first: an unknown or retired id is refused before anything is opened (nothing to clean up)
        stations = stack.stations()
        if can_id not in stations:
            raise b.Refused(f"REFUSED: CAN {can_id} is not in the station record {stack.record_path}; nothing was opened")
        stack.configcheck.refuse_retired([can_id], stations, stack.record_path)
        self.identity = station_identity(can_id, stack=stack)
        if not self.identity.get("board_uuid") or not self.identity.get("adapter_serial"):
            raise b.Refused(f"REFUSED: the station record {stack.record_path} names no board uuid / adapter for CAN {can_id}: it cannot say "
                            "which board would answer; nothing was opened")
        self._lock_path = bus_lock_for(config.lock_path, b, self.identity["adapter_serial"])
        try:
            refuse = getattr(b, "refuse_port", None)
            # WHY the record's adapter, named (2026-11-28): CAN 11 is also the five-bar's J1 on 0607623A, so on a tree whose records both
            # name it active the CAN id alone is refused (rackmap.refuse_ambiguous); the station record states the adapter, and
            # config_target(--adapter) refuses if that record puts the station on another one. A tree without config_target keeps port_of.
            target = getattr(stack.rackmap, "config_target", None)
            port = (target(can_id, self.identity["adapter_serial"], record_path=stack.record_path)[0] if callable(target)
                    else stack.rackmap.port_of(can_id))
            if callable(refuse):
                refuse(port)
            if device is not None and not _same_device(device, port):
                raise BackendUnavailable(f"the RobotConfig puts CAN {can_id} on {device}, the rack's record on {port}: refusing to guess")
            self.port = port
            station = stations[can_id]
            self._opb = float(station.output_per_board)
            pid = station.output_pid()
            self._kp_out, self._kd_out = float(pid.kp) / (2.0 * math.pi), float(pid.kd) / (2.0 * math.pi)
            held = getattr(b, "_lock_handles", {})
            self._took_lock = str(self._lock_path) not in held
            b.hold_bus_lock(self._lock_path)
            stack.configcheck.check_boards([can_id], port=port, lock_path=self._lock_path, frame_reference=True)
            b.require_frame_pass(port, can_id)
            self._loop = asyncio.new_event_loop()

            async def open_board():  # WHY inside the loop: moteus.Fdcanusb starts its reader task when it is built
                self._transport = stack.session.open_session_transport(port)
                controller = b._real_controller(can_id, port, transport=self._transport)
                return b.Board(can_id, port=port, controller=controller, lock_path=self._lock_path,
                               port_holders=b.find_other_port_holders, voltage_window=stack.rackmap.voltage_window_of(can_id))

            self.board = self._loop.run_until_complete(open_board())
            first = self._loop.run_until_complete(b.preflight(self.board, 0.0, "sim2real HardwareInterface", allow_holding=True))
            self._check(first, "preflight")
            if int(first["mode"]) == int(getattr(b, "MODE_TIMEOUT", 11)):
                # WHY take over (homing_agent run real1129b, CAN 11 2026-11-30 02:32Z): close() ends holding (a rack tool never
                # ends limp), so once the process exits the board's watchdog fires and LATCHES mode 11 until a stop. The next open's
                # preflight accepts mode 11 (allow_holding), and its first read then tripped the stock guard: "GuardAbort: CAN 11:
                # watchdog timeout (mode 11)" 5 s in, nothing moved. The rack's own runners clear that latch with board.take_over
                # (stop + hold where it is, the same few ms); so does this open, once, before the first read. A timeout DURING a run
                # still aborts: the guard is unchanged.
                first = self._check(self._loop.run_until_complete(b.take_over(self.board, self.config.cap_nm / self._opb)),
                                    "take over")
            self.home_rad = float(first["q"]) * self._opb
            self._frame_known = True
            self._speeds: list[float] = []
            self._last_stamp = -math.inf
            self._seq = 0
        except BaseException:
            self._release()
            raise

    # ------------------------------------------------------------------ replies

    def _check(self, reply: Any, what: str) -> dict[str, float]:
        """A reply that is a whole, finite sample, else ReadInvalid (never NaN positions or a fault=0 made up for a missing field)."""
        if not isinstance(reply, Mapping) or not reply:
            raise ReadInvalid(f"CAN {self.config.can_id} {what}: no reply ({reply!r})")
        missing = [k for k in ("q", "qd", "tau", "mode", "fault") if k not in reply]
        if missing:
            raise ReadInvalid(f"CAN {self.config.can_id} {what}: a partial reply, missing {missing}")
        bad = [k for k in ("q", "qd", "tau", "mode", "fault") if not math.isfinite(float(reply[k]))]
        if bad:
            raise ReadInvalid(f"CAN {self.config.can_id} {what}: non-finite {bad} in the reply")
        return dict(reply)

    def _open_or_raise(self) -> None:
        if self._closed or self._loop is None or self.board is None:
            raise RuntimeError(f"CAN {self.config.can_id}: the backend is closed")

    def _run(self, coroutine):
        self._open_or_raise()
        return self._loop.run_until_complete(coroutine)

    def _guard(self, reply: Mapping[str, float], *, home_rad: float | None = None) -> None:
        self._speeds.append(float(reply["qd"]))
        b = self.stack.board
        home = self.home_rad if home_rad is None else home_rad
        why = b.abort_reason(reply, self._speeds, home / self._opb, self.config.travel_rad / self._opb,
                             self.config.overspeed_rad_s / self._opb)
        if why is not None:
            try:
                self._run(b.hold_here(self.board, self.config.cap_nm / self._opb))
            finally:
                raise b.GuardAbort(f"CAN {self.config.can_id}: {why}; holding where it is")

    def _checked_reply(self, result: Any, operation: str) -> dict[str, float]:
        if result is None:
            raise ReadInvalid(f"CAN {self.config.can_id}: no reply to {operation}")
        source = getattr(result, "id", None)
        if source is not None and int(source) != int(self.config.can_id):
            raise ReadInvalid(f"CAN {self.config.can_id}: {operation} got a reply from board {source}, not this one")
        return self._check(self.board.unpack(result), operation)

    def _query(self) -> dict[str, float]:
        b = self.stack.board
        result = self._run(asyncio.wait_for(self.board.controller.query(), b.REPLY_TIMEOUT_S))
        return self._checked_reply(result, "query")

    def _require_known_frame(self) -> None:
        if not self._frame_known:
            raise ReadInvalid(f"CAN {self.config.can_id}: encoder frame unknown after an unconfirmed define")

    def read(self) -> ServoState:
        """One query, checked (ReadInvalid) and guarded (GuardAbort), in the joint output frame."""
        self._open_or_raise()
        self._require_known_frame()
        reply = self._query()
        stamp = time.monotonic()
        if stamp <= self._last_stamp:
            raise ReadInvalid(f"CAN {self.config.can_id}: a sample at {stamp} is not after the last ({self._last_stamp})")
        self._last_stamp = stamp
        self._guard(reply)
        self._seq += 1
        opb = self._opb
        return ServoState(name=(self.key,), position=np.array([reply["q"] * opb]), velocity=np.array([reply["qd"] * opb]),
                          effort=np.array([reply["tau"] / opb]), fault=np.array([int(reply["fault"])], dtype=np.int64),
                          voltage=np.array([float(reply.get("voltage", math.nan))]), seq=self._seq, header=Header(stamp=stamp))

    def _check_target(self, position: float, home: float) -> None:
        travel = abs(position - home)
        if travel > self.config.travel_rad:
            # WHY refused before it is sent: the stock travel guard reads replies; a target outside the window is not sent at all.
            raise self.stack.board.GuardAbort(
                f"CAN {self.config.can_id}: target {position:+.4f} rad is {travel:.4f} rad from where it opened, "
                f"past travel_rad {self.config.travel_rad:.4f}"
            )

    def _define(self, defines: Mapping[str, float], target: float | None) -> None:
        if not self.config.allow_define:
            raise BackendUnavailable("RealConfig refuses encoder defines unless allow_define=True")
        if set(defines) != {self.key} or not math.isfinite(value := float(defines[self.key])):
            raise ValueError(f"define must give one finite position for {self.key!r}")
        self._require_known_frame()
        before = self._query()
        self._guard(before)
        # WHY translate the opening reference: a new encoder label must not move the physical travel window.
        home = self.home_rad + (value - float(before["q"]) * self._opb)
        if target is not None:
            self._check_target(target, home)
        # A failed exchange can leave the encoder in either frame. Motion needs a confirmed frame.
        self._frame_known = False
        b = self.stack.board
        expected_board_rad = value / self._opb
        result = self._run(asyncio.wait_for(
            self.board.controller.set_output_exact(position=expected_board_rad / math.tau, query=True),
            b.REPLY_TIMEOUT_S,
        ))
        after = self._checked_reply(result, "define")
        self._guard(after, home_rad=home)
        readback = float(after["q"])
        if abs(readback - expected_board_rad) > _DEFINE_READBACK_TOLERANCE_BOARD_RAD:
            raise ReadInvalid(
                f"CAN {self.config.can_id}: define readback {readback:+.6f} board rad differs from "
                f"{expected_board_rad:+.6f} (tolerance {_DEFINE_READBACK_TOLERANCE_BOARD_RAD:g} board rad)"
            )
        self.home_rad = home
        self._frame_known = True

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        """Apply an opted-in encoder define, then send the command in the resulting frame."""
        self._open_or_raise()
        mode = servo_mode(command)
        if mode == "velocity":
            # WHY refused, before anything is sent: velocity mode on the rack is the rack runner's (bam_rack_twin.hardware, its own
            # measured-q window guard for velocity steps); this backend's travel guard checks a position target, and a velocity has none
            raise BackendUnavailable("the real backend sends position targets only; a velocity-mode command (position NaN) is the rack runner's")
        q = float(command.position[0])
        if defines:
            self._define(defines, q if mode == "position" else None)
        if mode == "stop":
            self._run(self.board.stop())
            return
        if mode == "brake":
            self._run(self.board.controller.set_brake())
            return
        self._require_known_frame()
        if not defines:
            self._check_target(q, self.home_rad)
        cap = capped(command, self.config.cap_nm)
        opb = self._opb
        reply = self._run(self.board.position(
            q / opb, optional(command.velocity) / opb, cap * opb,
            kp_scale=optional(command.stiffness, default=self._kp_out) / self._kp_out,
            kd_scale=optional(command.damping, default=self._kd_out) / self._kd_out,
            feedforward_nm=optional(command.feedforward_effort) * opb, ilimit_scale=float(self.config.integral_scale)))
        self._guard(self._check(reply, "position"))

    # ------------------------------------------------------------------ close

    def close(self) -> None:
        """Hold where it is, then release everything this backend opened. Idempotent; needs no current event loop."""
        if self._closed:
            return
        try:
            if self.board is not None and self._loop is not None and not self._loop.is_closed():
                self._loop.run_until_complete(self.stack.board.hold_here(self.board, self.config.cap_nm / self._opb))
        finally:
            self._release()

    def _release(self) -> None:
        self._closed = True
        loop, transport, board = self._loop, self._transport, self.board
        self._transport = self.board = None
        try:
            if board is not None:
                board.close()
            if transport is not None:
                close = getattr(transport, "close", None)
                if callable(close):
                    close()
        finally:
            try:
                if loop is not None and not loop.is_closed():
                    tasks = asyncio.all_tasks(loop)
                    for task in tasks:  # the transport's reader task: cancel it so the loop closes clean
                        task.cancel()

                    async def drain():  # WHY inside a coroutine: gather() with no current loop raises on Python 3.14
                        await asyncio.gather(*tasks, return_exceptions=True)

                    loop.run_until_complete(drain())
                    loop.close()
            finally:
                if self._took_lock:
                    self._took_lock = False
                    self.stack.board.release_bus_lock(self._lock_path)


def bus_lock_for(lock_path: str | Path | None, board: Any, adapter_serial: str) -> Path:
    """The bus lock this backend takes, ALWAYS a Path: the rack's board functions call ``.parent`` / ``.with_name`` on it.

    WHY a Path at this boundary (2026-11-28, attempt 1 on the real CAN 11): RealConfig(lock_path=<str>) reached board.hold_bus_lock
    as a str and crashed (``'str' object has no attribute 'parent'``) before the bus was opened.
    WHY the adapter's own lock by default (same day): the full arm's arm-hold holds the shared bus.lock for as long as it is powered,
    so a rack session that took it would wait on, or block, a different adapter's rig. A tree with per-adapter locks
    (``board.rack_bus_lock``, bam_ws fb236bb5f) names the record's adapter's lock (bus.272813EF.lock for CAN 11); a tree without one
    keeps its BUS_LOCK (which honours BAM_RACK_BUS_LOCK)."""

    if lock_path is not None:
        return Path(lock_path)
    per_adapter = getattr(board, "rack_bus_lock", None)
    if callable(per_adapter):
        return Path(per_adapter(adapter_serial))
    return Path(board.BUS_LOCK)


def _same_device(a: str, b: str) -> bool:
    import os  # noqa: PLC0415

    return a == b or os.path.realpath(a) == os.path.realpath(b)


__all__ = ["RackBoardBackend", "ReadInvalid", "RealConfig", "rack_stack", "station_identity"]
