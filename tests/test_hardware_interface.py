"""Every call sim2real makes to a robot goes through one robot_msgs HardwareInterface (2026-11-28).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src:/home/bam/like_keras/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q -p no:cacheprovider /home/bam/sim2real/tests/test_hardware_interface.py

Zach (Daily Note 2026-11-28): "completely agreed sim2real should be using the same hardware interface... actually all the code should
be... sim2real first connects to it with a nominal robottwin then [calibrates]... So you get like a HardwareInterface to a Particular
Deployment... we are connecting to something real, we need to be concrete not abstract."

What is held here, with no hardware (nothing opens /dev or a bus: the real backend runs on a fake rack stack):
- the MuJoCo backend replays a tape bit-for-bit as bam_rack_twin's Replayer did (the equivalence the golden test rests on);
- simulate() through the HardwareInterface equals the direct MuJoCo release it replaced;
- connect: a nominal and a fitted twin connect to the same deployment with different values, composed, never written into rd;
- swapping ONLY the backend config (MuJoCo -> analytical -> a core attached over like_keras) runs the same calibrate code;
- the real path: dry run by default (nothing built), a HardwareTransport plays a whole submission through a connected interface and
  ingest() reads every planned run back; the real backend wraps the rack's own guard stack in its order, refuses invalid replies,
  cleans up a half-built instance, closes idempotently with no event loop, and honours ServoCommand.mode (the JCC compat rule).
The full calibrate on each backend is SIM2REAL_SLOW=1.
"""

from __future__ import annotations

import asyncio
import dataclasses
import math
import os
import sys
import uuid
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

pytest.importorskip("bam_rack_twin", reason="the pendulum oracle runs under bam_rack_twin's venv (sysid's runtime)")
pytest.importorskip("mujoco", reason="the MuJoCo backend needs the sim extra")

from robot_msgs.control import BackendConfig, HardwareInterface, ServoCommand  # noqa: E402

import sim2real  # noqa: E402
from sim2real.hardware import AnalyticalConfig, KinematicConfig, MujocoConfig, ReadInvalid, RealConfig, RemoteConfig, pendulum  # noqa: E402
from sim2real.hardware.real import RackBoardBackend  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
SLOW = os.environ.get("SIM2REAL_SLOW") == "1"
JCC_STOP = dict(position=np.array([np.nan]), max_effort=np.zeros(1), mode=("stop",))  # a Joint Command Controller stop tick


def _pipeline():
    from sim2real.twin import _sysid

    sysid_describe, oracle, _, _ = _sysid()
    return oracle.example_module("pendulum_can11"), sysid_describe.load("pendulum_can11")


@pytest.fixture(scope="module")
def tracer():
    module, d = _pipeline()
    plan = module.plan(d)
    return SimpleNamespace(module=module, d=d, plan=plan, station=module._rack()[2])


@pytest.fixture(scope="module")
def twin():
    return sim2real.examples.pendulum_can11(workers=2)


# --- the seam: the MuJoCo backend IS the replay, row for row --------------------------------------------------------------------------


def test_mujoco_backend_replays_bit_for_bit_as_the_replayer(tracer):
    """Two train runs (kp 1 and kp 0.25) on the hidden truth: every channel identical to bam_rack_twin's budget.Replayer."""
    from bam_rack_twin.budget import Replayer

    from sim2real.hardware.tape import replay_runs

    m = tracer.module
    runs = m.synthetic_runs(tracer.d, tracer.plan, [r for r in tracer.plan.train if r["run"].startswith("gravity-s900/fb/kp")][:2])
    truth = m.RealWorld(tracer.d).twin()
    old = Replayer(runs, m.JOINT, tracer.station.output_pid(), m.SCENES, 1, 0.0).replays({"truth": truth}, sorted(runs))
    new = replay_runs(runs, {"truth": truth}, joint=m.JOINT, pid=tracer.station.output_pid(), workers=1)
    assert set(old) == set(new)
    for key in old:
        for channel in ("t", "q", "qd", "tau", "mode", "q_link"):
            assert np.array_equal(getattr(old[key], channel), getattr(new[key], channel)), (key, channel)


def test_mujoco_replay_preserves_recorded_cap_and_watchdog(tracer, tmp_path):
    from bam_rack_twin.budget import Replayer
    from bam_rack_twin.twin import MODE_TIMEOUT

    from sim2real.hardware.tape import replay_runs

    module = tracer.module
    [run] = module.synthetic_runs(tracer.d, tracer.plan, tracer.plan.train[:1]).values()
    semantics = dataclasses.replace(run.run.semantics, watchdog_timeout_s=0.03, maximum_torque_board_nm=11.0)
    times = run.t.copy()
    times[-1] += 0.10
    run = dataclasses.replace(
        run, run=dataclasses.replace(run.run, semantics=semantics), t=times,
        q_target=np.full_like(run.q_target, run.q[0] + 0.5), maximum_torque_nm=11.0,
    )
    runs = {"long_gap": run}
    twins = {"truth": module.RealWorld(tracer.d).twin()}
    pid = tracer.station.output_pid()
    old = Replayer(runs, module.JOINT, pid, tmp_path, 1, 0.0).replays(twins, sorted(runs))[("truth", "long_gap")]
    new = replay_runs(runs, twins, joint=module.JOINT, pid=pid, workers=1,
                      scene_dir=tmp_path)[("truth", "long_gap")]

    assert np.max(np.abs(old.tau)) > 4.0
    assert old.mode[-1] == MODE_TIMEOUT
    for channel in ("t", "q", "qd", "tau", "mode", "q_link"):
        np.testing.assert_array_equal(getattr(new, channel), getattr(old, channel), err_msg=channel)


def test_the_pipeline_replays_through_a_hardware_interface(tracer, monkeypatch):
    """sysid's pipeline.replay (the world, eval's rungs, the friction polish, drift, preflight all call it) builds HardwareInterfaces."""
    built = []
    original = HardwareInterface.from_robot_description.__func__

    def spy(cls, rd, backend, **kw):
        built.append(type(backend).__name__)
        return original(cls, rd, backend, **kw)

    monkeypatch.setattr(HardwareInterface, "from_robot_description", classmethod(spy))
    m = tracer.module
    runs = m.synthetic_runs(tracer.d, tracer.plan, tracer.plan.train[:1])
    out = m.replay(runs, {"nominal": m.twin(m.nominal_values(tracer.d), "nominal")}, workers=1)
    assert built == ["MujocoConfig"] and len(out) == 1


def test_simulate_through_the_hardware_interface_equals_the_direct_release(twin):
    """simulate() now drives MjcfConfig with stops; the trajectory is the old direct mj_step loop's, sample for sample."""
    import mujoco

    sim = twin.simulate(seconds=1.0, offset_rad=0.3)
    servo = twin.runner.typed()
    model = mujoco.MjModel.from_xml_path(str(twin.runner.description.model))
    data = mujoco.MjData(model)
    joint = servo.binds["joint"]
    address = model.joint(joint).qposadr[0]
    data.qpos[address] = float(servo.parameters["gravity_bottom_rad"]) + 0.3
    mujoco.mj_forward(model, data)
    every, steps, q = max(1, round(1.0 / (200.0 * model.opt.timestep))), round(1.0 / model.opt.timestep), []
    for k in range(steps + 1):
        if k % every == 0:
            q.append(data.qpos[address])
        if k < steps:
            mujoco.mj_step(model, data)
    assert np.array_equal(sim.trajectory.positions[:, 0], np.asarray(q))


# --- connect: generate, connect, calibrate --------------------------------------------------------------------------------------------


def test_explicit_bus_voltage_observation_tracks_simulated_state_and_missing_samples(twin):
    def observe(truth):
        assert truth.name == ("can11_hinge",)
        tick = round(truth.header.stamp / 0.01)
        if tick <= 1:
            return 23.8 + tick / 10
        return {2: None, 3: float("nan"), 4: 49.2}[tick]

    with twin.connect(MujocoConfig()) as unconfigured:
        assert unconfigured.read().voltage is None
    with twin.connect(MujocoConfig(bus_voltage_observer=observe)) as hw:
        stop = ServoCommand(name=hw.joint_names, **JCC_STOP)
        observed = []
        for tick in range(5):
            first, again = hw.read(), hw.read()
            assert again.header.stamp == first.header.stamp
            if first.voltage is None:
                assert again.voltage is None
                observed.append(None)
            else:
                assert np.array_equal(first.voltage, again.voltage)
                observed.append(float(first.voltage[0]))
            hw.write(stop)
    assert observed[:2] == pytest.approx([23.8, 23.9])
    assert observed[2:] == [None, None, 49.2]


def test_connect_a_nominal_and_a_calibrated_twin_to_one_deployment(twin):
    from sim2real.hardware.mujoco import RackTwinBackend

    for config in (MujocoConfig(), AnalyticalConfig(), KinematicConfig()):
        assert isinstance(config, BackendConfig)
    nominal = twin.connect(MujocoConfig())
    moved = twin.with_values({"can11": {"gravity_nm": sim2real.twin.Value(6.5, "N.m")}})
    calibrated = moved.connect(MujocoConfig())
    try:
        assert (nominal.name, nominal.config, nominal.joint_names) == ("pendulum_can11", pendulum.ROBOT_CONFIG, ("can11_hinge",))
        assert isinstance(nominal.backend, RackTwinBackend) and nominal.simulated
        assert nominal.backend.twin.parameters.gravity_nm == pytest.approx(float(twin.parameters["can11"]["gravity_nm"]))
        assert calibrated.backend.twin.parameters.gravity_nm == pytest.approx(6.5)
        assert float(twin.parameters["can11"]["gravity_nm"]) != 6.5  # composed, never written back
        state = nominal.read()
        assert state.truth is not None and state.truth.meta["board_mode"] == 0.0  # stopped until a command latches (the nominal twin is rigid: no gap)
    finally:
        nominal.close()
        calibrated.close()


# --- the backend swap: only the config changes ----------------------------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class SimCoreConfig:
    """A sim core served on like_keras's attach socket, reached through RemoteConfig: the HardwareInterface the calibration drives is
    an AttachedBackend; the core owns the plant (`inner`)."""

    inner: object

    def for_run(self, *, initial_rad, period_s):
        return SimCoreConfig(self.inner.for_run(initial_rad=initial_rad, period_s=period_s))

    def build(self, rd, config, parameters=None):
        from like_keras.hardware_interface import serve_hardware_interface

        core = HardwareInterface.from_robot_description(rd, self.inner, config=config, parameters=parameters)
        dep = serve_hardware_interface(core, f"s2r_{uuid.uuid4().hex[:10]}")
        dep.start()
        try:
            remote = RemoteConfig(dep.describe()["attach"]["socket"]).build(rd, config)
        except BaseException:
            dep.stop()
            core.close()
            raise
        return _Served(remote, dep, core)


class _Served:
    def __init__(self, remote, dep, core):
        self.remote, self.dep, self.core = remote, dep, core
        self.simulated, self.period_s = remote.simulated, remote.period_s
        self._primed = False

    def read(self):
        if not self._primed:
            # WHY primed (like_keras a6201f9; examples/hw_backends/serve_core.py): a stepped core publishes its first state once, at its
            # first tick, so a client that attached after it reads the core's own interface for the opening sample
            self._primed = True
            return self.core.read().replace(name=tuple(self.core.joints.key(n) for n in self.core.joint_names), truth=None)
        return self.remote.read()

    def write(self, command, defines=None):
        return self.remote.write(command, defines)

    def close(self):
        try:
            self.remote.close()
        finally:
            self.dep.stop()
            self.core.close()


def _like_keras():
    pytest.importorskip("like_keras.hardware_interface", reason="like_keras on the path (PYTHONPATH=/home/bam/like_keras/src)")


@pytest.mark.parametrize("world", [None, AnalyticalConfig(), "attached"], ids=["mujoco", "analytical", "attached-sim-core"])
def test_swapping_only_the_backend_config_runs_the_same_measure_code(tracer, world):
    """The calibrate code's world (pipeline RealWorld.measure, what calibrate(on='sim') calls) on three backends: the same function,
    the same plan rows, only RealWorld.hardware differs; each backend answers with its own physics."""
    if world == "attached":
        _like_keras()
        world = SimCoreConfig(AnalyticalConfig())
    m = tracer.module
    plan = dataclasses.replace(tracer.plan, train=tracer.plan.train[:2], held_out=tracer.plan.held_out[:1])
    real = m.RealWorld(tracer.d, workers=1)
    real.hardware = world
    measured = real.measure(plan)
    assert sorted(measured.train) == sorted(r["run"] for r in plan.train) and len(measured.held_out) == 1
    for data in measured.train.values():
        assert np.isfinite(data.output.q).all() and data.output.q.size == data.output.t.size
    first = measured.train[plan.train[0]["run"]].output.q
    _swap_results.setdefault("q", []).append(first.copy())
    if len(_swap_results["q"]) == 3:  # the analytical plant and the attached analytical core agree; MuJoCo (gap, Stribeck) differs
        mujoco_q, analytical_q, attached_q = _swap_results["q"]
        assert np.max(np.abs(analytical_q - attached_q)) < 1e-9
        assert np.max(np.abs(mujoco_q - analytical_q)) > 1e-4


_swap_results: dict[str, list] = {}


@pytest.mark.skipif(not SLOW, reason="three full sealed calibrations (~10 min each): SIM2REAL_SLOW=1")
@pytest.mark.parametrize("world", [None, AnalyticalConfig(), "attached"], ids=["mujoco", "analytical", "attached-sim-core"])
def test_swapping_only_the_backend_config_runs_the_same_calibrate(world):
    if world == "attached":
        _like_keras()
        world = SimCoreConfig(AnalyticalConfig())
    twin = sim2real.examples.pendulum_can11(workers=6)
    fitted = twin.calibrate(on="sim", truth="sealed", **({} if world is None else {"hardware": world}))
    assert fitted.runner.state["world_backend"] == ("MujocoConfig" if world is None else type(world).__name__)
    assert set(fitted.values_) and fitted.plan_ is not None
    print(world, fitted.summary(), flush=True)


# --- the real path, without hardware ---------------------------------------------------------------------------------------------------


class Refused(SystemExit):
    pass


class GuardAbort(RuntimeError):
    pass


class FakeRack:
    """The slice of bam_rack_twin.hardware a RackBoardBackend uses, recording every call; nothing opens a device."""

    BUS_LOCK = Path("/nonexistent/bus.lock")  # a Path, as bam_rack_twin's: a str default once hid RealConfig's str lock_path
    REPLY_TIMEOUT_S = 0.5

    MODE_TIMEOUT = 11

    def __init__(self, *, fail_at: str | None = None, replies=None, uuid: str | None = "e68d08fb-bc19-4e80-9d59-26e1c9624cde",
                 latched: bool = False):
        import json
        import tempfile

        self.calls: list[str] = []
        # `latched`: the board sits in mode 11 (its watchdog fired after the last session ended holding), as stock moteus keeps it
        # until a stop; every default reply says so until set_stop / take_over clears it
        self.latched = latched
        record = {"schema": "bam-deployment/1", "id": "one-dof-test-rack", "components": [
            {"id": "can11", "type": "moteus_servo", "can_id": 11, "adapter_serial": "272813EF",
             "frame": {"board_frame": "output", "output_per_board": 1.0}, **({"controller_uuid_full": uuid} if uuid else {})},
            {"id": "can4", "type": "moteus_servo", "can_id": 4, "adapter_serial": "0607623A", "controller_uuid": "192551cb",
             "retired": {"since_utc": "2026-11-10T18:00:22Z", "reason": "its board is the five-bar's J2"}}]}
        handle = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
        json.dump(record, handle)
        handle.close()
        self.record_path = handle.name
        self.fail_at = fail_at
        self.replies = list(replies or [])
        self._lock_handles: dict[str, object] = {}
        self.lock_args: list[tuple[str, object]] = []
        self.transports: list[FakeTransport] = []
        self.Refused, self.GuardAbort = Refused, GuardAbort
        stack = self

        class Board:
            def __init__(self, can_id, *, port, controller, lock_path, port_holders, voltage_window):
                stack._lock_arg("Board", lock_path)
                stack._step("Board")
                self.can_id, self.controller = can_id, controller

            def unpack(self, result):
                return result.values

            async def position(self, q, qd, cap, **kw):
                stack.calls.append(f"position q={q:+.4f} cap={cap:g} " + " ".join(f"{k}={v:g}" for k, v in sorted(kw.items())))
                return stack._reply()

            async def stop(self):
                stack.calls.append("set_stop")
                stack.latched = False

            def close(self):
                stack.calls.append("board.close")

        self.Board = Board

    def _step(self, name):
        self.calls.append(name)
        if self.fail_at == name:
            raise Refused(f"REFUSED (fake): {name}")

    def _reply(self):
        if self.replies:
            return self.replies.pop(0)
        return {"q": 0.1, "qd": 0.0, "tau": 0.0, "mode": 11.0 if self.latched else 10.0, "fault": 0.0, "voltage": 36.0}

    # board
    def refuse_port(self, port):
        self._step("refuse_port")

    def _lock_arg(self, who, path):
        """The real board's lock functions call ``path.parent`` / ``path.with_name``: a str crashed attempt 1 (2026-11-28)."""
        if not isinstance(path, Path):
            raise AttributeError(f"{who}: lock_path {path!r} is a {type(path).__name__}, not a Path ('str' object has no attribute 'parent')")
        self.lock_args.append((who, path))

    def hold_bus_lock(self, path):
        self._lock_arg("hold_bus_lock", path)
        self._step("hold_bus_lock")
        self._lock_handles[str(path)] = object()

    def release_bus_lock(self, path):
        self._lock_arg("release_bus_lock", path)
        self.calls.append("release_bus_lock")
        self._lock_handles.pop(str(path), None)

    def require_frame_pass(self, port, can_id):
        self._step("require_frame_pass")

    def _real_controller(self, can_id, port, transport):
        self._step("controller")
        stack = self

        class Controller:
            async def query(self):
                reply = stack._reply()
                return None if reply is None else SimpleNamespace(id=reply.pop("id", can_id), values=reply)

            async def set_brake(self):
                stack.calls.append("set_brake")

        return Controller()

    def find_other_port_holders(self, port):
        return []

    async def preflight(self, board, countdown_s, what, *, allow_holding=False):
        self._step("preflight")
        return self._reply()

    async def hold_here(self, board, cap_nm):
        self.calls.append("hold_here")
        return self._reply()

    async def take_over(self, board, cap_nm):
        """board.take_over: a mode-11 board is stopped, then held where it is, in the same few ms."""
        self.calls.append("take_over")
        self.latched = False
        return self._reply()

    def abort_reason(self, reply, speeds, q0, travel_rad, overspeed_rad_s):
        if int(reply["mode"]) == self.MODE_TIMEOUT:  # the stock guard's watchdog rule (board.abort_reason)
            return "watchdog timeout (mode 11)"
        return "travel guard" if abs(reply["q"] - q0) > travel_rad else None

    # configcheck / session / rackmap
    def check_boards(self, can_ids, *, port, lock_path, frame_reference):
        self._lock_arg("check_boards", lock_path)
        self._step("check_boards")

    def open_session_transport(self, port):
        self._step("open_transport")
        transport = FakeTransport(asyncio.get_running_loop())
        self.transports.append(transport)
        self.calls.append("transport_open")
        return transport

    def port_of(self, can_id):
        return pendulum.DEVICE

    def voltage_window_of(self, can_id):
        return (30.0, 45.0)

    def stations(self):
        def station(retired=None):
            return SimpleNamespace(output_per_board=1.0, retired=retired, output_pid=lambda: SimpleNamespace(kp=200.0, kd=4.0))

        return {11: station(), 4: station({"since_utc": "2026-11-10T18:00:22Z", "reason": "its board is the five-bar's J2"})}

    def refuse_retired(self, can_ids, stations, record_path):
        """configcheck.refuse_retired's rule: a retired station refuses before the bus is read."""
        self.calls.append("refuse_retired")
        retired = [c for c in can_ids if stations[c].retired]
        if retired:
            raise Refused(f"REFUSED: CAN {retired} is a retired station in {record_path}")

    def stack(self):
        return SimpleNamespace(board=self, configcheck=self, session=self, rackmap=self, stations=self.stations,
                               record_path=self.record_path)


class FakeTransport:
    """Starts a reader task in its loop when built, as moteus.Fdcanusb does."""

    def __init__(self, loop):
        self.reader = loop.create_task(asyncio.sleep(3600))
        self.closed = False

    def close(self):
        self.closed = True


def _open(rack, **config):
    return RealConfig(**config).build(None, pendulum.ROBOT_CONFIG, stack=rack.stack())


def test_real_backend_opens_through_the_stock_guard_in_its_order():
    rack = FakeRack()
    backend = _open(rack)
    assert rack.calls == ["refuse_retired", "refuse_port", "hold_bus_lock", "check_boards", "require_frame_pass", "open_transport", "transport_open",
                          "controller", "Board", "preflight"]
    assert not backend.simulated and backend.home_rad == pytest.approx(0.1)
    # named by adapter serial, board uuid, deployment and frame (never the CAN id alone)
    assert {k: backend.identity[k] for k in ("adapter_serial", "board_uuid", "deployment", "station")} == {
        "adapter_serial": "272813EF", "board_uuid": "e68d08fb-bc19-4e80-9d59-26e1c9624cde", "deployment": "one-dof-test-rack", "station": "can11"}
    assert backend.identity["frame"] == {"board_frame": "output", "output_per_board": 1.0}
    hw = HardwareInterface(pendulum.ROBOT_CONFIG.joints, backend=backend)
    assert hw.read().truth is None  # real: never a truth
    hw.close()
    assert rack.calls[-3:] == ["hold_here", "board.close", "release_bus_lock"]  # a rack tool ends holding, never limp
    assert rack.transports[0].closed and rack.transports[0].reader.cancelled()


@pytest.mark.parametrize("can_id, match", [(4, "retired station"), (99, "not in the station record")])
def test_a_retired_or_unknown_id_is_refused_before_anything_opens(can_id, match):
    """CAN 4 and 21 were removed from the rack (their boards are the five-bar's J2 and C1): the stock retired-station refusal still
    refuses through the HardwareInterface wrapper, before the lock, the port or a transport."""
    from robot_msgs.control import JointTable, Servo
    from robot_msgs.robot import RobotConfig

    rack = FakeRack()
    config = RobotConfig.for_hardware("x", JointTable(bus=pendulum.BUS, joints={"j": Servo(can_id=can_id)}), {pendulum.BUS: pendulum.DEVICE})
    with pytest.raises(Refused, match=match):
        RealConfig(can_id=can_id).build(None, config, stack=rack.stack())
    assert not {"hold_bus_lock", "open_transport", "refuse_port", "check_boards"} & set(rack.calls) and rack.transports == []


def test_a_record_that_names_no_board_uuid_is_refused():
    rack = FakeRack(uuid=None)
    with pytest.raises(Refused, match="no board uuid"):
        _open(rack)
    assert "hold_bus_lock" not in rack.calls


def test_real_backend_refuses_a_config_that_disagrees_with_the_record():
    rack = FakeRack()
    other = pendulum.ROBOT_CONFIG.with_components(transports=pendulum.ROBOT_CONFIG.transports.replace(buses={pendulum.BUS: "/dev/ttyACM9"}))
    with pytest.raises(Exception, match="refusing to guess"):
        RealConfig().build(None, other, stack=rack.stack())
    assert "hold_bus_lock" not in rack.calls


@pytest.mark.parametrize("stage", ["hold_bus_lock", "check_boards", "require_frame_pass", "open_transport", "controller", "Board", "preflight"])
def test_a_constructor_that_fails_partway_releases_everything_and_a_new_one_opens(stage):
    rack = FakeRack(fail_at=stage)
    with pytest.raises(Refused):
        _open(rack)
    assert rack.calls[-1] == "release_bus_lock" and rack._lock_handles == {}
    assert all(t.closed and t.reader.cancelled() for t in rack.transports)
    rack.fail_at = None
    rack.calls.clear()
    backend = _open(rack)  # opens at once afterwards
    backend.close()


@pytest.mark.parametrize("reply, match", [
    ({}, "no reply"),
    ({"q": 0.1, "qd": 0.0}, "partial"),
    ({"q": math.nan, "qd": 0.0, "tau": 0.0, "mode": 10.0, "fault": 0.0}, "non-finite"),
], ids=["empty", "partial", "nan"])
@pytest.mark.parametrize("at", ["open", "read"])
def test_an_empty_or_partial_reply_raises_never_nan_or_fault_zero(reply, match, at):
    rack = FakeRack(replies=[dict(reply)] if at == "open" else [])
    if at == "open":
        with pytest.raises(ReadInvalid, match=match):
            _open(rack)
        assert rack.calls[-1] == "release_bus_lock" and all(t.closed for t in rack.transports)
        _open(rack).close()  # and a new one opens at once
        return
    backend = _open(rack)
    rack.replies = [dict(reply)]
    with pytest.raises(ReadInvalid, match=match):
        backend.read()
    backend.close()


def test_a_reply_from_another_board_or_out_of_order_raises(monkeypatch):
    rack = FakeRack()
    backend = _open(rack)
    rack.replies = [{"q": 0.1, "qd": 0.0, "tau": 0.0, "mode": 10.0, "fault": 0.0, "id": 12}]
    with pytest.raises(ReadInvalid, match="board 12"):
        backend.read()
    backend.read()
    import sim2real.hardware.real as real_module

    monkeypatch.setattr(real_module.time, "monotonic", lambda: 0.0)  # a sample not after the last one
    with pytest.raises(ReadInvalid, match="not after the last"):
        backend.read()
    monkeypatch.undo()
    backend.close()


def test_close_is_idempotent_and_needs_no_current_event_loop():
    rack = FakeRack()
    backend = _open(rack)
    asyncio.set_event_loop(None)
    backend.close()
    backend.close()
    assert rack.calls.count("release_bus_lock") == 1 and rack.calls.count("hold_here") == 1
    with pytest.raises(RuntimeError, match="closed"):
        backend.read()


def test_real_backend_honours_servo_mode_and_the_cap():
    rack = FakeRack()
    hw = HardwareInterface(pendulum.ROBOT_CONFIG.joints, backend=_open(rack, cap_nm=3.0))
    name = ("can11_hinge",)
    hw.write(ServoCommand(name=name, **JCC_STOP))
    hw.write(ServoCommand(name=name, position=np.array([0.1]), mode=("brake",)))
    hw.write(ServoCommand(name=name, position=np.array([np.nan])))                       # non-finite position: a stop
    hw.write(ServoCommand(name=name, position=np.array([0.1]), max_effort=np.zeros(1)))  # max_effort 0: a stop
    hw.write(ServoCommand(name=name, position=np.array([0.11]), max_effort=np.array([1.5])))
    hw.write(ServoCommand(name=name, position=np.array([0.11]), max_effort=np.array([9.0])))
    moves = [c for c in rack.calls if c.startswith(("set_", "position"))]
    assert moves[:4] == ["set_stop", "set_brake", "set_stop", "set_stop"]
    assert moves[4].startswith("position q=+0.1100 cap=1.5") and moves[5].startswith("position q=+0.1100 cap=3")
    with pytest.raises(GuardAbort, match="past travel_rad"):  # never sent: outside the window around where it opened
        hw.write(ServoCommand(name=name, position=np.array([0.1 + math.radians(4.0)])))
    hw.close()


def test_sim_backends_honour_servo_mode_and_a_stop_never_puts_nan_in_the_state(twin):
    for config in (MujocoConfig(), AnalyticalConfig(), KinematicConfig()):
        with twin.connect(config) as hw:
            state = hw.read()
            hw.write(ServoCommand(name=state.name, position=np.array(state.position) + 0.05, velocity=np.zeros(1)))
            hw.write(ServoCommand(name=state.name, **JCC_STOP))
            after = hw.read()
            assert np.isfinite(after.position).all() and np.isfinite(after.velocity).all() and np.isfinite(after.effort).all(), config
            hw.write(ServoCommand(name=state.name, position=np.array(state.position), mode=("brake",)))
            assert np.isfinite(hw.read().position).all()
    with twin.connect(KinematicConfig()) as hw:
        hw.write(ServoCommand(name=("can11_hinge",), position=np.array([0.2]), max_effort=np.zeros(1)))  # max_effort 0: a stop
        assert float(hw.read().position[0]) == 0.0


def test_calibrate_on_real_is_a_dry_run_by_default_and_opens_nothing(twin, tmp_path):
    from sim2real.real import RunsPending

    @dataclasses.dataclass(frozen=True)
    class NeverOpen:
        def build(self, rd, config, parameters=None):
            raise AssertionError("a dry run built the hardware")

    with pytest.raises(RunsPending) as pending:
        twin.calibrate(on="real", hardware=NeverOpen(), out=tmp_path / "sub", callbacks=[])
    assert (tmp_path / "sub" / "submission.json").is_file() and (tmp_path / "sub" / "dry_run.json").is_file()
    assert "execute=True" in pending.value.commands[0]
    with pytest.raises(ValueError, match="not both"):
        twin.calibrate(on="real", hardware=NeverOpen(), transport=object(), out=tmp_path / "x")


def test_a_hardware_transport_plays_a_whole_submission_through_one_interface_and_ingest_reads_it(twin, tmp_path):
    """The real path end to end up to the fit, on a kinematic loopback: plan, emit, play every run through ONE HardwareInterface
    (approach, tape), write the rack's files, ingest them back: every planned run returns, stamped, with its link angle."""
    from sim2real import real

    module, d = _pipeline()
    plan = module.plan(d)
    planned = real.planned_runs(plan)
    submission = real.emit("pendulum_can11", plan, tmp_path / "sub", can_id=11, joint="can11_hinge")
    with twin.connect(KinematicConfig()) as hw:
        transport = real.HardwareTransport(hw, tmp_path / "sub", execute=True)
        recording = transport.play(submission)
        assert transport.connected is hw
    got = real.ingest(recording, submission, station=module._rack()[2], module=module)
    assert got.received == len(submission.runs) == len(planned) and not got.missing
    import json

    session = json.loads((recording.folders[0] / "session.json").read_text())
    assert session["backend"] == "KinematicConfig" and session["simulated"] is True
    # every run and the session name the station by adapter, board uuid, deployment and frame, from the stock record
    identity = session["station"]
    assert set(identity) >= {"adapter_serial", "board_uuid", "deployment", "frame", "can_id"} and identity["deployment"] == "one-dof-test-rack"
    run_meta = json.loads(next((recording.folders[0] / "runs").glob("*.json")).read_text())
    assert run_meta["station"] == identity


@pytest.mark.skipif(not SLOW, reason="the real path's whole calibrate on a MuJoCo robot stand-in (~15 min): SIM2REAL_SLOW=1")
def test_calibrate_on_real_through_a_hardware_interface_fits(tmp_path):
    """calibrate(on='real', hardware=<a HardwareInterface>, execute=True): one continuous MuJoCo robot at the hidden truth (no reset
    between runs), played, ingested and fitted by the real backend's own loop."""
    twin = sim2real.examples.pendulum_can11(workers=6)
    module, d = _pipeline()
    truth = module.RealWorld(d).twin()
    hw = HardwareInterface.from_robot_description(None, MujocoConfig(), config=pendulum.ROBOT_CONFIG, parameters=truth)
    fitted = twin.calibrate(on="real", hardware=hw, out=tmp_path / "sub", execute=True, callbacks=[])
    hw.close()
    print(fitted.summary(), flush=True)
    assert fitted.values_ and fitted.submission_ is not None


def test_real_backend_takes_a_str_lock_path_as_a_path_at_the_boundary():
    """Attempt 1 on the real CAN 11 (2026-11-28) crashed in board.hold_bus_lock: RealConfig(lock_path=<str>) reached it as a str. The
    boundary (RackBoardBackend) turns it into a Path once, and every lock function gets that Path."""
    rack = FakeRack()
    backend = _open(rack, lock_path="/home/bam/.cache/rack-commissioning/bus.272813EF.lock")
    backend.close()
    want = Path("/home/bam/.cache/rack-commissioning/bus.272813EF.lock")
    assert [who for who, _ in rack.lock_args] == ["hold_bus_lock", "check_boards", "Board", "release_bus_lock"]
    assert all(path == want and isinstance(path, Path) for _, path in rack.lock_args)


def test_real_backend_defaults_to_the_adapters_own_lock_when_the_tree_has_one():
    """lock_path None on a tree with per-adapter locks (board.rack_bus_lock, bam_ws fb236bb5f): the lock of the adapter the station record
    names (bus.272813EF.lock for CAN 11), never the shared bus.lock the full arm's arm-hold holds while powered. A tree without
    rack_bus_lock keeps its BUS_LOCK."""
    rack = FakeRack()
    rack.rack_bus_lock = lambda serial: Path(f"/locks/bus.{serial}.lock")
    _open(rack).close()
    assert {path for _, path in rack.lock_args} == {Path("/locks/bus.272813EF.lock")}
    plain = FakeRack()
    _open(plain).close()
    assert {path for _, path in plain.lock_args} == {Path("/nonexistent/bus.lock")}


def test_real_backend_names_the_records_adapter_explicitly_when_the_tree_can():
    """CAN 11 is also the five-bar's J1 on 0607623A, so the CAN id alone is refused (rackmap.port_of -> refuse_ambiguous) once main's record
    has the pendulum active on 272813EF (2026-11-28). The backend names the adapter the station record states (config_target(can_id,
    adapter, record_path=...), the --adapter path, which fails closed when that record puts the station elsewhere)."""
    rack = FakeRack()
    asked = []

    def port_of(can_id):
        raise Refused(f"REFUSED: CAN {can_id} is an active station in more than one record")

    def config_target(can_id, adapter=None, record_path=None, records_dir=None):
        asked.append((can_id, adapter, str(record_path)))
        return pendulum.DEVICE, Path(record_path)

    rack.port_of, rack.config_target = port_of, config_target
    _open(rack).close()
    assert asked == [(11, "272813EF", rack.record_path)]


def test_a_board_left_in_its_watchdog_timeout_is_taken_over_at_open_not_aborted_on_the_first_read():
    """WHY (homing_agent run real1129b, CAN 11 2026-11-30 02:32Z): run real1129a's close() held the pendulum (a rack tool ends
    holding), the process exited, the board's 0.25 s watchdog fired and latched mode 11. 20 s later real1129b's preflight accepted
    mode 11 (allow_holding) and the very first read tripped the stock guard: "GuardAbort: CAN 11: watchdog timeout (mode 11)". The
    rack's own runners clear that latch with board.take_over (stop + hold, the same few ms); so does this backend's open, now."""
    rack = FakeRack(latched=True)
    backend = _open(rack)
    assert rack.calls[-2:] == ["preflight", "take_over"]
    hw = HardwareInterface(pendulum.ROBOT_CONFIG.joints, backend=backend)
    state = hw.read()  # was GuardAbort
    assert float(state.position[0]) == pytest.approx(0.1)
    hw.close()


def test_a_board_that_opens_stopped_or_holding_is_not_taken_over():
    rack = FakeRack()
    _open(rack).close()
    assert "take_over" not in rack.calls and "set_stop" not in rack.calls


def test_a_watchdog_timeout_during_a_run_still_aborts():
    """The take-over is an open-time rule only: a board that times out mid-run (a missed feed) still trips the guard."""
    rack = FakeRack()
    hw = HardwareInterface(pendulum.ROBOT_CONFIG.joints, backend=_open(rack))
    rack.latched = True
    with pytest.raises(GuardAbort, match="watchdog timeout"):
        hw.read()
    hw.close()
