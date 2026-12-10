"""A hardware folder's backends: its `HARDWARE.backends` key -> a sim2real BackendConfig, and `connect`, the one way hwi and the
conformance suite open a HardwareInterface (always `HardwareInterface.from_hardware_folder`).

    with connect("pendulum_can11", "mujoco") as hw:     # the folder's backend NAME ("mujoco"); its KEY ("mjcf") picks the config
        verbs.enable(hw)

| key            | BackendConfig                                                                                       |
|----------------|-----------------------------------------------------------------------------------------------------|
| `kinematic`    | KinematicConfig: period and cap of record, cap ceiling from the datasheet                           |
| `mock`         | MockConfig: the same                                                                                |
| `analytical`   | AnalyticalConfig on the folder's description (pendulum.servo_values of its Actuator), one joint     |
| `mjcf`         | MjcfConfig(model=None): the description's own MJCF, with the settings HardwareInterface.configure reads |
| `mujoco_rack`  | MujocoConfig, the rack twin (only when bam_rack_twin imports)                                       |
| `fivebar_twin` | FivebarTwinConfig(FIVEBAR_WORLDS["sleep"])                                                          |
| `real`         | RealConfig, refused (BackendUnavailable) before anything is built when BAM_LANE_NO_DEVICES=1          |
| `remote`       | a like_keras core serving `core_backend` in this process, attached with RemoteConfig(description=folder hash) |

Every config takes the folder's settings of record (period_s, cap_nm) where it has them, so a fresh connection reads back the
record. WHY a registry keyed by the folder's own key and never by robot name (Zach 2026-12-09: "each part has its own hardware
interface"): a new folder, a sub-assembly or one part runs here with no edit.
"""

from __future__ import annotations

import contextlib
import dataclasses
import os
import shutil
import tempfile
from collections.abc import Callable, Iterator, Mapping
from pathlib import Path
from typing import Any

from robot_msgs.control import BackendUnavailable, HardwareInterface

from ..hardware.commands import BOARD_MAX_TORQUE_NM, cap_setting, period_setting
from ..hardware.mujoco import MjcfConfig
from .datasheet import effort_high

NO_DEVICES = "BAM_LANE_NO_DEVICES"
# WHY the checkouts a folder's description and the remote core need, and no more (checkouts.ensure_checkouts' WHY)
DESCRIPTION_CHECKOUTS = ("bam_robot_descriptions", "bam_cad_descriptions")


def load(folder: Any, *, verify: bool = True) -> Any:
    """A loaded HardwareFolder from a HardwareFolder, a path or a short name under sim2real.paths.HARDWARE_FOLDERS."""
    from robot_msgs.control import HardwareFolder, load_hardware_folder  # noqa: PLC0415

    if isinstance(folder, HardwareFolder):
        return folder
    return load_hardware_folder(resolve(folder), verify=verify)


def resolve(folder: str | os.PathLike[str]) -> Path:
    """A folder path: an existing path as given, else a short name under ``$SIM2REAL_HARDWARE_FOLDERS``."""
    from .. import paths  # noqa: PLC0415

    path = Path(folder).expanduser()
    if path.is_dir():
        return path.resolve()
    under = paths.HARDWARE_FOLDERS / str(folder)
    if under.is_dir():
        return under.resolve()
    known = sorted(p.parent.name for p in paths.HARDWARE_FOLDERS.glob("*/hardware.py"))
    raise FileNotFoundError(f"no hardware folder {str(folder)!r}: not a directory, and not under {paths.HARDWARE_FOLDERS} "
                            f"(SIM2REAL_HARDWARE_FOLDERS; it has {known})")


def names(folder: Any) -> tuple[str, ...]:
    """The backend names the folder declares (`HARDWARE.backends`), in its order."""
    return tuple(load(folder, verify=False).hardware.backends)


def key_of(name: str, folder: Any) -> str:
    backends = load(folder, verify=False).hardware.backends
    if name not in backends:
        raise KeyError(f"hardware folder {load(folder, verify=False).hardware.name!r} declares no backend {name!r}; "
                       f"it declares {list(backends)}")
    return backends[name]


# ------------------------------------------------------------------------------------------------------------ the configs


def _record(folder: Any) -> Mapping[str, float]:
    return load(folder, verify=False).hardware.settings


def _cap_kwargs(folder: Any, *, cap_field: bool = True) -> dict[str, Any]:
    """period_s and cap_nm of record, and the cap's declared ceiling from the datasheet (the tightest joint's effort limit)."""
    flat = load(folder, verify=False).flat()
    record = flat.settings
    out: dict[str, Any] = {}
    if "period_s" in record:
        out["period_s"] = float(record["period_s"])
    if cap_field and "cap_nm" in record:
        out["cap_nm"] = float(record["cap_nm"])
    high, source = effort_high(flat.components)
    if high is not None:
        out["cap_high_nm"], out["cap_source"] = float(high), f"datasheet (robotparts): {source}"
    return out


def board_gains() -> Any:
    """The PD gains a simulated board runs when a hardware folder carries none: sim2real.generic.Gains(), the stock default.

    WHY not the board of record (2026-12-09): hwc/1 has no field for a board's gains, and the rack's gains of record live in
    bam_rack_twin's station record, which imports moteus_servo (not in sim2real's venv). A folder-built analytical or MJCF plant is
    therefore the description's physics under the stock gains, which the conformance report states; the gains of record arrive with
    a folder field in hwc/2 or a calibration."""
    from ..generic.gains import Gains  # noqa: PLC0415

    return Gains()


def _kinematic(folder: Any, **_: Any) -> Any:
    from ..hardware import KinematicConfig  # noqa: PLC0415

    return KinematicConfig(**_cap_kwargs(folder))


def _mock(folder: Any, **_: Any) -> Any:
    from ..hardware import MockConfig  # noqa: PLC0415

    # WHY jump=False: hwi streams per tick; a plan jump is the mock's own speed-up for run_sequence, not a live stream
    return MockConfig(jump=False, **_cap_kwargs(folder))


def _analytical(folder: Any, **_: Any) -> Any:
    from ..hardware import AnalyticalConfig  # noqa: PLC0415

    return AnalyticalConfig(pid=board_gains(), **_cap_kwargs(folder))


@dataclasses.dataclass(frozen=True)
class FolderMjcfConfig(MjcfConfig):
    """MjcfConfig(model=None) plus the settings `HardwareInterface.configure` reads: cap_nm (every driven joint's cap, so the
    setting is the cap the plant runs) and period_s, the live values read back from the running backend.

    WHY here and not in mujoco.py (lane L3's write set): MjcfConfig declares no settings, so a folder whose record names
    period_s / cap_nm would fail its config gate closed on the MJCF backend. WHY the record's cap over the model's actuatorfrcrange:
    the folder's cap_nm is the board's configured cap, what a real board runs."""

    model: str | None = None
    cap_high_nm: float | None = None
    cap_source: str = ""

    def settings(self) -> dict[str, Any]:
        high = BOARD_MAX_TORQUE_NM if self.cap_high_nm is None else self.cap_high_nm
        return {"cap_nm": cap_setting(self.cap_nm, high=high, source=self.cap_source),
                "period_s": period_setting(self.period_s)}

    def build(self, rd: Any, config: Any, parameters: Any = None) -> Any:
        plain = MjcfConfig(**{f.name: getattr(self, f.name) for f in dataclasses.fields(MjcfConfig)
                              if f.name != "caps"}, caps={joint: float(self.cap_nm) for joint in config.joints.names})
        return _LiveMjcf(plain.build(rd, config, parameters), self)


class _LiveMjcf:
    """An MjcfBackend that answers `settings()` from what it runs: its realised period and its caps."""

    def __init__(self, inner: Any, config: FolderMjcfConfig) -> None:
        self.inner, self.config = inner, config
        self.simulated = inner.simulated

    @property
    def period_s(self) -> float:
        return float(self.inner.period_s)

    def read(self) -> Any:
        return self.inner.read()

    def write(self, command: Any, defines: Any = None) -> Any:
        return self.inner.write(command, defines)

    def settings(self) -> dict[str, float]:
        realised = float(self.inner.period_s)
        # WHY the configured value when the realised one is it within a picosecond: steps x timestep is 5 x 0.002, which floats may
        # spell 0.010000000000000002; configure's read back compares exactly
        period = float(self.config.period_s) if abs(realised - float(self.config.period_s)) < 1e-12 else realised
        caps = {float(c) for c in self.inner.caps}
        return {"period_s": period, "cap_nm": caps.pop() if len(caps) == 1 else float("nan")}

    def close(self) -> None:
        self.inner.close()

    def __getattr__(self, name: str) -> Any:
        return getattr(self.inner, name)


def _mjcf(folder: Any, **_: Any) -> Any:
    return FolderMjcfConfig(pid=board_gains(), **_cap_kwargs(folder))


def _mujoco_rack(folder: Any, **_: Any) -> Any:
    import importlib.util  # noqa: PLC0415

    if importlib.util.find_spec("bam_rack_twin") is None:
        raise BackendUnavailable("the rack twin (MujocoConfig) needs bam_rack_twin installed (its venv, with moteus_servo); "
                                 "use the folder's mjcf backend in sim2real's own venv")
    from ..hardware import MujocoConfig  # noqa: PLC0415

    return MujocoConfig(**{k: v for k, v in _cap_kwargs(folder).items() if k in ("period_s", "cap_nm")})


def _fivebar_twin(folder: Any, **_: Any) -> Any:
    from ..hardware import FIVEBAR_WORLDS, FivebarTwinConfig  # noqa: PLC0415

    return FivebarTwinConfig(FIVEBAR_WORLDS["sleep"])


def _real(folder: Any, **_: Any) -> Any:
    # WHY before anything is built (the lane's SIM ONLY rule): no RealConfig is constructed, no adapter path resolved, no bus touched
    if os.environ.get(NO_DEVICES) == "1":
        raise BackendUnavailable(f"real hardware is refused: {NO_DEVICES}=1 (sim-only run); nothing was built or opened")
    from ..hardware import RealConfig  # noqa: PLC0415

    flat = load(folder, verify=False).flat()
    if len(flat.components) != 1:
        raise BackendUnavailable(f"RealConfig drives one board; {flat.name!r} has {[c.name for c in flat.components]}")
    kwargs = {k: v for k, v in _cap_kwargs(folder).items() if k in ("period_s", "cap_nm")}
    return RealConfig(can_id=flat.components[0].can_id, **kwargs)


FACTORIES: dict[str, Callable[..., Any]] = {
    "kinematic": _kinematic,
    "mock": _mock,
    "analytical": _analytical,
    "mjcf": _mjcf,
    "mujoco_rack": _mujoco_rack,
    "fivebar_twin": _fivebar_twin,
    "real": _real,
}


def backend_config(name: str, folder: Any, *, stack: contextlib.ExitStack | None = None, core_backend: str = "kinematic",
                   client_description: str | None = None) -> Any:
    """The BackendConfig for the folder's backend `name`. ``remote`` starts a core and needs `stack` (it is closed with the stack);
    `client_description` overrides the fingerprint the client claims (the conformance suite's wrong-hash mutant)."""
    key = key_of(name, folder)
    if key == "remote":
        if stack is None:
            raise ValueError("the remote backend serves a core in this process: pass stack=contextlib.ExitStack() "
                             "(or use backends.connect)")
        return stack.enter_context(_remote(folder, core_backend=core_backend, client_description=client_description))
    if key not in FACTORIES:
        raise BackendUnavailable(f"backend {name!r} of {load(folder, verify=False).hardware.name!r} has key {key!r}, which "
                                 f"sim2real.hwi does not know ({sorted([*FACTORIES, 'remote'])})")
    return FACTORIES[key](folder)


@contextlib.contextmanager
def _remote(folder: Any, *, core_backend: str, client_description: str | None) -> Iterator[Any]:
    """A core HardwareInterface on `core_backend`, served in this process with the folder's hash as its description fingerprint,
    and the RemoteConfig that attaches to it. Everything is stopped and closed on exit.

    WHY a private XDG_RUNTIME_DIR: like_keras puts the socket at $XDG_RUNTIME_DIR/like_keras/<name>.sock, and a live core of the
    same robot must never be shadowed or touched by a check."""
    from .checkouts import ensure_checkouts  # noqa: PLC0415

    ensure_checkouts("like_keras")
    from like_keras.hardware_interface import serve_hardware_interface  # noqa: PLC0415

    from ..hardware import RemoteConfig  # noqa: PLC0415

    if key_of(core_backend, folder) == "remote":
        raise ValueError("a remote core cannot itself be remote: name a local --core-backend")
    loaded = load(folder)
    runtime = tempfile.mkdtemp(prefix="hwi-")
    before = os.environ.get("XDG_RUNTIME_DIR")
    os.environ["XDG_RUNTIME_DIR"] = runtime
    with contextlib.ExitStack() as stack:
        stack.callback(shutil.rmtree, runtime, True)
        stack.callback(_restore_env, "XDG_RUNTIME_DIR", before)
        core = HardwareInterface.from_hardware_folder(loaded, backend_config(core_backend, loaded, stack=stack))
        stack.callback(core.close)
        # WHY stepped=False (free-running at 1 / period_s, like_keras's default for real hardware): a stepped core answers only the
        # read after a write, but robot_msgs' verbs read twice in a row (jog reads its start, then its ramp reads again); a free core
        # is how a real core runs, so the client sees real-core timing and the rate gate measures wall time, not a lock-step
        deployment = serve_hardware_interface(core, loaded.hardware.name, description=loaded.content_hash, stepped=False)
        deployment.start()
        stack.callback(deployment.stop)
        address = str(deployment.describe()["attach"]["socket"])
        address = address if address.startswith("unix:") else f"unix:{address}"
        yield RemoteConfig(address, description=loaded.content_hash if client_description is None else client_description,
                           timeout_s=5.0)


def _restore_env(name: str, value: str | None) -> None:
    if value is None:
        os.environ.pop(name, None)
    else:
        os.environ[name] = value


@contextlib.contextmanager
def connect(folder: Any, backend: str, *, wrap: Callable[[HardwareInterface], Any] | None = None,
            **options: Any) -> Iterator[HardwareInterface]:
    """`HardwareInterface.from_hardware_folder(folder, backend_config(backend, folder))`, closed (and a remote core stopped) on exit.
    `wrap(hw)` -> a backend replaces `hw.backend` right after the build (the conformance suite's mutants)."""
    from .checkouts import ensure_checkouts  # noqa: PLC0415

    ensure_checkouts(*DESCRIPTION_CHECKOUTS)
    loaded = load(folder)
    with contextlib.ExitStack() as stack:
        config = backend_config(backend, loaded, stack=stack, **options)
        hw = HardwareInterface.from_hardware_folder(loaded, config)
        stack.callback(hw.close)
        if wrap is not None:
            hw.backend = wrap(hw)
        yield hw


__all__ = ["FACTORIES", "FolderMjcfConfig", "backend_config", "board_gains", "connect", "key_of", "load", "names", "resolve"]
