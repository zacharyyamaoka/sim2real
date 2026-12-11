"""MuJoCo behind a robot_msgs HardwareInterface: the rack twin (bam_rack_twin's scene, bam_sim's moteus PID at 30 kHz), stepped
one command period per write.

    hw = HardwareInterface.from_robot_description(rd, MujocoConfig(), config=PENDULUM_CAN11)                  # nominal: rd's priors
    hw = HardwareInterface.from_robot_description(rd, MujocoConfig(), config=PENDULUM_CAN11, parameters=values) # a twin's values
    state = hw.read(); hw.write(command); state.truth                                                        # GroundTruth on sim

WHY this is the sim2real world and the twin's own simulator at once (2026-11-28, the HardwareInterface migration): the sealed
calibration's hidden-truth world, the candidate twins eval and the fit replay, and simulate() all used to call bam_rack_twin's
Replayer / JointTwin.replay directly, a batch over a logged command tape. Zach (Daily Note 2026-11-28): "sim2real should be using the
same hardware interface... actually all the code should be". So the per-row loop of JointTwin.replay is this backend's read/write,
row for row: read() is the reply sampled at the row's step, write() latches the command `command_delay_s` later (the board's latch)
and steps to the next row. Bit-for-bit the same physics: the same JointTwin (scene, stability checks, gap hinge), the same engine and
adapter choice, the same step chunks (integer physics steps, never a float clock), the same watchdog. The golden test
(tests/test_hardware_interface_golden.py) holds the tracer's fitted values and eval to it.

What a ServoCommand cannot say rides in the config, as the board's own settings for the run: `integral_scale` (moteus ilimit_scale;
a scalar or a function of the command stamp, since robot_msgs has no integral field) and `watchdog_s`. Stiffness / damping are N.m/rad; the board's kp / kd scale is their ratio to the
board's own gains (pid.kp / 2 pi), so 1.0, 0.5 and 0.25 come back exact.

`parameters`: a bam_rack_twin TwinParameters, a mapping of the servo's values ({"gravity_nm": Value or float, ...}: mapped onto the
twin of record by sim2real.hardware.pendulum.twin_parameters), or None for rd's own priors.
"""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from robot_msgs.control import BackendUnavailable, GroundTruth, ServoCommand, ServoState
from robot_msgs.std import Header

from .commands import cap_setting, capped, optional, period_setting, servo_mode

SCENES = Path.home() / ".cache" / "sim2real" / "sysid" / "scenes"  # the pipeline's scene cache: a scene written once is reused

# A physical stop's softness when the twin states none: cad2robot's own (its MuJoCo scene writes every hardstops.json stop as
# solreflimit="0.002" solimplimit="0.99 0.99"; the rest of solimp is MuJoCo's default). WHY not MuJoCo's default limit (0.02 s, 0.9-0.95):
# that is ten times softer, and on a light link a capped seek torque presses it degrees deep (2026-11-30, the One Dof Test Rack's
# description MJCF: the 45 g stop plate under a 2.5 N.m seek ran 160 deg past its q = 0 stop).
STOP_SOLREF = (0.002, 1.0)
STOP_SOLIMP = (0.99, 0.99, 0.001, 0.5, 2.0)
# The far side of a one-sided stop: a range MuJoCo needs both ends of, this far out it never acts.
OPEN_SIDE_RAD = 1.0e4


def with_stops(xml: str, joint: str, stops_rad: tuple[float | None, float | None], *, solref=STOP_SOLREF, solimp=STOP_SOLIMP) -> str:
    """`xml` (a rack twin scene) with `joint` limited to `stops_rad` (lower, upper; None = no stop on that side), in the scene's frame.

    WHY a joint limit and not contact geometry: it is how cad2robot simulates a hardstops.json stop (the fcl sweep's angle as the
    joint's range), and a bare hinge has no geometry to touch. WHY the file's own angle unit: an MJCF hinge range is in degrees unless
    the compiler says radian, and bare_hinge_xml has no compiler element (the backlash hinge's says radian); one is added, saying radian."""
    from xml.etree import ElementTree  # noqa: PLC0415

    lower, upper = stops_rad
    if lower is None and upper is None:
        raise ValueError("with_stops: give at least one stop")
    lower = -OPEN_SIDE_RAD if lower is None else float(lower)
    upper = OPEN_SIDE_RAD if upper is None else float(upper)
    if not (math.isfinite(lower) and math.isfinite(upper) and lower < upper):
        raise ValueError(f"with_stops: the stops must be finite with lower < upper, got {stops_rad}")
    root = ElementTree.fromstring(xml)
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ElementTree.Element("compiler", angle="radian")
        root.insert(0, compiler)
    elif compiler.get("angle", "degree") != "radian":
        raise ValueError(f"with_stops: the scene's compiler angle is {compiler.get('angle', 'degree')!r}; stops are written in radians")
    found = [element for element in root.iter("joint") if element.get("name") == joint]
    if len(found) != 1:
        raise ValueError(f"with_stops: the scene has {len(found)} joints named {joint!r}")
    element = found[0]
    element.set("limited", "true")
    element.set("range", f"{lower!r} {upper!r}")
    element.set("solreflimit", " ".join(repr(float(value)) for value in solref))
    element.set("solimplimit", " ".join(repr(float(value)) for value in solimp))
    return ElementTree.tostring(root, encoding="unicode")


def _definition(defines: Mapping[str, float] | None, key: str) -> float | None:
    """The requested position for a single-servo board, validated before stepping the model."""
    if not defines:
        return None
    if set(defines) != {key} or not math.isfinite(value := float(defines[key])):
        raise ValueError(f"define must give one finite position for {key!r}")
    return value


@dataclass(frozen=True)
class MujocoConfig:
    """How a MuJoCo run happens. `period_s`: plant time per write (the command period); `physics_dt_s` None = bam_rack_twin's
    physics_dt_for(twin, pid); `initial_rad` None = the twin's gravity bottom (where a run starts: a simulator is put there, a robot is
    found there); `pid` None = the station's board gains of record; `scene` None = written into `scene_dir` by the twin's digest."""

    period_s: float = 0.01
    physics_dt_s: float | None = None
    initial_rad: float | None = None
    integral_scale: float | Callable[[float], float] = 1.0  # fixed, or the controller schedule at the command stamp
    watchdog_s: float = 0.25
    frame_offset_rad: float = 0.0
    pid: Any = None
    scene: str | None = None
    scene_dir: str = str(SCENES)
    cap_nm: float = 4.0  # the board's maximum_torque when a command names none (CAN 11's schedule: 4 N.m)
    # "steps": each write advances period_s (a script's loop is the plant's clock). "stamps": a write latches at its command's
    # header.stamp (+ the board's delay) and advance(t) moves the plant to a row's stamp: a logged tape replayed on its own clock,
    # row for row as JointTwin.replay rounds it (round(t / physics_dt_s)), jitter and all (sim2real.hardware.tape.play)
    clock: str = "steps"
    # The joint's physical stops (lower, upper) in rad, in initial_rad's frame (the twin's; None = no stop on that side), or None for no
    # stop at all (the twin of record as written). WHY here (2026-11-30, the One Dof Test Rack's hard-stop stations): every rack twin of
    # record is a bare hinge with no range, so a hard-stop seek on it turned forever (CAN 13's plate went -172 -> -545 deg through its
    # CAD stop at -344); the stops are the station's, from its description (cad2robot hardstops.json) or a measurement, never the twin's.
    # Softness: the twin's stop_solref / stop_solimp when it states them (bam_rack_twin calibrate_stop), else cad2robot's (STOP_SOLREF).
    stops_rad: tuple[float | None, float | None] | None = None

    # A supplied voltage observation at the sample's simulation time. The observer can read a recorded rail or an
    # external electrical model. It must not advance time on a read. No source or missing sample means no voltage.
    bus_voltage_observer: Callable[[GroundTruth], float | None] | None = None

    def for_run(self, *, initial_rad: float, period_s: float) -> MujocoConfig:
        return dataclasses.replace(self, initial_rad=float(initial_rad), period_s=float(period_s))

    def settings(self) -> dict[str, Any]:
        """What HardwareInterface.configure may set, with its declared range (commands.py WHY). A new period must also be a whole
        number of physics steps: the rebuild refuses one that is not."""
        return {"cap_nm": cap_setting(self.cap_nm), "period_s": period_setting(self.period_s, self.watchdog_s)}

    def build(self, rd: Any, config: Any, parameters: Any = None) -> RackTwinBackend:
        from bam_rack_twin import twin as rack  # noqa: PLC0415

        from . import pendulum  # noqa: PLC0415

        joints = config.joints
        if len(joints) != 1:
            raise BackendUnavailable(f"MujocoConfig drives one joint (the rack twin's hinge); {config.name!r} has {list(joints.names)}")
        joint = joints.names[0]
        twin = parameters if hasattr(parameters, "joint_effects") else pendulum.twin_parameters(rd if parameters is None else parameters)
        pid = self.pid if self.pid is not None else pendulum.board_pid()
        dt = float(self.physics_dt_s) if self.physics_dt_s is not None else float(rack.physics_dt_for(twin, pid))
        stops = None if self.stops_rad is None else tuple(None if q is None else float(q) + float(self.frame_offset_rad) for q in self.stops_rad)
        if stops is not None and self.scene:
            raise ValueError("MujocoConfig.stops_rad writes the stops into the scene it writes; a given scene file is played as written")
        suffix = ""
        if stops is not None:
            import hashlib  # noqa: PLC0415

            # WHY in the name: the cache is keyed by file name, and a stopless scene of the same twin must never be reused for it
            suffix = "__stops" + hashlib.sha256(repr((stops, twin.stop_solref, twin.stop_solimp)).encode()).hexdigest()[:8]
        scene = Path(self.scene) if self.scene else Path(self.scene_dir) / f"{joint}__{twin.digest()}__dt{round(dt * 1e7)}{suffix}.xml"
        if not scene.is_file():
            scene.parent.mkdir(parents=True, exist_ok=True)
            rack.write_twin_scene(None, joint, twin, scene, physics_dt_s=dt)
            if stops is not None:
                scene.write_text(with_stops(scene.read_text(encoding="utf-8"), joint, stops,
                                            solref=twin.stop_solref or STOP_SOLREF, solimp=twin.stop_solimp or STOP_SOLIMP), encoding="utf-8")
        return RackTwinBackend(joints.key(joint), joint, rack.JointTwin(scene, joint, twin, pid, physics_dt_s=dt), self)


class RackTwinBackend:
    """JointTwin.replay's per-row loop as read() / write() (module WHY). Servo-keyed; truth joint-named, its meta carries the link angle
    (``link_position``: motor + gap twist, what a camera on the link sees) and the board's mode (``board_mode``)."""

    simulated = True

    def __init__(self, key: str, joint: str, twin: Any, config: MujocoConfig) -> None:
        from bam_rack_twin import twin as rack  # noqa: PLC0415

        self._rack, self.twin, self.config, self.key, self.joint = rack, twin, config, key, joint
        self.period_s = float(config.period_s)
        p = twin.parameters
        if p.reply_sample_delay_s:
            raise BackendUnavailable("a late reply sample (reply_sample_delay_s) reorders a row's sample after its latch: replay it with "
                                     "bam_rack_twin's JointTwin.replay, this backend samples before it latches")
        if config.clock not in ("steps", "stamps"):
            raise ValueError(f"MujocoConfig.clock is 'steps' or 'stamps', got {config.clock!r}")
        dt = twin.physics_dt_s
        self._dt = dt
        self._period_steps = round(self.period_s / dt)
        if config.clock == "steps" and abs(self._period_steps * dt - self.period_s) > 1e-9:
            raise ValueError(f"period_s {self.period_s} is not a whole number of physics steps ({dt})")
        self._delay_steps = round(float(p.command_delay_s or 0.0) / dt)
        self._watchdog_steps = math.ceil(float(config.watchdog_s) / dt - 1e-9)
        self._kp_out = float(twin.pid.kp) / (2.0 * math.pi)
        self._kd_out = float(twin.pid.kd) / (2.0 * math.pi)
        self._offset = float(config.frame_offset_rad)
        # WHY a separate shift: the scene and the board's physical effects still use the fixed payload frame.
        self._encoder_shift = 0.0
        self._build_adapter(rack, twin, p)
        initial = float(config.initial_rad) if config.initial_rad is not None else float(p.gravity_bottom_rad)
        try:
            # WHY at rest and stopped (JointTwin.replay): a board at power-up, zero torque until the first command latches
            self._adapter.reset_to_joint_positions({joint: initial + self._offset})
            self._adapter.apply_device_commands({joint: {"mode": "torque", "torque": 0.0}})
        except BaseException:
            self.close()
            raise
        self._steps = 0
        self._latched = self._timed_out = False
        self._deadline: int | None = None
        self._cap = float(config.cap_nm)
        self._seq = 0

    def _build_adapter(self, rack, twin, p) -> None:
        """The engine and adapter JointTwin.replay builds, by the same rule (copied, so the physics is the replay's)."""
        groups = [rack.JointGroupBinding(device_id=twin.joint, joints=(twin.joint,), command_mode="torque")]
        if twin.gap_joint is not None:
            groups.append(rack.JointGroupBinding(device_id=twin.gap_joint, joints=(twin.gap_joint,), command_mode="torque"))
        aging = rate_state = coulomb = None
        if p.friction_aging is not None:
            aging = {"fs": float(p.friction_aging.aged_static_nm)}
            engine = rack._LuGreLevelEngine(twin.scene_path, tuple(groups), physics_dt_s=twin.physics_dt_s, actuator=f"{twin.joint}_lugre", cell=aging)
        elif p.friction_rate_state is not None:
            law = p.friction_rate_state
            rate_state = {"fs": law.level_nm(0.0, law.initial_age_s), "fc": law.level_nm(0.0, law.initial_age_s)}
            engine = rack._LuGreLevelEngine(twin.scene_path, tuple(groups), physics_dt_s=twin.physics_dt_s, actuator=f"{twin.joint}_lugre", cell=rate_state)
        elif p.friction_load_coefficient is None and p.friction_capture_nm is None:
            engine = rack.MjcfEngine(twin.scene_path, tuple(groups), physics_dt_s=twin.physics_dt_s)
        else:
            coulomb = {"nm": float(p.frictionloss_nm)}
            engine = rack._CoulombFollowingEngine(twin.scene_path, tuple(groups), physics_dt_s=twin.physics_dt_s, joint=twin.joint, coulomb=coulomb)
        self._pll: dict[str, float] | None = None
        gains = None
        if p.encoder_pll_hz is not None:
            # WHY the config's scales would be per command here; a PLL twin needs the run's one scale up front (JointTwin.replay)
            self._pll = {}
            gains = (self._kp_out, self._kd_out)
        planned = p.board_accel_limit_rev_s2
        make = rack.MoteusMjcfAdapter if planned is None else (
            lambda engine_, bindings_: rack.PlannedMoteusAdapter(engine_, bindings_, accel_limit_rev_s2=float(planned)))
        self._adapter = make(engine, (rack.MoteusActuatorBinding(
            device_id=twin.joint, joints=(twin.joint,), pid_configs=(twin.pid,), control_rate_hz=rack.MOTEUS_CONTROL_RATE_HZ,
            actuator_model=p.joint_effects(self._offset, coulomb_out=coulomb, pid_gains=gains, pll_out=self._pll, aging_out=aging,
                                           rate_state_out=rate_state)),))

    # ------------------------------------------------------------------ the row loop

    def _advance_to(self, step: int) -> None:
        """JointTwin.replay's preamble of every event: fire the watchdog when it falls due first, then step to `step`."""
        if self._deadline is not None and not self._timed_out and self._deadline <= step:
            if self._deadline > self._steps:
                self._adapter.step((self._deadline - self._steps) * self._dt)
                self._steps = self._deadline
            self._timed_out = True
            self.twin._timeout_action(self._adapter, self._cap)
        if step > self._steps:
            self._adapter.step((step - self._steps) * self._dt)
            self._steps = step

    @property
    def board_mode(self) -> int:
        r = self._rack
        return int(r.MODE_TIMEOUT if self._timed_out else r.MODE_POSITION if self._latched else r.MODE_STOPPED)

    def _base_position(self, observation: Any) -> float:
        sensed = self._pll["q"] if self._pll else observation["position"][0]
        return float(sensed) - self._offset

    def read(self) -> ServoState:
        """The reply sampled now (JointTwin.replay's sample event); never advances time."""
        observations = self._adapter.device_observations()
        observation = observations[self.joint]
        q = self._base_position(observation)
        qd = float(observation["velocity"][0])
        tau = float(observation["requested_torque"][0]) if self._latched else 0.0
        if self._pll and self._latched:
            tau += float(self._pll["tau"])
        meta = {"board_mode": float(self.board_mode)}
        if self.twin.gap_joint is not None:
            # The output camera sees the two physical hinges, independently of the motor encoder PLL.
            meta["link_position"] = float(observation["position"][0]) - self._offset + float(observations[self.twin.gap_joint]["position"][0])
        stamp = self._steps * self._dt
        self._seq += 1
        truth = GroundTruth(name=(self.joint,), position=np.array([q]), velocity=np.array([qd]), effort=np.array([tau]), source="mujoco",
                            meta=meta, header=Header(stamp=stamp))
        observer = self.config.bus_voltage_observer
        bus_v = observer(truth) if observer is not None else None
        voltage = None if bus_v is None or not math.isfinite(bus_v) else np.array([bus_v], dtype=float)
        return ServoState(name=(self.key,), position=np.array([q + self._encoder_shift]), velocity=np.array([qd]), effort=np.array([tau]),
                          voltage=voltage, seq=self._seq, header=Header(stamp=stamp), truth=truth)

    def _integral_scale(self, command: ServoCommand) -> float:
        scale = self.config.integral_scale
        return float(scale(command.header.stamp) if callable(scale) else scale)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        """Latch `command` `command_delay_s` after now (the board's latch) and step to the end of this period."""
        define = _definition(defines, self.key)
        stamped = self.config.clock == "stamps"
        start = self._steps
        if stamped:
            t = float(command.header.stamp)
            delay = float(self.twin.parameters.command_delay_s or 0.0)
            latch = round(t / self._dt) if delay == 0.0 else round((t + delay) / self._dt)
        else:
            latch = start + self._delay_steps
        self._advance_to(latch)
        joint = self.joint
        if define is not None:
            observation = self._adapter.device_observations()[joint]
            self._encoder_shift = define - self._base_position(observation)
        mode = servo_mode(command)
        if mode == "stop":
            # limp (moteus make_stop): zero torque; a stop also leaves the firmware's timeout (it clears mode 11)
            self._adapter.apply_device_commands({joint: {"mode": "torque", "torque": 0.0}})
            self._latched = self._timed_out = False
            self._deadline = None
        elif not self._timed_out:  # only a stop leaves the firmware's timeout (JointTwin.replay)
            cap = capped(command, self.config.cap_nm)
            self._cap = cap
            board = {
                "mode": "combined",
                "velocity": (0.0 if mode == "brake" else optional(command.velocity),),
                "feedforward_torque": (0.0 if mode == "brake" else optional(command.feedforward_effort),),
                # WHY brake as kd only: windings shorted is passive damping, no position term (moteus make_brake)
                "kp_scale": (0.0 if mode == "brake" else optional(command.stiffness, default=self._kp_out) / self._kp_out,),
                "kd_scale": (optional(command.damping, default=self._kd_out) / self._kd_out,),
                "ilimit_scale": (0.0 if mode == "brake" else self._integral_scale(command),),
                "maximum_torque": (cap,),
                "watchdog_timeout": (float(self.config.watchdog_s),),
            }
            if mode == "position":
                board["position"] = (float(command.position[0]) - self._encoder_shift + self._offset,)
            else:
                # WHY NaN for velocity too (commands.servo_mode): moteus with no position target integrates its control position from
                # the velocity, starting where the rotor is; bam_sim's moteus model does exactly that for a None position, as
                # bam_rack_twin's JointTwin.replay sends a velocity-mode tape (tests/test_velocity_tape_replay.py: bit for bit)
                board["position"] = (math.nan,)
            if self._pll is not None:
                # WHY (PEP 0003's left item, 2026-12-11): the twin's PLL correction was built with the board's configured gains;
                # the board's PID runs at kp * kp_scale on the estimate, so the correction scales with each command
                # (bam_rack_twin JointEffects reads these keys; bam_dev_pkgs 6e9901d73)
                self._pll["kp_scale"], self._pll["kd_scale"] = float(board["kp_scale"][0]), float(board["kd_scale"][0])
            self._adapter.apply_device_commands({joint: board})
            self._latched = True
            self._deadline = self._steps + self._watchdog_steps
        if not stamped:
            self._advance_to(start + self._period_steps)

    @property
    def board_gains_out(self) -> tuple[float, float]:
        """The board's configured position gains in the output frame (kp N.m/rad, kd N.m.s/rad): what a scale of 1 is."""
        return self._kp_out, self._kd_out

    @property
    def pll_scales(self) -> tuple[float, float] | None:
        """The (kp, kd) scales the twin's encoder-PLL correction runs at now; None when the twin has no PLL."""
        if self._pll is None:
            return None
        return float(self._pll.get("kp_scale", 1.0)), float(self._pll.get("kd_scale", 1.0))

    def advance(self, t: float) -> None:
        """clock="stamps" only: move the plant to the step of stamp `t` (a row's sample time), firing the watchdog on the way."""
        if self.config.clock != "stamps":
            raise RuntimeError("advance(t) is the stamps clock's; a steps clock advances one period per write")
        self._advance_to(round(float(t) / self._dt))

    def meta(self) -> dict:
        """What JointTwin.replay writes beside a Replay: the twin, its board, its physics."""
        t = self.twin
        out = {"twin_version": t.parameters.version, "twin_parameters": dataclasses.asdict(t.parameters), "pid_output_frame": dataclasses.asdict(t.pid),
               "physics_dt_s": t.physics_dt_s, "moteus_control_rate_hz": self._rack.MOTEUS_CONTROL_RATE_HZ, "axis_inertia_kg_m2": t.axis_inertia_kg_m2,
               "stability_ratio": t.stability_ratio, "frame_offset_rad": self._offset, "maximum_torque_nm": self._cap, "scene": str(t.scene_path),
               "backend": "sim2real.hardware.mujoco.RackTwinBackend"}
        if t.gap_joint is not None:
            out.update(motor_inertia_kg_m2=t.motor_inertia_kg_m2, gap_joint=t.gap_joint,
                       q_link="Replay.q_link: motor + gap twist, the output angle a camera on the link sees")
        return out

    def settings(self) -> dict[str, float]:
        """The configurable settings as this running backend uses them (HardwareInterface.configure's read back)."""
        return {"cap_nm": float(self.config.cap_nm), "period_s": float(self.period_s)}

    def close(self) -> None:
        adapter = getattr(self, "_adapter", None)
        if adapter is not None:
            self._adapter = None
            adapter.close()


@dataclass(frozen=True)
class MjcfConfig:
    """A plain MJCF model behind a HardwareInterface, no board twin, on every joint of the copy: `model` (the file; None = the
    description's own MJCF, `rd.to_mjcf_string()`), each write steps `period_s` of plant time (whole model timesteps), a position command
    is a host PD per joint (stiffness, damping, capped; a command that names none takes `pid`'s kp / kd per revolution, as
    AnalyticalConfig; `pid` may be one Gains for every joint or joint -> Gains) on the joint's DOF through qfrc_applied, a stop applies
    nothing. A model joint the copy does not name is left to the physics (a passive elbow, a loop-closure link). `initial_rad` None =
    the model's qpos0, else every driven joint starts there unless `initial` (joint -> rad) names it; `viewer` opens mujoco's passive
    window.

    The cap per joint: `caps[joint]` when given, else the joint's own `actuatorfrcrange` when the model states one (cad2robot writes it
    from the drive's datasheet), else `cap_nm`. `gravity_compensation` adds the model's own bias force (gravity + Coriolis, qfrc_bias)
    to each driven joint's command before the cap, as an arm controller's model feed-forward does.

    WHY model None (2026-11-30, the CAN 11 deployment's one click): a design description built from CAD is simulated by its own MJCF
    lowering, so the sim a deployment gets is the description it holds, never a file beside it that can drift.

    WHY N joints (hardware_interface_agent I-034, the SPPM single-arm restart 2026-12-01: "back ends {kinematic, physics (MuJoCo),
    reality}" for the UR5e and the BAM five-bar): the physics back end of an arm is the same HardwareInterface as the pendulum's, so
    planned-vs-executed compares one call on kinematic and on MuJoCo. One joint is the special case.

    WHY the model's actuatorfrcrange before cap_nm: it is the drive's stated limit (a datasheet number), never an agent-picked guard;
    cap_nm is the pendulum board's 4 N.m and would leave an arm unable to hold itself.

    The model's own actuators are played as written with ctrl 0 (a motor adds nothing; a biased one, like the rack twin's LuGre friction
    element, keeps acting): give an actuator-free model for an arm whose MJCF carries position servos (Menagerie's ur5e.xml), or they
    pull each joint to 0 against the host PD.

    WHY beside MujocoConfig (2026-11-28): simulate() releases the description's own MJCF with no command (what the description says
    before anything is fitted), which is this backend driven by stops; the rack twin's board is MujocoConfig's."""

    model: str | None
    period_s: float = 0.005
    initial_rad: float | None = None
    cap_nm: float = 4.0
    viewer: bool = False
    pid: Any = None  # kp / kd per revolution for a command that names no gains (sim2real.generic.Gains, or joint -> Gains); None = 0
    initial: Mapping[str, float] = dataclasses.field(default_factory=dict)
    caps: Mapping[str, float] = dataclasses.field(default_factory=dict)
    gravity_compensation: bool = False

    def __post_init__(self) -> None:
        from robot_msgs._core import FrozenDict  # noqa: PLC0415

        object.__setattr__(self, "initial", FrozenDict({str(k): float(v) for k, v in dict(self.initial).items()}))
        object.__setattr__(self, "caps", FrozenDict({str(k): float(v) for k, v in dict(self.caps).items()}))
        for joint, cap in self.caps.items():
            if not (cap >= 0.0):
                raise ValueError(f"MjcfConfig.caps[{joint!r}] must be >= 0, got {cap!r}")

    def for_run(self, *, initial_rad: float, period_s: float) -> MjcfConfig:
        return dataclasses.replace(self, initial_rad=float(initial_rad), period_s=float(period_s))

    def build(self, rd: Any, config: Any, parameters: Any = None) -> MjcfBackend:
        if parameters is not None:
            raise ValueError("MjcfConfig plays the model file as written; its values are the file's (parameters=None)")
        if len(config.joints) == 0:
            raise BackendUnavailable(f"MjcfConfig drives the copy's joints; {config.name!r} has none")
        unknown = sorted((set(self.initial) | set(self.caps) | (set(self.pid) if isinstance(self.pid, Mapping) else set()))
                         - set(config.joints.names))
        if unknown:
            raise ValueError(f"MjcfConfig names joints {unknown} that {config.name!r} does not have ({list(config.joints.names)})")
        xml = None
        if self.model is None:
            from .design import mjcf_of  # noqa: PLC0415

            xml = mjcf_of(rd)
        return MjcfBackend(self, config.joints, xml=xml)


class MjcfBackend:
    """Servo-keyed state (`servo = sign * (joint - offset_rad)` + a define's shift), joint-frame truth (MuJoCo's qpos), on N joints."""

    simulated = True

    def __init__(self, config: MjcfConfig, table: Any, *, xml: str | None = None) -> None:
        import mujoco  # noqa: PLC0415  (the sim extra)

        self._mj, self.config, self.table = mujoco, config, table
        self.joints = tuple(table.names)
        self.keys = tuple(table.key(j) for j in self.joints)
        if len(self.joints) == 1:  # the one-joint names callers already read
            self.joint, self.key = self.joints[0], self.keys[0]
        self._index = {key: i for i, key in enumerate(self.keys)}
        self.model = mujoco.MjModel.from_xml_string(xml) if xml is not None else mujoco.MjModel.from_xml_path(str(config.model))
        self.data = mujoco.MjData(self.model)
        q_adr, v_adr, caps = [], [], []
        for joint in self.joints:
            try:
                found = self.model.joint(joint)
            except KeyError:
                raise BackendUnavailable(f"MjcfConfig: the model has no joint {joint!r} (the copy drives {list(self.joints)})") from None
            if int(found.type[0]) not in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE)):
                raise BackendUnavailable(f"MjcfConfig drives hinge and slide joints; {joint!r} is not one")
            jid = int(found.id)
            q_adr.append(int(found.qposadr[0]))
            v_adr.append(int(found.dofadr[0]))
            if joint in config.caps:
                caps.append(float(config.caps[joint]))
            elif bool(self.model.jnt_actfrclimited[jid]):
                low, high = (float(x) for x in self.model.jnt_actfrcrange[jid])
                caps.append(min(-low, high))
            else:
                caps.append(float(config.cap_nm))
        self._qadr, self._vadr = np.array(q_adr, dtype=int), np.array(v_adr, dtype=int)
        self.caps = np.array(caps, dtype=float)
        self._sign = np.array([float(table.joints[j].sign) for j in self.joints])
        self._offset = np.array([float(table.joints[j].offset_rad) for j in self.joints])
        self._gains = [self._gain_of(j) for j in self.joints]
        for i, joint in enumerate(self.joints):
            if joint in config.initial:
                self.data.qpos[self._qadr[i]] = float(config.initial[joint])
            elif config.initial_rad is not None:
                self.data.qpos[self._qadr[i]] = float(config.initial_rad)
        mujoco.mj_forward(self.model, self.data)
        self._steps = max(1, round(float(config.period_s) / self.model.opt.timestep))
        self.period_s = self._steps * self.model.opt.timestep
        n = len(self.joints)
        # per servo: target (servo frame, NaN = none), velocity, feed-forward, kp, kd, cap; active False = no torque (a stop)
        self._target, self._velocity, self._ff = np.full(n, np.nan), np.zeros(n), np.zeros(n)
        self._kp, self._kd, self._cap = np.zeros(n), np.zeros(n), self.caps.copy()
        self._active = np.zeros(n, dtype=bool)
        self._shift = np.zeros(n)
        self._seq = 0
        self._viewer = None
        if config.viewer:
            import mujoco.viewer  # noqa: PLC0415

            self._viewer = mujoco.viewer.launch_passive(self.model, self.data)

    def _gain_of(self, joint: str) -> tuple[float, float]:
        pid = self.config.pid
        if isinstance(pid, Mapping):
            pid = pid.get(joint)
        if pid is None:
            return 0.0, 0.0
        return float(pid.kp) / (2.0 * math.pi), float(pid.kd) / (2.0 * math.pi)

    def _servo(self, joint_q: np.ndarray) -> np.ndarray:
        return self._sign * (joint_q - self._offset) + self._shift

    def read(self) -> ServoState:
        q = self.data.qpos[self._qadr].astype(float)
        qd = self.data.qvel[self._vadr].astype(float)
        tau = self.data.qfrc_applied[self._vadr].astype(float)
        self._seq += 1
        stamp = Header(stamp=float(self.data.time))
        truth = GroundTruth(name=self.joints, position=q.copy(), velocity=qd.copy(), effort=tau.copy(), source="mujoco", header=stamp)
        return ServoState(name=self.keys, position=self._servo(q), velocity=self._sign * qd, effort=self._sign * tau, seq=self._seq,
                          header=stamp, truth=truth)

    def write(self, command: ServoCommand, defines: Mapping[str, float] | None = None) -> None:
        if defines:
            shifts = {}
            for key, value in defines.items():
                if key not in self._index or not math.isfinite(float(value)):
                    raise ValueError(f"define must give a finite position for a servo of this copy ({list(self.keys)}), got {key!r}: {value!r}")
                i = self._index[key]
                q = float(self.data.qpos[self._qadr[i]])
                shifts[i] = float(value) - self._sign[i] * (q - self._offset[i])
            for i, shift in shifts.items():
                self._shift[i] = shift
        for k, key in enumerate(command.name):
            if key not in self._index:
                raise ValueError(f"MjcfConfig has no servo {key!r}; it drives {list(self.keys)}")
            mode = servo_mode(command, k)
            if mode == "velocity":
                raise BackendUnavailable("MjcfConfig has no board model to integrate a velocity-mode command (no position target); replay it "
                                         "on MujocoConfig, the rack twin")
        for k, key in enumerate(command.name):
            i = self._index[key]
            mode = servo_mode(command, k)
            kp0, kd0 = self._gains[i]
            cap = capped(command, float(self.caps[i]), k)
            if mode == "position":
                self._target[i] = float(command.position[k]) - self._shift[i]
                self._velocity[i], self._ff[i] = optional(command.velocity, k), optional(command.feedforward_effort, k)
                self._kp[i], self._kd[i] = optional(command.stiffness, k, default=kp0), optional(command.damping, k, default=kd0)
                self._cap[i], self._active[i] = cap, True
            elif mode == "brake":
                self._target[i], self._velocity[i], self._ff[i] = math.nan, 0.0, 0.0
                self._kp[i], self._kd[i] = 0.0, optional(command.damping, k)
                self._cap[i], self._active[i] = cap, True
            else:
                self._active[i] = False
        for _ in range(self._steps):
            q = self._sign * (self.data.qpos[self._qadr] - self._offset)  # servo frame without the define's shift
            qd = self._sign * self.data.qvel[self._vadr]
            spring = np.where(np.isnan(self._target), 0.0, self._kp * (np.nan_to_num(self._target) - q))
            tau = spring + self._kd * (self._velocity - qd) + self._ff
            if self.config.gravity_compensation:
                tau = tau + self._sign * self.data.qfrc_bias[self._vadr]
            tau = np.where(self._active, np.clip(tau, -self._cap, self._cap), 0.0)
            self.data.qfrc_applied[self._vadr] = self._sign * tau
            self._mj.mj_step(self.model, self.data)
            if self._viewer is not None:
                self._viewer.sync()

    def close(self) -> None:
        if self._viewer is not None:
            self._viewer.close()
            self._viewer = None


__all__ = ["MjcfBackend", "MjcfConfig", "MujocoConfig", "RackTwinBackend", "STOP_SOLIMP", "STOP_SOLREF", "with_stops"]
