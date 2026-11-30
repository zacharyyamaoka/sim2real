"""sim2real's backends for one robot_msgs HardwareInterface: every call sim2real makes to a robot, on sim and on real, goes through one.

    from robot_msgs.control import HardwareInterface
    from sim2real.hardware import MujocoConfig, AnalyticalConfig, KinematicConfig, RealConfig, RemoteConfig, pendulum
    hw = HardwareInterface.from_robot_description(rd, MujocoConfig(), config=pendulum.ROBOT_CONFIG)              # nominal (rd's priors)
    hw = HardwareInterface.from_robot_description(rd, MujocoConfig(), config=pendulum.ROBOT_CONFIG, parameters=fitted.parameters)
    hw = twin.connect(MujocoConfig())                                                                          # the same, from a RobotTwin

WHY (Zach, Daily Note 2026-11-28): "completely agreed sim2real should be using the same hardware interface... actually all the code
should be... sim2real first connects to it with a nominal robottwin then [calibrates], as sim2real lives on top of this... So you get
like a HardwareInterface to a Particular Deployment... we are connecting to something real, we need to be concrete not abstract."
Three steps: generate (RobotTwin.from_robot_description), connect (HardwareInterface.from_robot_description), calibrate.

robot_msgs owns the protocol (BackendConfig.build(rd, config, parameters) -> HardwareBackend); the simulators live here
(mujoco.py, simple.py; mock.py: state = command, a plan played in one jump of the clock, injected outcomes); the real one (real.py) is a thin layer over the rack's own guarded board stack (bam_rack_twin.hardware: the
bus lock, the rackq lease, the config and frame admission), never a raw moteus opener; remote.py is like_keras's attached backend.
Every module here imports its heavy dependency (bam_rack_twin, like_keras, moteus) lazily.
"""

from __future__ import annotations

from . import design
from .claw_twin import ClawTwinConfig, ClawWorld
from .commands import capped, servo_mode
from .fivebar_twin import FIVEBAR_WORLDS, FivebarTwinConfig, FivebarWorld
from .fullarm_twin import FullArmContactTwinConfig, FullArmContactWorld
from .mock import Fault, MockBackend, MockConfig, Outcome
from .mujoco import MjcfConfig, MujocoConfig, RackTwinBackend
from .real import RackBoardBackend, ReadInvalid, RealConfig
from .remote import RemoteConfig
from .simple import AnalyticalConfig, KinematicConfig
from .ur5e_twin import Ur5eTwinConfig, Ur5eWorld

__all__ = [
    "AnalyticalConfig", "ClawTwinConfig", "ClawWorld", "FIVEBAR_WORLDS", "Fault", "FivebarTwinConfig", "FivebarWorld",
    "FullArmContactTwinConfig", "FullArmContactWorld", "design", "KinematicConfig", "MjcfConfig", "MockBackend", "MockConfig", "MujocoConfig", "Outcome",
    "ReadInvalid", "RackBoardBackend", "RackTwinBackend", "RealConfig", "RemoteConfig",
    "Ur5eTwinConfig", "Ur5eWorld", "capped", "servo_mode",
]
