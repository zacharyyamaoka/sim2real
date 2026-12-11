"""Play CAN11's deployed 1× command schedule on a fresh simulation of the station."""
from __future__ import annotations

import dataclasses
import json
from importlib.resources import files

import numpy as np
from robot_msgs.control import HardwareInterface, ServoCommand
from robot_msgs.std import Header


def play(station, plant) -> dict:
    from .mujoco import MujocoConfig

    tape = json.loads(files("sim2real").joinpath("data/can11_p4_command.json").read_text())
    target, velocity, feedforward, integral_scale = np.asarray(tape["commands"]).T
    period = tape["tick_s"]
    stamps = np.arange(len(target)) * period
    # The deployed plan starts at its declared absolute board angle after preflight. Replay from that same start.
    backend = plant.hw.backend_config.for_run(initial_rad=tape["origin_rad"], period_s=period)
    stamped = isinstance(backend, MujocoConfig)
    if stamped:
        backend = dataclasses.replace(backend, clock="stamps", integral_scale=lambda stamp: integral_scale[round(stamp / period)])
    stiffness = station.kp_nm_rad * tape["kp_scale"]
    damping = station.kd_nm_s_rad * tape["kd_scale"]
    measured = []
    with HardwareInterface.from_robot_description(None, backend, config=plant.hw.config, parameters=plant.hw.parameters) as hw:
        for stamp, position, speed, effort in zip(stamps, target, velocity, feedforward, strict=True):
            # Both readings belong to the target stamp. A step-clock write advances to the next tick;
            # a stamped write advances to its own tick and latches there, as the rack's tape replayer does.
            if not stamped:
                measured.append(float(hw.read().position[0]))
            hw.write(ServoCommand(name=hw.joint_names, header=Header(stamp=float(stamp)), position=[position], velocity=[speed],
                                  feedforward_effort=[effort], stiffness=[stiffness], damping=[damping], max_effort=[tape["cap_nm"]]))
            if stamped:
                measured.append(float(hw.read().position[0]))
    return {"name": "CAN11 speed sweep v2, step 11", "time_factor": 1.0, "t": stamps, "q_target": target,
            "q": np.asarray(measured), "plan_sha256": tape["sha256"], "runner_commit": tape["runner"]}
