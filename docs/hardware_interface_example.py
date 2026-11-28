"""The CAN 11 pendulum through one robot_msgs HardwareInterface: generate, connect, calibrate (2026-11-28).

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src MUJOCO_GL=egl /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/docs/hardware_interface_example.py
    (add --calibrate for the sealed sim calibration, ~10 min)

Zach (Daily Note 2026-11-28): "sim2real first connects to it with a nominal robottwin then [calibrates], as sim2real lives on top of
this... So you get like a HardwareInterface to a Particular Deployment". Nothing here opens a bus: the real calibration is the dry run
(it writes the submission and says what would run).
"""

from __future__ import annotations

import sys
import tempfile

import numpy as np
from bam_rack_twin.description import station_description
from robot_msgs.control import HardwareInterface, ServoCommand

import sim2real
from sim2real.hardware import AnalyticalConfig, KinematicConfig, MujocoConfig, RealConfig, pendulum
from sim2real.real import RunsPending

# 1. generate: the robot's description (nominal, the same on every copy) -> a nominal RobotTwin
rd = station_description(11)
twin = sim2real.RobotTwin.from_robot_description(rd)

# 2. connect: a HardwareInterface to ONE copy (pendulum.ROBOT_CONFIG: can11_hinge on CAN 11, fdcanusb 272813EF), on a backend config
for backend in (MujocoConfig(), AnalyticalConfig(), KinematicConfig()):
    with HardwareInterface.from_robot_description(rd, backend, config=pendulum.ROBOT_CONFIG) as hw:   # parameters=None: rd's priors
        state = hw.read()
        step = ServoCommand(name=hw.joint_names, position=np.array(state.position) + np.radians(2.0), velocity=np.zeros(1))
        for _ in range(int(1.0 / hw.period_s)):
            hw.write(step)
        print(f"{hw!r}: 2 deg step, moved {np.degrees(float(hw.read().position[0] - state.position[0])):.2f} deg in 1 s")
hw = twin.connect(MujocoConfig())   # the same, from the twin: its values as parameters (the priors now, the calibrated ones once fitted)
hw.close()

# 3. calibrate: on the sim (the sealed world is a HardwareInterface too: hardware= swaps its backend) ...
if "--calibrate" in sys.argv:
    fitted = twin.calibrate(on="sim", truth="sealed")
    print(fitted.evaluate().summary())
    with fitted.connect(MujocoConfig()) as hw:   # the calibrated twin, connected: parameters = fitted.parameters
        print("calibrated twin connected:", hw.backend.twin.parameters.gravity_nm, "N.m gravity")

# ... and on real: through RealConfig (the rack's own guarded board stack) or an attached core; a dry run unless execute=True
try:
    twin.calibrate(on="real", hardware=RealConfig(), out=tempfile.mkdtemp(prefix="can11-real-"), callbacks=[])
except RunsPending as pending:
    print(str(pending).splitlines()[0])
    print("  would run:", pending.commands[0])
