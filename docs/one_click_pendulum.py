"""One-click calibration of the 1-DOF pendulum (CAN 11), written as close to the V1 API as main runs TODAY.

Zach, Daily Note 2026-11-29: "get very concrete with what this code is actually looking like. Lets start with the 1 DOF rack with the
1 DOF pednulum ... write out all the code needed to do the 1 click calibration." The V1 target (vault: "Robot API — 5 Variants in Your
Own Verbs (2026-11-29)") is:

    rd_nominal = PendulumCan11().build()
    twin = RobotTwin.from_robot_description(rd_nominal)
    twin_calibrated = twin.calibrate(on="real", hardware=RealConfig(), config=pendulum.ROBOT_CONFIG)
    rd_calibrated = twin_calibrated.to_robot_description()

Every line below runs on main now, on the simulator (a hidden-truth world the fit never sees). Each `# TARGET` comment says what the V1
line will be and what is missing for it. The gaps are listed in the vault note "Sim2Real One-Click Pendulum — The Code (2026-11-29)".

    env -u VIRTUAL_ENV MUJOCO_GL=egl PYTHONPATH=/home/bam/sim2real/src:/home/bam/robot_skills/src:/home/bam/robot_msgs/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python /home/bam/sim2real/docs/one_click_pendulum.py

Device-free: nothing opens a serial port, CAN or a bus lock. Takes ~15-27 min (the rack twin replays at 30 kHz).
"""

from __future__ import annotations

import time

from bam_rack_twin.description import station_description
from robot_msgs.control import run_sequence
from sim2real import RobotTwin
from sim2real.hardware import pendulum
from sim2real.hardware.mujoco import MujocoConfig

from robot_skills import Home, homing_result


def main() -> None:
    started = time.monotonic()

    # 1. GENERATE: the nominal description.
    # TARGET: rd_nominal = PendulumCan11().build(), a bam_robot_descriptions RobotDescription whose actuator holds its part, and the
    # part's robot_models model (integrated_servo, rung M4.drivetrain) holds every parameter. Today: bam_rack_twin's StationDescription.
    rd_nominal = station_description(pendulum.CAN_ID)
    twin = RobotTwin.from_robot_description(rd_nominal)
    print(rd_nominal.summary())

    # 2. CONNECT: one robot_msgs HardwareInterface. Swap MujocoConfig() for RealConfig() and nothing else changes.
    hw = twin.connect(MujocoConfig())
    print(f"connected: {hw.backend_name}, period {hw.period_s * 1e3:.1f} ms, joints {list(hw.joint_names)}")

    # 3. HOME: a skill, pure: it returns a JointCommandSequence and never sees hw. run_sequence plays it.
    home = Home.for_robot(rd_nominal, pendulum.ROBOT_CONFIG)  # -> HomePendulumBottom
    with hw:
        homed = homing_result(run_sequence(hw, home(rd_nominal, pendulum.ROBOT_CONFIG)).result)
    print(f"homed: {homed.homed} ({type(home).__name__}) {homed.detail}")

    # 4. CALIBRATE: plays the schedule's excitation runs (robot_skills.calibration_sequence -> run_sequence -> robot_skills.identify),
    # the floor repeats and the held-out runs; returns a NEW twin. The nominal twin is unchanged.
    # TARGET: twin.calibrate(on="real", hardware=RealConfig(), out=..., execute=True). Wired, never run on the rack.
    twin_calibrated = twin.calibrate(on="sim")
    print(twin_calibrated.calibration_.summary())

    # 5. EVALUATE: held-out runs only, error / the floor of reality (the same input played 5x on the real thing).
    # TARGET: calibrate() attaches this as twin_calibrated.evaluation_, and twin.evaluate() on the NOMINAL twin works too (it plays the
    # floor and held-out runs, fits nothing). Today evaluate() refuses an unfitted twin.
    report = twin_calibrated.evaluate()
    print(report.summary())

    # 6. WRITE BACK.
    # TARGET: rd_calibrated = twin_calibrated.to_robot_description(): every fitted value lands on the actuator's part model, armature
    # and backlash included. Today it needs a bam_robot_descriptions RobotDescription, and the pendulum has none: the calibrated
    # values stay on the twin.
    for name, value in twin_calibrated.parameters[pendulum.SERVO].items():
        print(f"  {name:32s} {value}")

    # 7. VIEW. TARGET: twin_calibrated.show(), the held-out runs target / nominal / calibrated / real in Rerun (robot_msgs.viz.rerun).
    # Built for rigs (CalibrationResult.show); the pendulum tracer raises NotImplementedError.
    print(f"one click: {time.monotonic() - started:.0f} s, gates {[(g.id, g.passed) for g in report.gates]}")


if __name__ == "__main__":  # WHY: calibrate() replays in a process pool whose workers re-import this module
    main()
