"""A twin's calibration as data: its excitation runs as robot_msgs JointCommandSequences.

    sequences = excitation_sequences(twin.description)        # pure: the same description gives the same sequences, byte for byte

WHY (Zach, Daily Note 2026-11-28, after "## APi feedback"): "it doesn't feel functional to pass in a hardware thing... All of our skills
basically will output a static description, they output like a policy and then we pass that to the controllers or directly to the
hardware interface... So all the skills become like these pure functional things, very lightweight. They don't need to know about the
hardware interface. So the calibration skill should... output a joint command sequence, which we pass the joint command controller...
What we lose here is the ability to dynamically change but that is exactly the entire point. If you want behavioral changes at the top
level, that's the behavior tree... lower level behavior, that's why I have the joint controller. This is a classic tiered architecture."
robot_skills.calibration_sequence returns these; robot_msgs.control.run_sequence plays them; robot_skills.identify fits the states.

One sequence per run, never one for the schedule: each run starts from its own pose under its own board settings (a simulator is put
at the run's start; a real robot approaches it), and the train / held-out split keys runs by name, so a run is the unit.
The runs are the pendulum tracer's planned schedule (its pipeline's plan(), the runs sim2real.calibration.plan's routines read), in
name order, as replay() plays them.
"""

from __future__ import annotations

from typing import Any


def _tracer(description: Any):
    """(pipeline module, sysid description, its plan, the synthetic tapes by run, the station's board gains) for `description`."""
    from ..twin import _sysid  # noqa: PLC0415  WHY lazy: sysid is an app folder on bam_rack_twin's venv (twin.py's WHY)

    description = getattr(description, "description", description)  # a RobotTwin, or its description
    sysid_describe, oracle, _, _ = _sysid()
    module = oracle.example_module(description.id)
    d = sysid_describe.load(description.id)
    plan = module.plan(d)
    runs = module.synthetic_runs(d, plan, plan.train + plan.held_out)
    return module, d, plan, runs, module._rack()[2].output_pid()


def excitation_sequences(description: Any, config: Any = None) -> tuple:
    """`description`'s excitation runs (a sim2real Description or a RobotTwin), one JointCommandSequence each, in run-name order:
    every row of the run's command tape on the description's joint, under the run's cap and gains (sim2real.hardware.tape.tape_sequence).
    `config`: a CalibrationConfig steers which routines fit, never what runs on the pendulum tracer, so only None is taken."""
    if config is not None:
        raise NotImplementedError("the pendulum tracer plays one schedule (its pipeline's plan()); CalibrationConfig steers its routines, "
                                  "through RobotTwin.calibrate(config=), not the runs")
    from ..hardware.tape import board_pid, tape_sequence  # noqa: PLC0415

    module, _, _, runs, pid = _tracer(description)
    return tuple(tape_sequence(runs[name], board_pid(runs[name], pid), module.JOINT, name) for name in sorted(runs))


def tapes(description: Any) -> dict:
    """The synthetic command tapes behind excitation_sequences, by run name (what the sim world's sensors read alongside the states)."""
    return _tracer(description)[3]


__all__ = ["excitation_sequences", "tapes"]
