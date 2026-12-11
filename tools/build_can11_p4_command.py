"""Generate the portable P4 command input with the deployment runner's commands_for. No observations or hardware."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from bam_rack_twin import pendulum_twin

PLAN_SHA = "d147ef907c864adca67b3e1c3d2171c2e832118b1b37da287e113db98d996588"
RUNNER_SHA = "bcfa5afe0136a0af9eb5c7221ec552a25271a965"


def build(plan_path: Path, output: Path) -> None:
    plan = plan_path.read_bytes()
    if hashlib.sha256(plan).hexdigest() != PLAN_SHA:
        raise ValueError("the source plan differs from the deployment's CAN11 speed sweep v2")
    step = json.loads(plan)["steps"][10]
    commands = pendulum_twin.commands_for(pendulum_twin.runner_arguments(step), step["origin_rad"])
    metadata = dict(source_plan=plan_path.name, sha256=PLAN_SHA, step=11, runner=RUNNER_SHA, tick_s=0.01,
                    origin_rad=step["origin_rad"], kp_scale=commands.kp_scale, kd_scale=commands.kd_scale,
                    cap_nm=step["cap_nm"], columns=["target_rad", "velocity_rad_s", "feedforward_nm", "integral_scale"])
    velocity = commands.qd_cmd if commands.qd_cmd is not None else commands.qd_target
    rows = zip(commands.q_target, velocity, commands.ff_model_nm, commands.ilimit_scale, strict=True)
    lines = ["    " + json.dumps(list(row)) for row in rows]
    output.write_text(json.dumps(metadata, indent=2)[:-2] + ',\n  "commands": [\n' + ",\n".join(lines) + "\n  ]\n}\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    build(args.plan, args.output)
