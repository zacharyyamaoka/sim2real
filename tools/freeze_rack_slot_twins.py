"""Write src/sim2real/hardware/rack_slot_twins.py: frozen copies of the rack's four servo-slot twins (part 3, 2026-12-12).

Inputs, each recorded in the output:
- `resolved_dir`: <version>.resolved.json per twin, written by bam_rack_twin.pendulum_twin.twin_parameters(station, <version doc>, bus_v=24,
  power_config=board_power_config(station, at_s=<adopted_utc>)) on the pinned tree 41c8ca0c1 (the loader is not on bam_dev_pkgs main), plus
  pendulum_twin.today_rest; see the docstring of the generated module for the exact call;
- the rack record the board twin reads (record.json: the 2026-11-17 config-record of each board);
- bam_dev_pkgs 6b41bc35a's calibration/2026-12-11-camera-directions.json (board signs, stops);
- deployment-db's installs.jsonl (full board uuids, measured 2026-12-11);
- rack_2026-10-23/analysis/stop_can1.json (CAN 1's measured stop stiffness).

Usage: python tools/freeze_rack_slot_twins.py <resolved_dir> <record.json> <camera-directions.json> <installs.jsonl> <stop_can1.json>
"""

from __future__ import annotations

import hashlib
import json
import math
import pprint
import re
import sys
from pathlib import Path

SLOTS = {"shoulder_free": ("can12", 12, "can12-r8b"), "shoulder_hardstop": ("can13", 13, "can13-r6a"),
         "wrist_free": ("can14", 14, "can14-r4b"), "wrist_hardstop": ("can1", 1, "can1-r5p")}
OUT = Path(__file__).resolve().parents[1] / "src" / "sim2real" / "hardware" / "rack_slot_twins.py"


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main(resolved_dir: str, record: str, directions: str, installs: str, stop_can1: str) -> None:
    resolved_dir, record_p, directions_p, installs_p, stop_p = map(Path, (resolved_dir, record, directions, installs, stop_can1))
    rec = {c["can_id"]: c for c in json.loads(record_p.read_text())["components"] if c.get("can_id") is not None}
    cal = json.loads(directions_p.read_text())["stations"]
    rows = [json.loads(line) for line in installs_p.read_text().splitlines() if line.strip()]
    stop = json.loads(stop_p.read_text())
    out = {}
    for slot, (name, can_id, version) in SLOTS.items():
        res = json.loads((resolved_dir / f"{version}.resolved.json").read_text())
        p, board = res["parameters"], rec[can_id]
        twin_doc = json.loads(Path(res["twin_json"]).read_text())
        row, = [r for r in rows if r["parent"] == "one-dof-test-rack" and r["slot"] == slot and r["removed_at"] is None]
        full = re.search(rf"CAN {can_id} on fdcanusb 272813EF answers as board ([0-9a-f-]{{36}})", row["source"]).group(1)
        kt = float(re.search(r"kt_out ([0-9.]+) N\.m/A", p["sources"]["drive"]).group(1))
        c, d = board["moteus_config"], cal[slot]
        # Board frame first (as the calibration records them), then the joint frame (the description's +q), sign applied once:
        # q = board_sign x (board - origin). origin: the board reading at the description's q = 0 where the calibration records one
        # (CAN 13: "board = -0.2185 - q", the bolt is q = 0), else 0 (no CAD origin recorded: only the direction is known).
        sign = int(d["cad"]["board_sign"])
        relation = d["cad"].get("relation") or ""
        found = re.match(r"board = ([-+0-9.]+) - q", relation) or re.match(r"board = ([-+0-9.]+) \+ q", relation)
        origin = float(found.group(1)) if found else 0.0
        origin_note = (f"origin board {origin:+g} = q 0 from the calibration's relation '{relation}'" if found else
                       "no CAD origin recorded: q = board_sign x board (direction only)")
        stops = d.get("stops_rad") or {}
        board_lower, board_upper = stops.get("lower"), stops.get("upper")
        board_measured = [board_lower is not None, board_upper is not None]
        stops_note = d.get("method") or d.get("note") or ""
        if slot == "shoulder_hardstop":  # the free side runs the CAD arc from the bolt, up the board frame
            board_upper = round(board_lower + math.radians(d["upper_cad_arc_deg"]), 4)
            board_measured = [True, False]
            stops_note += f"; the far end = the bolt + the CAD arc {d['upper_cad_arc_deg']} deg (hardstops.json revolute_6), NOT measured"

        def to_joint(board_q):
            return None if board_q is None else round(sign * (board_q - origin), 6) + 0.0  # + 0.0: never a -0.0
        ends = [(to_joint(board_lower), board_measured[0], "board lower"), (to_joint(board_upper), board_measured[1], "board upper")]
        if sign < 0:
            ends.reverse()  # a negative sign swaps which board end is the joint's lower
        lower, upper = ends[0][0], ends[1][0]
        measured = [ends[0][1], ends[1][1]]
        joint_from = [ends[0][2], ends[1][2]]
        stiffness = [None, None]
        if slot == "wrist_hardstop":
            assert sign == 1 and joint_from[1] == "board upper"  # board upper is the joint upper: the stiffness side carries over
            # stop_can1.json pressed one stop: its contact 3994.535 mrad is the range's UPPER end (mujoco range_upper_rad) in the 10-23
            # frame, two rotor turns above today's +2.7374 (3.9945 - 2 x 0.6283); the lower stop's stiffness was never measured
            stiffness = [None, float(stop["stiffness_nm_rad"])]
        lugre = p["friction_lugre"]
        out[slot] = {
            "can_id": can_id, "version": version, "base_version": twin_doc["base_version"], "adopted_utc": twin_doc["adopted_utc"],
            "twin_json": res["twin_json"], "twin_json_sha256": sha(Path(res["twin_json"])), "resolved_label": res["label"],
            "resolved_version": p["version"], "drive_note": res["drive_note"],
            "armature_kg_m2": p["armature_kg_m2"], "damping_nm_s_rad": p["damping_nm_s_rad"],
            "friction_lugre": {k: lugre[k] for k in ("static_nm", "coulomb_nm", "stribeck_speed_rad_s", "stiffness_nm_rad", "damping_nm_s_rad")},
            "frictionloss_nm": p["frictionloss_nm"], "torque_scale": p["torque_scale"], "command_delay_s": p["command_delay_s"],
            "gravity_nm": p["gravity_nm"], "gravity_bottom_rad": p["gravity_bottom_rad"], "gravity_source": p["sources"].get("gravity"),
            "gear_stiffness_nm_rad": p["gear_stiffness_nm_rad"], "backlash_rad": p["backlash_rad"],
            "kt_nm_a": kt, "drive_source": p["sources"]["drive"], "current_limit": p["current_limit"], "voltage_limit": p["voltage_limit"],
            "power_limit": p["power_limit"],
            "rest_rad": to_joint(res["today_rest"][0]), "rest_board_rad": res["today_rest"][0],
            "rest_source": f"pendulum_twin.today_rest: board {res['today_rest'][0]} rad ({res['today_rest'][1]}, since "
                           f"{res['today_rest'][2]}) -> joint {to_joint(res['today_rest'][0])} rad (board_sign {sign:+d}; {origin_note})",
            "board": {"kp": c["kp"], "ki": c["ki"], "kd": c["kd"], "max_current_A": c["max_current_A"],
                      "rotor_to_output_ratio": c["rotor_to_output_ratio"], "max_voltage": c["max_voltage"],
                      "resistance_ohm": c["resistance_ohm"], "Kv": c["Kv"], "source": c["source"]},
            "board_uuid": board["controller_uuid"], "board_uuid_full": full,
            "board_sign": d["cad"]["board_sign"], "stops_rad": [lower, upper], "stops_measured": measured, "stops_board_rad": [board_lower, board_upper],
            "stops_note": f"{stops_note} | board frame {[board_lower, board_upper]} measured {board_measured} -> joint frame "
                          f"{[lower, upper]} measured {measured} (board_sign {sign:+d}; {origin_note})",
            "joint_origin_board_rad": origin if found else None, "joint_origin_note": origin_note,
            "stop_stiffness_nm_rad": stiffness,
            "stop_stiffness_source": (f"{stop_p} (sha256 {sha(stop_p)[:12]}): {stop['stiffness_nm_rad']} N.m/rad CI95 "
                                      f"{stop['stiffness_ci95_nm_rad']}, {stop['damping']}; the upper stop only" if slot == "wrist_hardstop"
                                      else "no stop contact measured"),
        }
    inputs = {"resolved_dir": str(resolved_dir), "record": f"{record_p} (sha256 {sha(record_p)})",
              "camera_directions": f"{directions_p} (sha256 {sha(directions_p)})", "installs": f"{installs_p} (sha256 {sha(installs_p)})",
              "stop_can1": f"{stop_p} (sha256 {sha(stop_p)})"}
    OUT.write_text(f'''"""The rack's four servo-slot twins, frozen (generated by tools/freeze_rack_slot_twins.py; do not edit by hand).

Each slot's adopted November twin (can12-r8b, can13-r6a, can14-r4b, can1-r5p under /archive/datasets/bam_rig/onedof_2026-11-15/sim/twins)
resolved by bam_rack_twin.pendulum_twin.twin_parameters(station, <version doc>, bus_v=24.0, power_config=board_power_config(station,
at_s=<adopted_utc>)) on the pinned tree /home/bam/.local/share/rack_trees/tree_41c8ca0c1 (bam_dev_pkgs 41c8ca0c1; the loader is not on
main); pendulum_twin.today_rest for the rest; the board config of record from the 2026-11-17 config-record; board signs and stops from
bam_dev_pkgs 6b41bc35a calibration/2026-12-11-camera-directions.json; full uuids from deployment-db installs.jsonl (read 2026-12-11).
WHY frozen copies and not a live load: the loader lives on a pinned side tree, and station() must not drift from the twins of record.
"""

INPUTS = {pprint.pformat(inputs, width=130, sort_dicts=True)}

SLOT_TWINS = {pprint.pformat(out, width=130, sort_dicts=True)}
''')
    print(OUT)


if __name__ == "__main__":
    main(*sys.argv[1:])
