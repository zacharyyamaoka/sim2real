"""Query-only reads of one rack board, and its reboot: run as a SCRIPT under a rack runner tree's python (moteus), never imported.

    <tree>/src/dev/bam_rack_twin/.venv/bin/python rack_board_io.py stamp  --port P --lock L --can-id 11 [--count 3]
    <tree>/src/dev/bam_rack_twin/.venv/bin/python rack_board_io.py q      --port P --lock L --can-id 11
    <tree>/src/dev/bam_rack_twin/.venv/bin/python rack_board_io.py reboot --port P --lock L --can-id 11

PYTHONPATH: the tree's bam_rack_twin (usb_wake) and a moteus_servo that has boot_stamp (the pinned one beside the rack's evidence).
Prints one JSON line. Exit 0 on an answer, 3 when the board does not answer, 2 when the bus lock is held.

WHY this and not reboot_check.py / moteus_servo.boot_stamp's CLI (2026-12-09, the pendulum short suite): the rack's fdcanusb runs
firmware 0.1-20261006+ since 2026-12-04, which drops the reply to the first frame after 1 s of USB idle (bam_rack_twin usb_wake's
WHY). A fresh process is always idle, so the stock one-shot boot stamp hung with no reply and Lane D's reboot_check.py (a hard-coded
``-if00``) could not find the adapter at all. Every exchange here goes through usb_wake.wake_fdcanusb, the fix the rack runner uses.
The reboot is the same ``d reset`` moteus_servo.diagnostics act sends, after a query that proves the board answers and is stopped.
"""

from __future__ import annotations

import argparse
import asyncio
import fcntl
import json
import sys
import time

TIMEOUT_S = 2.0


async def _open(port: str):
    import moteus
    from bam_rack_twin.hardware.usb_wake import wake_fdcanusb

    return wake_fdcanusb(moteus.Fdcanusb(path=port))


async def _query(controller):
    for _ in range(3):  # WHY retry: a dropped first reply is the adapter's, not the board's
        try:
            reply = await asyncio.wait_for(controller.query(), TIMEOUT_S)
        except asyncio.TimeoutError:
            reply = None
        if reply is not None and getattr(reply, "values", None):
            return reply
    return None


async def stamps(port: str, can_id: int, count: int, interval_s: float) -> list[dict]:
    import moteus
    from moteus_servo.boot_stamp import read_boot_stamp

    transport = await _open(port)
    try:
        controller = moteus.Controller(id=can_id, transport=transport)
        out = []
        for index in range(count):
            if index:
                await asyncio.sleep(interval_s)
            for _ in range(3):
                try:
                    out.append(await asyncio.wait_for(read_boot_stamp(controller, subject=f"rack CAN {can_id}"), TIMEOUT_S))
                    break
                except (asyncio.TimeoutError, RuntimeError):
                    continue
        return out
    finally:
        getattr(transport, "close", lambda: None)()


async def positions(port: str, can_id: int) -> list[dict]:
    import moteus

    transport = await _open(port)
    try:
        controller = moteus.Controller(id=can_id, transport=transport)
        rows = []
        for _ in range(5):
            reply = await _query(controller)
            if reply is not None:
                rows.append({"q_rev": float(reply.values[moteus.Register.POSITION]), "mode": int(reply.values[moteus.Register.MODE]),
                             "fault": int(reply.values[moteus.Register.FAULT]), "voltage": float(reply.values[moteus.Register.VOLTAGE])})
            await asyncio.sleep(0.05)
        return rows
    finally:
        getattr(transport, "close", lambda: None)()


async def reboot(port: str, can_id: int) -> dict:
    import moteus

    transport = await _open(port)
    try:
        controller = moteus.Controller(id=can_id, transport=transport)
        before = await _query(controller)
        if before is None:
            return {"done": False, "message": f"CAN {can_id} does not answer: nothing sent"}
        mode = int(before.values[moteus.Register.MODE])
        if mode != 0:  # only a stopped board (the pendulum hanging limp) is rebooted
            return {"done": False, "message": f"CAN {can_id} is in mode {mode}, not stopped: nothing sent"}
        stream = moteus.Stream(controller)
        sent = time.time()
        await asyncio.wait_for(stream.write_message(b"d reset"), TIMEOUT_S)  # write only: the board restarts and never answers it
        return {"done": True, "message": f"d reset sent to CAN {can_id}", "sent_wall_s": sent,
                "fault_before": int(before.values[moteus.Register.FAULT])}
    finally:
        getattr(transport, "close", lambda: None)()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("verb", choices=("stamp", "q", "reboot"))
    parser.add_argument("--port", required=True)
    parser.add_argument("--lock", required=True)
    parser.add_argument("--can-id", type=int, required=True)
    parser.add_argument("--count", type=int, default=1)
    parser.add_argument("--interval", type=float, default=0.3)
    args = parser.parse_args()
    with open(args.lock, "a") as handle:
        try:
            # a reboot takes the bus exclusively; reads share it (moteus_servo.diagnostics' convention)
            fcntl.flock(handle, (fcntl.LOCK_EX if args.verb == "reboot" else fcntl.LOCK_SH) | fcntl.LOCK_NB)
        except BlockingIOError:
            print(json.dumps({"refused": f"{args.lock} is held (a session owns the bus)"}))
            return 2
        try:
            if args.verb == "stamp":
                out = asyncio.run(stamps(args.port, args.can_id, args.count, args.interval))
            elif args.verb == "q":
                out = asyncio.run(positions(args.port, args.can_id))
            else:
                out = asyncio.run(reboot(args.port, args.can_id))
        finally:
            fcntl.flock(handle, fcntl.LOCK_UN)
    print(json.dumps(out, default=str))
    return 0 if out and (not isinstance(out, dict) or out.get("done")) else 3


if __name__ == "__main__":
    sys.exit(main())
