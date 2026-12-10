"""The one home of a unit's records on disk: ``<hardware folder>/calibration/``.

    calibration/
      2026-12-10T182000Z-calibration-3f9a1c2e.json   one dated file per record, never edited
      2026-12-10T182500Z-homed-b81e07d4.json
      latest.json                                     the pointer: which dated file is current, per kind, with its sha256

WHY dated files + a pointer (Zach's picked layout, 2026-11-29, bam_ws src/deployments/pendulum_can11/README.md): a new result is
a new file and the pointer moves to it, so nothing is ever edited and the undo is "point it back" (:func:`point_latest`).
WHY the pointer carries the file's sha256: a reader then never trusts a half-written, truncated or hand-edited record; it reads as
corrupt, which is never fresh.
WHY outside robot_msgs: its hardware-config contract (hwc/1, robot_msgs PEP 0003) is frozen and never reads calibration/; this
module is the slot's one reader and writer. See docs/peps/0002-per-unit-calibration-and-homed-record.md.
"""

from __future__ import annotations

import contextlib
import hashlib
import json
import os
import secrets
from pathlib import Path
from typing import Any, Iterator

from .calibration_record import CalibrationRecord
from .homed_record import HomedRecord
from .loaded_record import LoadedRecord
from .refused import RecordRefused

POINTER = "latest.json"
POINTER_SCHEMA = "sim2real.unit-record-pointer/1"
POINTER_WHAT = ("The records this unit runs with. Every record is its own dated file in this folder and is never edited; a new "
                "record is a new file and this pointer moves to it (undo = point it back).")
KINDS: dict[str, type] = {CalibrationRecord.KIND: CalibrationRecord, HomedRecord.KIND: HomedRecord}
Record = CalibrationRecord | HomedRecord


def calibration_dir(hardware_folder: str | os.PathLike[str]) -> Path:
    """The records' home inside a hardware folder (the hwc/1 slot of the same name)."""
    return Path(hardware_folder) / "calibration"


def encode(record: Record) -> bytes:
    """The exact bytes a record is stored as. Floats are written in Python's shortest round-trip form, so reading gives the same
    double back; NaN and infinity cannot be written (the dataclasses refuse them first)."""
    return (json.dumps(record.to_dict(), indent=1, sort_keys=True, allow_nan=False) + "\n").encode()


def file_name(record: Record) -> str:
    """``<stamp>-<kind>-<first 8 hex of the content's sha256>.json``: the same record always gets the same name."""
    stamp = record.stamp.strftime("%Y-%m-%dT%H%M%SZ")
    return f"{stamp}-{record.KIND}-{hashlib.sha256(encode(record)).hexdigest()[:8]}.json"


def _write_all(descriptor: int, data: bytes) -> None:
    view = memoryview(data)
    while view:
        view = view[os.write(descriptor, view):]


def _whole_temp_file(folder: Path, data: bytes, mode: int) -> Path:
    """Write ``data`` to a new hidden temp file in ``folder`` and flush it to disk; the caller links or renames it into place."""
    temp = folder / f".{secrets.token_hex(6)}.tmp"
    descriptor = os.open(temp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
    try:
        try:
            _write_all(descriptor, data)
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
    except BaseException:
        temp.unlink(missing_ok=True)
        raise
    return temp


def _flush_folder(folder: Path) -> None:
    descriptor = os.open(folder, os.O_RDONLY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


@contextlib.contextmanager
def _one_writer(folder: Path) -> Iterator[None]:
    """One writer at a time per folder, so two kinds written at once cannot lose each other's pointer entry.
    WHY a lock on the folder itself: no lock file is left in the hardware folder. Where fcntl is missing (Windows) writes are unlocked."""
    try:
        import fcntl  # noqa: PLC0415 -- not on Windows
    except ImportError:
        yield
        return
    descriptor = os.open(folder, os.O_RDONLY)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX)
        yield
    finally:
        os.close(descriptor)


def _no_constants(name: str) -> Any:
    raise ValueError(f"{name} is not a value a record can hold")


def _parse(data: bytes) -> Any:
    return json.loads(data.decode("utf-8"), parse_constant=_no_constants)


def _read_pointer(folder: Path) -> dict[str, Any]:
    """The pointer as a dict; ValueError when it is not a pointer. FileNotFoundError when there is none."""
    pointer = _parse((folder / POINTER).read_bytes())
    if not isinstance(pointer, dict) or pointer.get("schema") != POINTER_SCHEMA:
        raise ValueError(f"{POINTER} is not a {POINTER_SCHEMA} pointer")
    return pointer


def _move_pointer(folder: Path, kind: str, name: str, digest: str) -> None:
    try:
        pointer = _read_pointer(folder)
    except (OSError, ValueError):
        pointer = {}  # none yet, or unreadable: a readable one replaces it
    pointer = {"schema": POINTER_SCHEMA, "what": POINTER_WHAT,
               **{k: pointer[k] for k in KINDS if k in pointer}, kind: {"file": name, "sha256": digest}}
    temp = _whole_temp_file(folder, (json.dumps(pointer, indent=1, sort_keys=True) + "\n").encode(), 0o644)
    try:
        # WHY rename, never write in place: a reader sees the old pointer or the new one, whole, and nothing in between.
        os.replace(temp, folder / POINTER)
    except BaseException:
        temp.unlink(missing_ok=True)
        raise
    _flush_folder(folder)


def write(folder: str | os.PathLike[str], record: Record) -> Path:
    """Store ``record`` as a new dated file in ``folder`` (a ``calibration/`` slot) and move the pointer to it. Returns the file.

    Order matters and is the gate (G7): the dated file is written to a temp name, flushed, and linked under its final name; only
    then does the pointer move. A crash at any step leaves the previous pointer naming the previous whole file.
    Writing the same record twice is the same file. A DIFFERENT record may never take an existing file's name (RecordRefused).
    """
    if type(record) not in KINDS.values():
        raise RecordRefused(f"not a record: {type(record).__name__}")
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    data = encode(record)
    final = folder / file_name(record)
    with _one_writer(folder):
        temp = _whole_temp_file(folder, data, 0o444)  # read-only on disk: a dated file is never edited
        try:
            os.link(temp, final)  # fails if the name is taken, unlike a rename, which would silently overwrite
        except FileExistsError:
            if final.read_bytes() != data:
                raise RecordRefused(f"{final} already exists with different content; a dated file is never overwritten") from None
        finally:
            temp.unlink(missing_ok=True)
        _flush_folder(folder)
        _move_pointer(folder, record.KIND, final.name, hashlib.sha256(data).hexdigest())
    return final


def point_latest(folder: str | os.PathLike[str], dated_file: str | os.PathLike[str]) -> None:
    """Move the pointer back (or forward) to a dated file already in ``folder``: the undo of a write. The file must be a whole record."""
    folder = Path(folder)
    name = Path(dated_file).name
    try:
        data = (folder / name).read_bytes()
        parsed = _parse(data)
        record_type = next(cls for cls in KINDS.values() if isinstance(parsed, dict) and cls.SCHEMA == parsed.get("schema"))
        record_type.from_dict(parsed)  # a file that does not load as its own kind is never pointed at
        kind = record_type.KIND
    except (OSError, ValueError, TypeError, KeyError, StopIteration) as error:
        raise RecordRefused(f"{folder / name} is not a whole record: {error}") from error
    with _one_writer(folder):
        _move_pointer(folder, kind, name, hashlib.sha256(data).hexdigest())


def load_latest(folder: str | os.PathLike[str], kind: type) -> LoadedRecord:
    """The current record of ``kind`` (``CalibrationRecord`` or ``HomedRecord``) in ``folder``.

    Never raises for what is on disk: no folder, no pointer or no entry reads "missing"; anything unreadable, wrong-kind, edited
    or half-written reads "corrupt". Neither is ever fresh (:func:`is_fresh`).
    """
    if kind not in KINDS.values():
        raise TypeError(f"kind must be CalibrationRecord or HomedRecord, got {kind!r}")
    folder = Path(folder)
    try:
        pointer = _read_pointer(folder)
    except FileNotFoundError:
        return LoadedRecord(None, "missing", f"no {POINTER} in {folder}: nothing was ever recorded for this unit")
    except (OSError, ValueError) as error:
        return LoadedRecord(None, "corrupt", f"{folder / POINTER} cannot be read: {error}")
    entry = pointer.get(kind.KIND)
    if entry is None:
        return LoadedRecord(None, "missing", f"{folder / POINTER} names no {kind.KIND} record")
    if not isinstance(entry, dict) or not isinstance(entry.get("file"), str) or not isinstance(entry.get("sha256"), str):
        return LoadedRecord(None, "corrupt", f"{folder / POINTER}: the {kind.KIND} entry is not {{file, sha256}}")
    name = entry["file"]
    if Path(name).name != name or name.startswith(".") or name == POINTER:
        return LoadedRecord(None, "corrupt", f"{folder / POINTER}: {name!r} is not a dated file in this folder")
    path = folder / name
    try:
        data = path.read_bytes()
    except OSError as error:
        return LoadedRecord(None, "corrupt", f"the pointer names {name}, which cannot be read: {error}", path)
    if hashlib.sha256(data).hexdigest() != entry["sha256"]:
        return LoadedRecord(None, "corrupt", f"{name} is not the file the pointer was moved to (sha256 differs): edited or half-written", path)
    try:
        record = kind.from_dict(_parse(data))
    except (ValueError, TypeError, KeyError) as error:
        return LoadedRecord(None, "corrupt", f"{name} is not a {kind.SCHEMA} record: {error}", path)
    return LoadedRecord(record, "ok", f"{name}", path)
