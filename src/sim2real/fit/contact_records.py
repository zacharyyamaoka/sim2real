"""Probe contacts as the plain records the fit stage reads: one dict per contact, nothing imported from robot_skills.

    records = contact_records(contacts)     # a ProbeContacts (anything with .for_fit()), or the records themselves

A record is one measured contact: the probe sphere's CENTRE at contact on a named face of a scene element.

    touch            the contact's name (unique in one fit; residuals and leave-one-out errors are keyed by it)
    surface          "<element>:<face>", the resolved face key
    element          CollisionScene element id
    face             "p<i>:<face>": +x -x +y -y +z -z of box primitive i, +z / -z / side@<deg> of a cylinder
    how              "tap" | "follow"
    center_xyz_m     [x, y, z] probe-sphere centre at contact, scene frame
    approach         [x, y, z] unit direction the probe moved, or None when the record does not carry it
    probe_radius_m   the probe sphere's radius
    sigma_m          the executor's own estimate of the contact's noise, or None

These are robot_skills `ProbeContacts.for_fit()`'s keys. `touch_scene_result(...).for_fit()` records (no surface, how
or approach) read too: the missing keys get the defaults above, so one fit stage serves both.

WHY records and not the dataclass (tests/test_layers.py): fit/ is left of everything that knows a robot; it never
imports robot_skills, so the plan and the fit can change without each other.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import Any

__all__ = ["RECORD_KEYS", "contact_records"]

RECORD_KEYS = ("touch", "surface", "element", "face", "how", "center_xyz_m", "approach", "probe_radius_m", "sigma_m")
_REQUIRED = ("element", "face", "center_xyz_m", "probe_radius_m")


def contact_records(contacts: Any) -> list[dict[str, Any]]:
    """`contacts` as a new list of plain records with every RECORD_KEYS key (the input is not changed).

    `contacts`: any object with a `for_fit()` method returning the records, or a sequence of record mappings.
    A record with no `touch` is named by its index; a missing `surface` is "<element>:<face>"; a missing `how` is
    "tap". Raises KeyError for a record without element / face / center_xyz_m / probe_radius_m, and ValueError
    when two records share a `touch` name (the fits key their per-contact numbers by it)."""
    if hasattr(contacts, "for_fit"):
        contacts = contacts.for_fit()
    if isinstance(contacts, Mapping) or isinstance(contacts, (str, bytes)) or not isinstance(contacts, Sequence):
        raise TypeError(f"contacts must be a sequence of records or have for_fit(), got {type(contacts).__name__}")
    out: list[dict[str, Any]] = []
    seen: set[str] = set()
    for index, record in enumerate(contacts):
        missing = [key for key in _REQUIRED if key not in record]
        if missing:
            raise KeyError(f"contact record {index} has no {', '.join(missing)}")
        touch = str(record.get("touch", index))
        if touch in seen:
            raise ValueError(f"two contact records are named {touch!r}")
        seen.add(touch)
        center = [float(v) for v in record["center_xyz_m"]]
        if len(center) != 3:
            raise ValueError(f"contact {touch!r}: center_xyz_m needs 3 numbers, got {len(center)}")
        approach = record.get("approach")
        sigma = record.get("sigma_m")
        element, face = str(record["element"]), str(record["face"])
        out.append({"touch": touch, "surface": str(record.get("surface") or f"{element}:{face}"), "element": element,
                    "face": face, "how": str(record.get("how") or "tap"), "center_xyz_m": center,
                    "approach": None if approach is None else [float(v) for v in approach],
                    "probe_radius_m": float(record["probe_radius_m"]),
                    "sigma_m": None if sigma is None else float(sigma)})
    return out
