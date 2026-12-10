"""A component's datasheet ranges, looked up in robotparts by the parts its hardware folder names (`PartUse`), never retyped.

    from sim2real.hwi.datasheet import ranges
    ranges(spec)   # {"effort": (-12.8, 12.8, "N·m", "jmc-60asm200-5-1024c peak_torque x stepperonline-... gear_ratio"), ...}

Per state field of `robot_msgs.control.STATE_UNITS` (the component's kind), in SI after robotparts' own unit registry:

| field       | from                                                                                         |
|-------------|----------------------------------------------------------------------------------------------|
| position    | `ComponentSpec.position_range` (the description / hard stops; robotparts has no joint range) |
| velocity    | the motor's max_speed (and the gearbox's max_input_speed) / the reduction                    |
| effort      | the motor's peak_torque x the reduction (and the gearbox's own peak_torque)                  |
| voltage     | the driver's voltage_min .. voltage_max                                                      |
| temperature | the driver's temperature_range                                                               |
| fault       | never: a board code, not a quantity                                                          |

The reduction is the gearbox part's gear_ratio times `ComponentSpec.gear_ratio` (a design reduction that is not a gearbox part, e.g.
a cable drive; 1.0 otherwise). Where several stated limits bound one field, the tightest wins and every one is named in the source.

WHY "no datasheet" and not a guess (Zach's datasheet rule; risks list 2026-12-09): a field with no stated limit is returned as
``(None, None, unit, "no datasheet: <why>")`` and the range gate lists it as NOT CHECKED, never as passed.
"""

from __future__ import annotations

import math
from typing import Any

from robot_msgs.control import STATE_UNITS

NO_DATASHEET = "no datasheet"


def _parts():
    from .checkouts import ensure_checkouts  # noqa: PLC0415

    ensure_checkouts("robotparts")
    from robotparts import v2  # noqa: PLC0415

    return v2


def _registry_factor(unit: str) -> float | None:
    """robotparts' own SI factor for `unit`, when every registry key that knows the unit agrees on it (rpm on max_speed, which is not
    a registry key of its own). WHY the registry and never a factor typed here: robotparts owns its units."""
    from robotparts.types import _registry  # noqa: PLC0415

    factors = {float(units[unit]) for entry in _registry()["keys"].values() for units in (entry.get("units") or {},) if unit in units}
    return factors.pop() if len(factors) == 1 else None


def si(part: Any, key: str, unit: str | None = None) -> Any:
    """`part.si(key)`, else the raw value times robotparts' registry factor for its unit, else the raw value when it is already
    stated in `unit` (the driver's temperature_range in °C, a unit robotparts' registry has no row for), else None. A pair stays a
    pair."""
    value = part.si(key)
    if value is not None:
        return value
    spec = part.spec(key)
    if spec is None:
        return None
    factor = 1.0 if unit is not None and spec.unit == unit else _registry_factor(spec.unit)
    if factor is None:
        return None
    raw = spec.value
    if isinstance(raw, (int, float)) and not isinstance(raw, bool):
        return float(raw) * factor
    if isinstance(raw, (list, tuple)) and len(raw) == 2 and all(isinstance(v, (int, float)) for v in raw):
        return [float(raw[0]) * factor, float(raw[1]) * factor]
    return None


def _by_role(component: Any) -> dict[str, list[tuple[str, Any]]]:
    v2 = _parts()
    found: dict[str, list[tuple[str, Any]]] = {}
    for use in component.parts:
        found.setdefault(use.role, []).append((use.part_id, v2.get(use.part_id)))
    return found


def _first(parts: list[tuple[str, Any]], key: str, unit: str | None = None) -> tuple[str, Any] | None:
    for part_id, part in parts:
        value = si(part, key, unit)
        if value is not None:
            return part_id, value
    return None


def reduction(component: Any) -> tuple[float, str]:
    """(total reduction, its source): the gearbox part's gear_ratio x ComponentSpec.gear_ratio."""
    gearboxes = _by_role(component).get("gearbox", [])
    found = _first(gearboxes, "gear_ratio")
    ratio, sources = float(component.gear_ratio), []
    if found is not None:
        ratio *= float(found[1])
        sources.append(f"{found[0]} gear_ratio {found[1]:g}")
    if component.gear_ratio != 1.0:
        sources.append(f"ComponentSpec.gear_ratio {component.gear_ratio:g} ({component.sources.get('gear_ratio', 'the folder')})")
    return ratio, " x ".join(sources) or "no reduction stated (1:1)"


def ranges(component: Any) -> dict[str, tuple[float | None, float | None, str, str]]:
    """{field: (low, high, unit, source)} for every measured state field of `component` (a ComponentSpec); low/high None and the
    source starting with "no datasheet" when nothing states a limit (module docstring)."""
    units = STATE_UNITS[component.kind]
    roles = _by_role(component)
    motors, drivers, gearboxes = roles.get("motor", []), roles.get("driver", []), roles.get("gearbox", [])
    ratio, ratio_source = reduction(component)
    out: dict[str, tuple[float | None, float | None, str, str]] = {}

    if component.position_range is not None:
        low, high = component.position_range
        out["position"] = (low, high, units["position"],
                           f"ComponentSpec.position_range ({component.sources.get('position_range', 'the folder')})")
    else:
        out["position"] = (None, None, units["position"],
                           f"{NO_DATASHEET}: ComponentSpec.position_range is None "
                           f"({component.sources.get('position_range', 'the folder states none')}); robotparts has no joint range")

    if component.kind != "revolute":
        why = f"{NO_DATASHEET}: a {component.kind} joint's motor limits need a lead/pitch robotparts does not state"
        out["velocity"] = (None, None, units["velocity"], why)
        out["effort"] = (None, None, units["effort"], why)
    else:
        limits, sources = [], []
        motor = _first(motors, "max_speed")
        if motor is not None:
            limits.append(float(motor[1]) / ratio)
            sources.append(f"{motor[0]} max_speed / {ratio_source}")
        gear_in = _first(gearboxes, "max_input_speed")
        if gear_in is not None:
            limits.append(float(gear_in[1]) / ratio)
            sources.append(f"{gear_in[0]} max_input_speed / {ratio_source}")
        out["velocity"] = ((-min(limits), min(limits), units["velocity"], "min(" + "; ".join(sources) + ")") if limits else
                           (None, None, units["velocity"], f"{NO_DATASHEET}: no motor max_speed in robotparts"))
        limits, sources = [], []
        motor = _first(motors, "peak_torque")
        if motor is not None:
            limits.append(float(motor[1]) * ratio)
            sources.append(f"{motor[0]} peak_torque x {ratio_source}")
        gear = _first(gearboxes, "peak_torque")
        if gear is not None:
            limits.append(float(gear[1]))
            sources.append(f"{gear[0]} peak_torque (output)")
        out["effort"] = ((-min(limits), min(limits), units["effort"], "min(" + "; ".join(sources) + ")") if limits else
                         (None, None, units["effort"], f"{NO_DATASHEET}: no motor peak_torque in robotparts"))

    low, high = _first(drivers, "voltage_min"), _first(drivers, "voltage_max")
    out["voltage"] = ((float(low[1]), float(high[1]), units["voltage"], f"{low[0]} voltage_min .. {high[0]} voltage_max")
                      if low is not None and high is not None else
                      (None, None, units["voltage"], f"{NO_DATASHEET}: no driver voltage_min / voltage_max in robotparts"))
    temp = _first(drivers, "temperature_range", units["temperature"])
    out["temperature"] = ((float(temp[1][0]), float(temp[1][1]), units["temperature"], f"{temp[0]} temperature_range (the board)")
                          if temp is not None else
                          (None, None, units["temperature"], f"{NO_DATASHEET}: no driver temperature_range in robotparts"))
    for field, entry in out.items():
        low, high = entry[0], entry[1]
        if low is not None and not (math.isfinite(low) and math.isfinite(high) and low <= high):
            raise ValueError(f"{component.name}.{field}: datasheet range {low} .. {high} is not a range ({entry[3]})")
    return out


def effort_high(components: Any) -> tuple[float | None, str]:
    """The tightest datasheet effort limit over `components` and its source; (None, why) when one has none."""
    best: tuple[float, str] | None = None
    for component in components:
        low, high, unit, source = ranges(component)["effort"]
        if high is None:
            return None, f"{component.name}: {source}"
        if best is None or high < best[0]:
            best = (high, f"{component.name}: {source}")
    return (None, "no components") if best is None else best


def velocity_high(component: Any) -> tuple[float | None, str]:
    low, high, unit, source = ranges(component)["velocity"]
    return high, source


__all__ = ["NO_DATASHEET", "effort_high", "ranges", "reduction", "si", "velocity_high"]
