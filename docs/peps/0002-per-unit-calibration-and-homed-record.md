---
type: decision
id: "0002"
title: "Per-unit calibration and homed record: one contract, one home, one reader"
package: sim2real
status: accepted
date: 2026-12-10
tags: [decision]
supersedes:
superseded_by:
related: ["[[0001-sim2real-docs-site-and-calibrate-backend]]", "[[Decisions/robot_msgs/0003-hardware-component-contract-v1|robot_msgs 0003]]"]
---

# PEP 0002 — Per-unit calibration and homed record: one contract, one home, one reader

- **Status:** accepted (dispatcher, 2026-12-10). A contract barrier for Milestone 2: it lands alone, before any calibration,
  homing or bring-up-tree lane reads or writes a unit's state.
- **Schemas:** `sim2real.unit-calibration/1`, `sim2real.unit-homed/1`, `sim2real.unit-record-pointer/1`.
- **Code:** `src/sim2real/unit_record/` (standard library only). **Gate:** `tests/test_unit_record.py`, committed before the code.

## Verdict

What a calibration found for one physical unit, and whether and when that unit was homed, is **one record contract with one
home on disk and one reader**:

- **Contract:** two frozen Python dataclasses, `CalibrationRecord` and `HomedRecord` (one dataclass per file).
- **Home:** `<hardware folder>/calibration/`, holding one dated file per record, never edited, plus `latest.json`, a pointer
  that says which dated file is current for each kind.
- **Reader:** `sim2real.unit_record.read_state(...)`. Nothing else parses these files.

It lives in sim2real, outside robot_msgs. robot_msgs' hardware-config contract (`hwc/1`) stays frozen and still never reads
`calibration/`.

## Context

The Milestone 2 map (2026-12-10) found four different proposed owners for this record and two proposed folders:

| who proposed | where the reader would live |
|---|---|
| part-levels and calibration maps | robot_msgs `control/hardware_folder.py` |
| derived-parts map | sim2real or bam_robot_descriptions, "so hwc/1 stays frozen" |
| behaviour-tree map | robot_skills `tasks/deployment_folder.py` |
| homing map | robot_models.homing, for the homed half |

Standing decisions this record keeps:

- robot_msgs PEP 0003 (2026-12-09): `hwc/1` is frozen; `calibration/` is "a slot, not a mechanism", excluded from the folder
  hash so a new calibration or a re-home never invalidates `hardware.lock.json`; any change to the folder reader is `hwc/2`.
- robotparts PEP 0008 §2: "Calibration belongs to one unit, not the part"; calibrated values live in the hardware folder.
- Zach, 2026-11-29 (bam_ws `src/deployments/pendulum_can11/README.md`): a calibration is dated files that are never edited plus
  a `latest.json` pointer; the undo is to point it back.
- Zach, 2026-11-14 (memory `feedback-homed-is-state`, `feedback-home-once-per-power-up`): the homed map is state, valid until
  the next power-up; home once per power-up.
- Zach's type rule: hand-authored domain records are frozen Python dataclasses, one per `.py`; JSON is generated from them.

## Options

| option | for | against | taken |
|---|---|---|---|
| A. reader in robot_msgs `hardware_folder.py` | the slot's owner reads its own slot | moves a contract frozen the day before (`hwc/2`), while Milestone 1 is writing in robot_msgs | no |
| B. homed half in robot_models.homing, calibration half elsewhere | homing types already live there | two homes and two readers for one question ("is this unit ready?"); robot_models is held by Milestone 1 | no |
| C. reader in robot_skills | the bring-up tree is the first consumer | the record would sit above sim2real's `calibrate()`, which must write it; robot_skills' root import is heavy today | no |
| D. one stdlib-only module in sim2real | sim2real already owns the calibration record (`sim2real.calibration/1`, PEP 0001) and sits above every layer that produces values; nothing frozen moves; any process can read a record with no dependency | consumers below sim2real that want the record import sim2real (the module imports nothing else from it, so it can be lifted out unchanged later) | **yes** |

## Decision

### 1. The records

`CalibrationRecord` (`sim2real.unit-calibration/1`):

| field | what |
|---|---|
| `unit` | `UnitIdentity`: `unit_id` (the Deployment DB key, `moteus:e68d08fb`), `board_uuid_prefix` (what the board reports), `part_ids` (the robotparts ids the hardware folder names) |
| `description_hash` | the hash of the nominal description the values were fitted against |
| `created_utc` | when the record was made, `2026-12-10T18:20:00Z` |
| `values` | `"<joint>.<name>"` → `FittedValue(value, unit, basis, source_run, date)` |
| `source_run`, `note` | the run that produced the record; free text |

The shared value names and their stored units (`parameter_names.py`; the list grows by addition):

| name | unit | meaning |
|---|---|---|
| `encoder_zero_offset` | rad | joint angle = sign × board angle + this offset |
| `joint_sign` | 1 | +1 or −1 |
| `kt_scale` | 1 | measured torque constant ÷ datasheet torque constant |
| `coulomb_friction` | N.m | the constant part of friction torque |
| `viscous_friction` | N.m.s/rad | friction torque per unit joint speed |
| `armature` | kg.m^2 | rotor inertia reflected to the joint |
| `gravity_moment` | kg.m | mass × distance from the axis to the centre of mass (× g = torque at horizontal) |
| `backlash` | rad | free play at the joint |

`basis` is one of `measured` (read directly off the unit), `identified` (fitted from the unit's recorded motion), `estimated`
(derived, not from this unit's data): robot_msgs' Basis words. Data is SI; a unit of `deg` is refused when the value is built.
Degrees appear only in `describe(record)`, the text a person reads.

`HomedRecord` (`sim2real.unit-homed/1`):

| field | what |
|---|---|
| `unit`, `description_hash` | as above |
| `boot_id` | the identity of the power-up the zero was found on (the boards' uptime origin) |
| `zero_generation` | how many times the zero has moved (robot_skills `power_on.next_zero_generation`) |
| `homed_utc` | when |
| `joints` | `HomedJoint(joint, zero_offset_rad, spread_rad, method, n_evidence)` each |
| `source_run`, `note` | the homing run; free text |

### 2. The home on disk

```
<hardware folder>/calibration/
  2026-12-10T182000Z-calibration-3f9a1c2e.json    one dated file per record, written read-only, never edited
  2026-12-10T182500Z-homed-b81e07d4.json
  latest.json                                      {"calibration": {"file", "sha256"}, "homed": {"file", "sha256"}}
```

- A new result is a new file; the pointer moves to it. `point_latest(folder, file)` is the undo.
- The file name is the record's own stamp, its kind, and the first 8 hex digits of its content hash, so the same record is
  always the same file and a different record can never take an existing name (`RecordRefused`).
- The pointer carries the dated file's sha256. A reader that finds a different hash reads "corrupt".
- Write order: dated file to a hidden temp name → flush to disk → hard-link under the final name → flush the folder → pointer to a
  temp name → flush → rename over `latest.json`. A crash at any step leaves the old pointer naming the old whole file.
- One writer at a time per folder (an advisory lock on the folder itself, so no lock file is left behind).

The pendulum's folder of record is bam_ws `src/core/bam_robot_descriptions/hardware/pendulum_can11/`. It is not on
`origin/main` yet, so nothing was written there; the tests build a tmp folder of the same shape.

### 3. The reader and the four functions

```python
from sim2real.unit_record import read_state, calibration_dir
state = read_state(calibration_dir(hardware_folder), unit, description_hash, now=now, boot_id_now=boot_id)
state.calibrated, state.homed        # booleans; state.calibration.reason / state.homing.reason say why not
params = state.params(nominal)       # a new dict: nominal, then the calibration if fresh, then the homed zero if fresh
```

- `write(folder, record) -> Path`
- `load_latest(folder, CalibrationRecord | HomedRecord) -> LoadedRecord` — never raises for what is on disk; "missing" or "corrupt".
- `is_fresh(record, unit, description_hash, max_age, *, now, boot_id_now=None) -> Freshness(fresh, code, reason)` with codes
  `fresh, missing, corrupt, wrong_unit, description_changed, new_boot, boot_unknown, from_the_future, too_old`.
  A `Freshness` raises on `bool(...)`, so `if verdict:` cannot read a refusal as a yes.
- `apply(nominal, record, *, description_hash=None) -> dict` — a new parameter set; `nominal` is untouched; a record value that
  names no nominal parameter raises `KeyError` (never a silent skip, the rule `with_parameters` already follows).
- `params_hash(params)` — the default `description_hash` for a nominal held as plain `"<joint>.<name>" → value` pairs. A caller
  with a richer description passes that description's own content hash instead; the record only compares the string.

Rules the reader enforces:

1. Anything missing or unreadable is **not fresh**, and `params(nominal)` is then the nominal, value for value.
2. A record for another unit is refused. A swapped part is another unit: a new gearbox means new friction, backlash and zero.
3. A record fitted against another description is stale, **for both kinds**. WHY homed too: the zero is defined against the
   description's q = 0; failing closed costs one re-home, failing open costs a wrong zero.
4. A different boot id invalidates **homed only**. Boards that cannot tell their boot count as a power cycle
   (robot_skills `power_on.homing_stale_reason`'s rule). The boot id plays no part in a calibration verdict.
5. When both are fresh the homed zero is applied last. It is the newer statement about where zero is on this boot; the
   calibration's own `encoder_zero_offset` is what holds when the unit is not homed (for an encoder that keeps its frame across
   power cycles, that offset is the lasting one).

### 4. Which HomingResult survives

Two types are called `HomingResult` today:

| type | fields | what it really is |
|---|---|---|
| `robot_models.homing.HomingResult` | `zeros`, `backlash`, `stops`, `evidence`, `rung` | what the homing fit concluded, with the evidence to re-derive it without moving |
| `robot_skills.skills.home.result.HomingResult` | `homed`, `detail`, `evidence`, `zero`, `stops` | the outcome of one run of the Home skill |

- **`robot_models.homing.HomingResult` keeps the name.** It is the lower layer, it carries the evidence, and `corrected(table)`
  depends on it.
- **robot_skills' type is a run outcome and should be renamed** (`HomeOutcome`) by a robot_skills lane. Until then it is read as
  "the run verdict that wraps a zero". This PEP edits neither repo.
- **Neither is the stored state.** A homing run ends by writing a `HomedRecord`; the full evidence stays in the run's own folder,
  named by `source_run`.

How each maps onto `HomedRecord` (the Home leaf's write-through, a later lane):

| HomedRecord | from robot_models `HomingResult` | from robot_skills `HomingResult` |
|---|---|---|
| a record is written at all | always (a fit that fails raises) | only when `homed` is true; a refusal writes nothing |
| `joints[i].joint` | `zeros[i].joint` | each key of `zero` |
| `joints[i].zero_offset_rad` | `zeros[i].offset_rad` | `zero[joint]` |
| `joints[i].spread_rad` | `zeros[i].spread_rad` | the repeat spread in `evidence`; a run that measured none may not write 0 without saying so in `method` |
| `joints[i].n_evidence` | `zeros[i].n_evidence` | the number of repeats in `evidence` |
| `joints[i].method` | `rung` and `zeros[i].sides`, in words | the skill's name, in words |
| `note` | — | `detail` |
| `boot_id`, `zero_generation`, `unit`, `description_hash` | the caller: the boards' boot identity now, `next_zero_generation`, the hardware folder's identity |

The other shapes already on disk and how they map (readers for them are later lanes; none is written by this one):

| existing | maps to |
|---|---|
| `pendulum-calibration/1` + `pendulum-calibration-pointer/1` (bam_ws `origin/main` `src/deployments/pendulum_can11/calibration/`): `board_at_hanging_rad`, status provisional | a `CalibrationRecord` with `can11_hinge.encoder_zero_offset = −sign × board_at_hanging_rad`, basis `estimated` (no camera check); `applies_to.board_uuid` → `unit.board_uuid_prefix` |
| `bam-homed/1` (`/archive/datasets/bam_rig/full_arm/homed/latest.json`, the five-bar arm) | one `HomedRecord` per board unit; per joint `sign` belongs in the `CalibrationRecord` |
| the bring-up tree's blackboard keys `homed`, `zero_generation`, `homed_at_s`, `calibrated` | `state.homed`, `homed_record.zero_generation`, `homed_record.stamp.timestamp()`, `state.calibrated` |
| robot_skills `power_on` `homing = {boot_id, zero_generation, zero_since_s}` | `homed_record.boot_id`, `.zero_generation`, `.stamp.timestamp()` |
| `sim2real.calibration/1` (PEP 0001, the run record of `calibrate()`) | stays the run's record; its fitted parameters are exported into a `CalibrationRecord`, with the run's id as `source_run` |

## Gate

`tests/test_unit_record.py`, committed red before the module (7570bb1). Each gate was then broken on purpose in a copy of the
module; the table is that mutation run (23 mutations, 23 red, each on the gate named; the unmutated copy passes 36 of 36).

| gate | what must hold | a mutation that turned it red |
|---|---|---|
| G1 | a round trip in a new process (`python -I -S`, standard library only) reproduces every value bit for bit | values rounded to 12 digits on write; NaN accepted |
| G2 | deleting the record → nominal exactly; calibrated and homed read false | `apply` writing into the nominal; a stale record still carried into `params` |
| G3 | a record for another unit is refused | unit never compared; parts left out of the identity |
| G4 | a description hash mismatch is stale; an old record is stale only past `max_age` | hash never compared; `max_age` ignored |
| G5 | a missing or corrupt file never reads fresh (the all-inputs-missing test, 8 corruptions, a pointer reaching outside the folder, a record of another schema version) | a missing record judged fresh; the dated file's sha256 not checked; a pointer allowed outside the folder; the schema not checked (each kind) |
| G6 | a newer boot id invalidates homed, never calibration | boot id never compared; boot id applied to calibration too; unknown boot reads homed; one kind's write dropping the other's pointer entry |
| G7 | the pointer never names a half-written file | pointer moved before the dated file exists; dated file written in place; an existing dated file overwritten; pointer written in place |
| G8 | hidden truth: seeded noise on the pendulum's nominal, the truth written to a record, `params` gives back the truth's gravity torque at horizontal within 1e-9 (5 seeds) | the gravity moment not applied |

Two changes to the ruler after the module existed, each committed on its own and each making the gate stricter:

- 4f9d507: the "one digit of a value was edited" corruption searched for a text that is not what is stored, so it changed
  nothing and would have passed against any reader. It now edits a stored digit, and every corruption case asserts that it
  changed bytes on disk.
- ceddd48: the first mutation run (22 mutations) left two survivors. Removing the "file must be in this folder" check and
  removing the schema check both stayed green, because the sha256 check and the field-name check caught the same test cases
  first. Two new cases isolate each check (a whole record outside the folder with a correct sha256; a file with every field
  right and only the schema line different). The module passed both unchanged.

## Consequences

- Calibration, homing and bring-up-tree lanes import `sim2real.unit_record` and nothing else for a unit's state. The Home leaf and
  the calibration promote step call `write`; `IsHomed` / `IsCalibrated` call `read_state`.
- The hardware folder's lock is untouched by any write here (robot_msgs PEP 0003 excludes `calibration/` from the hash).
- `apply` returns plain `"<joint>.<name>" → SI value` pairs. Turning those into `RobotDescription.with_parameters(...)` values
  (with basis and source) and into a `ComponentSpec`'s sign and offset is the consumer's adapter, in its own lane: it needs
  bam_robot_descriptions and robot_msgs, which this module must not import.
- Not built here, on purpose: readers for `pendulum-calibration/1` and `bam-homed/1`; the exporter from `sim2real.calibration/1`;
  a Deployment DB index of records by unit; the rename in robot_skills.
- **Known limit of v1:** a `UnitIdentity` names one board. A multi-board arm is one hardware folder per board unit today; an
  identity that spans boards would be an added field, with its own record.
- Undo: `git revert` of the landing commit; nothing on disk outside test tmp folders was written.
