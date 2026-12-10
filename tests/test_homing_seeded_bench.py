"""tools/homing_seeded_bench.py's gate: a change may not put a start the reference homed cleanly over a ceiling, or time it out."""

from __future__ import annotations

import importlib.util
from pathlib import Path

TOOL = Path(__file__).resolve().parents[1] / "tools" / "homing_seeded_bench.py"
CEIL = {"J2": 85.9, "W1": 85.9}


def _tool():
    spec = importlib.util.spec_from_file_location("homing_seeded_bench", TOOL)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _line(i, outcome, **peaks):
    return {"index": i, "outcome_class": outcome, "outcome": outcome, "peak_speed_deg_s": {"J2": 10.0, "W1": 10.0, **peaks},
            "speed_ceiling_deg_s": CEIL, "worst_zero_deg": 0.01,
            # WHY a full joint set (round 3): the gate now refuses a homed line that reports no zero for a joint
            "zero_error_deg": {j: 0.01 for j in ("J1", "J2", "C1", "W1", "W2", "W3", "CLAW")}}


def test_the_gate_names_a_cleanly_homed_start_now_over_a_wrist_ceiling_or_timed_out():
    bench = _tool()
    before = [_line(1, "homed"), _line(2, "homed"), _line(3, "tripped", J2=120.0), _line(4, "homed", W1=100.0), _line(5, "homed")]
    after = [_line(1, "homed", W1=103.0), _line(2, "timeout"), _line(3, "homed", W1=90.0), _line(4, "homed", W1=110.0),
             _line(5, "homed")]
    bad = bench.regressions(before, after)
    assert len(bad) == 2 and bad[0].startswith("start 1:") and bad[1].startswith("start 2:"), bad
    assert bench.regressions(before, before) == []


# ---- homing-fixes (2026-12-09, adversarial review): the gate could not fail ----
# The review mutated runs/homing/before_07.jsonl as the after-file and every one of these returned "no regression", rc 0: every homed
# start tripped, every homed start refused, every start silently wrong (a 5 deg zero error), an empty after-file, a partial after-file,
# an empty reference. A gate is first tested on what must not pass.

import json  # noqa: E402

import pytest  # noqa: E402

REAL = Path(__file__).resolve().parents[1] / "runs" / "homing"


def _reference(n=20):
    """A reference like the bench's: mostly homed, a few tripped / refused / infeasible, every line stamped."""
    kinds = {3: "tripped", 7: "refused", 11: "infeasible", 15: "timeout"}
    out = []
    for i in range(n):
        line = _line(i, kinds.get(i, "homed"))
        line.update(start=f"start {i}", seed=20261207, row="park_first+witness+J1 @ READY",
                    zero_error_deg={"J2": 0.01, "C1": -0.02} if line["outcome_class"] == "homed" else {"J2": None})
        out.append(line)
    return out


def _mutate(lines, fn):
    return [fn(dict(x)) for x in lines]


def _first_homed(lines, fn):
    first = next(x["index"] for x in lines if x["outcome_class"] == "homed")
    return [fn(dict(x)) if x["index"] == first else x for x in lines]


def _every_homed(outcome):
    return lambda x: {**x, "outcome_class": outcome, "outcome": outcome} if x["outcome_class"] == "homed" else x


def _silently_wrong(x):
    if x["outcome_class"] != "homed":
        return x
    return {**x, "worst_zero_deg": 5.0, "zero_error_deg": {**x["zero_error_deg"], "C1": 5.0}}


MUTANTS = {
    "every homed start tripped": lambda ref: _mutate(ref, _every_homed("tripped")),
    "every homed start refused": lambda ref: _mutate(ref, _every_homed("refused")),
    "every homed start timed out": lambda ref: _mutate(ref, _every_homed("timeout")),
    "every homed start an error": lambda ref: _mutate(ref, _every_homed("error")),
    "every start silently wrong (5 deg)": lambda ref: _mutate(ref, _silently_wrong),
    "a zero error only in zero_error_deg": lambda ref: _mutate(ref, lambda x: {**x, "zero_error_deg": {"C1": 5.0}}
                                                                if x["outcome_class"] == "homed" else x),
    "a homed start with no zero error to check": lambda ref: _first_homed(ref, lambda x: {**x, "worst_zero_deg": None, "zero_error_deg": {}}),
    "one homed start tripped": lambda ref: _first_homed(ref, lambda x: {**x, "outcome_class": "tripped"}),
    "an empty after-file": lambda ref: [],
    "a partial after-file": lambda ref: ref[: len(ref) // 2],
    "a start missing": lambda ref: [x for x in ref if x["index"] != 4],
    "a start duplicated": lambda ref: ref + [ref[4]],
    "an extra start": lambda ref: ref + [{**ref[0], "index": 999}],
    "another seed": lambda ref: _mutate(ref, lambda x: {**x, "seed": 20261206}),
    "other starts under the same indices": lambda ref: _mutate(ref, lambda x: {**x, "start": "something else"}),
}


@pytest.mark.parametrize("mutant", sorted(MUTANTS))
def test_the_gate_fails_every_mutant(mutant):
    bench = _tool()
    reference = _reference()
    bad = bench.regressions(reference, MUTANTS[mutant](reference))
    assert bad, f"{mutant}: the gate passed it"


def test_the_gate_fails_an_empty_reference():
    bench = _tool()
    assert bench.regressions([], _reference())
    assert bench.regressions([], [])


def test_the_gate_passes_the_reference_against_itself_and_an_improvement():
    bench = _tool()
    reference = _reference()
    assert bench.regressions(reference, reference) == []
    better = _mutate(reference, lambda x: {**x, "outcome_class": "homed", "outcome": "done", "zero_error_deg": {"J2": 0.02, "C1": 0.01}}
                     if x["outcome_class"] in ("tripped", "refused", "timeout") else x)
    assert bench.regressions(reference, better) == []


def test_the_gate_cli_exits_1_on_a_mutant(tmp_path):
    bench = _tool()
    reference = _reference()
    for name in ("an empty after-file", "every homed start tripped"):
        before, after = tmp_path / "before.jsonl", tmp_path / "after.jsonl"
        before.write_text("".join(json.dumps(x) + "\n" for x in reference))
        after.write_text("".join(json.dumps(x) + "\n" for x in MUTANTS[name](reference)))
        assert bench.main(["gate", str(before), str(after)]) == 1, name
    assert bench.main(["gate", str(before), str(before)]) == 0


@pytest.mark.skipif(not (REAL / "before_07.jsonl").exists(), reason="the lane's runs/homing (gitignored) is not here")
@pytest.mark.parametrize("mutant", sorted(MUTANTS))
def test_the_gate_fails_every_mutant_of_the_lanes_real_reference(mutant):
    """The review's own setup: before_07.jsonl, mutated, as the after-file."""
    bench = _tool()
    reference = [json.loads(t) for t in (REAL / "before_07.jsonl").read_text().splitlines() if t.strip()]
    reference = [{**x, "seed": 20261207} for x in reference]   # WHY: the mutant 'another seed' needs a stamp to change
    assert bench.regressions(reference, MUTANTS[mutant](reference)), mutant


def test_run_stamps_seed_row_and_commit_into_each_line():
    bench = _tool()
    stamp = bench.provenance()
    assert set(stamp) >= {"git_commit", "git_dirty"} and len(stamp["git_commit"]) == 40, stamp


# ---- homing-fixes round 2 (2026-12-10, re-review): the gate failed open on NaN / null zero errors ----
# worst_zero dropped nulls and abs(nan) > GATE_DEG is False, so a homed line with one joint NaN or null, or all NaN, exited 0.

def _first_homed_zero(value, joint="C1", every=False):
    def change(x):
        zeros = dict(x["zero_error_deg"])
        for j in (list(zeros) if every else [joint]):
            zeros[j] = value
        worst = float("nan") if every and value != value else x.get("worst_zero_deg")
        return {**x, "zero_error_deg": zeros, "worst_zero_deg": worst}
    return lambda ref: _first_homed(ref, change)


NONFINITE_MUTANTS = {
    "one joint NaN": _first_homed_zero(float("nan")),
    "one joint null": _first_homed_zero(None),
    "one joint inf": _first_homed_zero(float("inf")),
    "every joint NaN": _first_homed_zero(float("nan"), every=True),
    "worst_zero_deg NaN": lambda ref: _first_homed(ref, lambda x: {**x, "worst_zero_deg": float("nan")}),
}


@pytest.mark.parametrize("mutant", sorted(NONFINITE_MUTANTS))
def test_the_gate_fails_a_homed_line_with_a_nonfinite_or_null_zero(mutant):
    bench = _tool()
    reference = _reference()
    assert bench.regressions(reference, NONFINITE_MUTANTS[mutant](reference)), mutant


@pytest.mark.skipif(not (REAL / "before_07.jsonl").exists(), reason="the lane's runs/homing (gitignored) is not here")
@pytest.mark.parametrize("mutant", sorted(NONFINITE_MUTANTS))
def test_the_gate_fails_nonfinite_mutants_of_the_lanes_real_reference(mutant, tmp_path):
    bench = _tool()
    reference = [json.loads(t) for t in (REAL / "before_07.jsonl").read_text().splitlines() if t.strip()]
    after = tmp_path / "after.jsonl"
    after.write_text("".join(json.dumps(x) + "\n" for x in NONFINITE_MUTANTS[mutant](reference)))   # NaN as JSON NaN
    assert bench.main(["gate", str(REAL / "before_07.jsonl"), str(after)]) == 1, mutant


# ---- homing-fixes round 3 (2026-12-10, re-review): a homed line missing joints passed the gate ----
# Dropping CLAW, dropping C1 (worst_zero_deg recomputed), {J1: 0.001}, and {} with worst_zero_deg 0.001 all returned rc 0. A homed
# line must carry the full joint set - the reference line's keys, else J1 J2 C1 W1 W2 W3 CLAW - and a list is a named refusal.

def _real_like_reference(n=12):
    ref = _reference(n)
    full = {"J1": 0.001, "J2": 0.01, "C1": -0.02, "W1": 0.003, "W2": 0.0, "W3": -0.004, "CLAW": 0.001}
    return [{**x, "zero_error_deg": dict(full)} if x["outcome_class"] == "homed" else x for x in ref]


def _drop(*joints, recompute=False):
    def change(x):
        zeros = {j: v for j, v in x["zero_error_deg"].items() if j not in joints}
        worst = max((abs(v) for v in zeros.values()), default=None) if recompute else x.get("worst_zero_deg")
        return {**x, "zero_error_deg": zeros, "worst_zero_deg": worst}
    return lambda ref: _first_homed(ref, change)


MISSING_MUTANTS = {
    "CLAW dropped": _drop("CLAW"),
    "C1 dropped, worst recomputed": _drop("C1", recompute=True),
    "only J1": lambda ref: _first_homed(ref, lambda x: {**x, "zero_error_deg": {"J1": 0.001}, "worst_zero_deg": 0.001}),
    "empty with a worst": lambda ref: _first_homed(ref, lambda x: {**x, "zero_error_deg": {}, "worst_zero_deg": 0.001}),
    "a list": lambda ref: _first_homed(ref, lambda x: {**x, "zero_error_deg": [0.001, 0.01]}),
}


@pytest.mark.parametrize("mutant", sorted(MISSING_MUTANTS))
def test_the_gate_fails_a_homed_line_missing_joints_or_not_a_mapping(mutant):
    bench = _tool()
    reference = _real_like_reference()
    bad = bench.regressions(reference, MISSING_MUTANTS[mutant](reference))
    assert bad, mutant
    if mutant == "a list":
        assert any("not a mapping" in b for b in bad), bad


@pytest.mark.skipif(not (REAL / "before_07.jsonl").exists(), reason="the lane's runs/homing (gitignored) is not here")
@pytest.mark.parametrize("mutant", sorted(MISSING_MUTANTS))
def test_the_gate_cli_fails_missing_joint_mutants_of_the_lanes_real_reference(mutant, tmp_path):
    bench = _tool()
    reference = [json.loads(t) for t in (REAL / "before_07.jsonl").read_text().splitlines() if t.strip()]
    after = tmp_path / "after.jsonl"
    after.write_text("".join(json.dumps(x) + "\n" for x in MISSING_MUTANTS[mutant](reference)))
    assert bench.main(["gate", str(REAL / "before_07.jsonl"), str(after)]) == 1, mutant


def test_the_full_joint_set_falls_back_to_the_seven_joints_without_a_homed_reference_line():
    bench = _tool()
    reference = [{**x, "outcome_class": "tripped"} for x in _real_like_reference()]
    after = _drop("W3")(_real_like_reference())
    after = [{**x, "outcome_class": "homed", "zero_error_deg": dict(after[0]["zero_error_deg"])} if x["index"] == 1 else x
             for x in reference]
    assert any("W3" in b for b in bench.regressions(reference, after))


# ---- round 3 re-review (2026-12-10): a homed line whose zeros are JSON false passed the gate ----
# _finite() took float(False) == 0.0 as a finite zero error, and a numeric string crashed worst_zero instead of a named refusal.
# A zero error is a real number: bool and str are refused.

TYPE_MUTANTS = {
    "every joint false": _first_homed_zero(False, every=True),
    "one joint true": _first_homed_zero(True),
    "one joint a numeric string": _first_homed_zero("0.001"),
}


@pytest.mark.parametrize("mutant", sorted(TYPE_MUTANTS))
def test_the_gate_fails_a_homed_line_whose_zero_is_not_a_real_number(mutant):
    bench = _tool()
    reference = _real_like_reference()
    assert bench.regressions(reference, TYPE_MUTANTS[mutant](reference)), mutant
