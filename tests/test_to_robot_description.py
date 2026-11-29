"""`RobotTwin.to_robot_description(rd)`: the to_ partner of `RobotTwin.from_robot_description` (Zach, 2026-11-29, V1 of vault
Projects/robot_msgs "Robot API — 5 Variants in Your Own Verbs (2026-11-29)"):

    rd_calibrated = twin_calibrated.to_robot_description(rd_nominal)

The contract held here:
- the twin owns the mapping from its servo parameter keys to RobotDescription fields (damping_nm_s_rad -> joint damping,
  frictionloss_nm -> joint friction), through the joint each instance binds;
- only what changed since the twin was built is written; a changed parameter with no RobotDescription field (armature_kg_m2)
  is refused by name, never dropped;
- built on bam_robot_descriptions' RobotDescription.with_parameters (bam_ws ff857e3ff), so derived_from names the nominal.

Runs under bam_rack_twin's venv (it installs bam_robot_descriptions from the bam_ws checkout):

    env -u VIRTUAL_ENV PYTHONPATH=/home/bam/sim2real/src:/home/bam/dataclass_values/src /home/bam/bam_ws/src/dev/bam_rack_twin/.venv/bin/python -m pytest -q /home/bam/sim2real/tests/test_to_robot_description.py
"""

from __future__ import annotations

import pytest
from robot_msgs.space import Basis, Value

import sim2real

urdf = pytest.importorskip("bam_robot_descriptions.urdf")
if not hasattr(urdf.RobotDescription, "with_parameters"):
    pytest.skip("bam_robot_descriptions predates RobotDescription.with_parameters (bam_ws ff857e3ff)", allow_module_level=True)

HINGE = "can11_hinge"  # the joint the pendulum fixture's servo binds


def _rd_nominal():
    return urdf.RobotDescription(
        "pendulum_can11",
        (
            urdf.Link("base", inertial=urdf.Inertial(mass=1.0, izz=0.01)),
            urdf.Link("arm", inertial=urdf.Inertial(mass=0.5, xyz=(0.1, 0.0, 0.0), izz=0.002)),
            urdf.RevoluteJoint(HINGE, "base", "arm", lower=-1.0, upper=1.0, damping=0.001, friction=0.01, effort=20.0),
        ),
        version="v1",
        derived_from=(urdf.DescriptionSource(name="pendulum_cad", version="v1", source_sha="cad-exporter@abc1234"),),
    )


def _measured(value: float, unit: str) -> Value:
    return Value(value, unit, basis=Basis.MEASURED, source="test: a stand-in for calibrate()")


@pytest.fixture(scope="module")
def twin():
    return sim2real.examples.pendulum_can11(workers=2)


def _hinge(rd):
    return next(e for e in rd.elements if getattr(e, "name", None) == HINGE)


def test_a_perturbed_twin_round_trips_into_a_calibrated_description(twin):
    rd_nominal = _rd_nominal()
    damping, friction = _measured(0.0042, "N·m·s/rad"), _measured(0.31, "N·m")
    twin_calibrated = twin.with_values({"can11": {"damping_nm_s_rad": damping, "frictionloss_nm": friction}})

    rd_calibrated = twin_calibrated.to_robot_description(rd_nominal)

    hinge = _hinge(rd_calibrated)
    assert hinge.damping == pytest.approx(0.0042) and hinge.friction == pytest.approx(0.31)
    assert hinge.damping.unit == "N·m·s/rad" and hinge.damping.basis == Basis.MEASURED  # the Value goes in as given
    nominal_hinge = _hinge(rd_nominal)
    assert (hinge.lower, hinge.upper, hinge.effort) == (nominal_hinge.lower, nominal_hinge.upper, nominal_hinge.effort)
    assert nominal_hinge.damping == 0.001 and nominal_hinge.friction == 0.01  # pure: the nominal is untouched
    assert type(rd_calibrated) is type(rd_nominal) and rd_calibrated.name == rd_nominal.name

    assert rd_calibrated.derived_from[:-1] == rd_nominal.derived_from
    nominal = rd_calibrated.derived_from[-1]
    assert nominal.name == "pendulum_can11" and nominal.bundle_sha == rd_nominal.content_hash()


def test_only_what_changed_is_written(twin):
    twin_calibrated = twin.with_values({"can11": {"damping_nm_s_rad": _measured(0.0042, "N·m·s/rad")}})
    hinge = _hinge(twin_calibrated.to_robot_description(_rd_nominal()))
    assert hinge.damping == pytest.approx(0.0042)
    assert hinge.friction == 0.01  # the twin's friction prior was not changed, so the description keeps its own


def test_a_second_update_still_diffs_against_the_twin_it_started_from(twin):
    once = twin.with_values({"can11": {"damping_nm_s_rad": _measured(0.0042, "N·m·s/rad")}})
    twice = once.with_values({"can11": {"frictionloss_nm": _measured(0.31, "N·m")}})
    hinge = _hinge(twice.to_robot_description(_rd_nominal()))
    assert hinge.damping == pytest.approx(0.0042) and hinge.friction == pytest.approx(0.31)


def test_a_changed_parameter_with_no_description_field_is_refused_by_name(twin):
    rd_nominal = _rd_nominal()
    twin_calibrated = twin.with_values({"can11": {"damping_nm_s_rad": _measured(0.0042, "N·m·s/rad"),
                                                  "armature_kg_m2": _measured(0.021, "kg·m²")}})
    with pytest.raises(ValueError) as refused:
        twin_calibrated.to_robot_description(rd_nominal)
    text = str(refused.value)
    assert "can11.armature_kg_m2" in text and "no RobotDescription field" in text
    assert "can11.damping_nm_s_rad" not in text  # only the unmapped one is refused; nothing is applied


def test_an_unchanged_twin_is_refused_it_has_nothing_to_write(twin):
    with pytest.raises(ValueError, match="nothing changed"):
        twin.to_robot_description(_rd_nominal())


def test_a_description_without_the_bound_joint_is_refused_by_with_parameters(twin):
    twin_calibrated = twin.with_values({"can11": {"damping_nm_s_rad": _measured(0.0042, "N·m·s/rad")}})
    other = urdf.RobotDescription("other", (urdf.Link("a"), urdf.Link("b"), urdf.RevoluteJoint("elbow", "a", "b")))
    with pytest.raises(KeyError, match=HINGE):
        twin_calibrated.to_robot_description(other)


def test_with_no_rd_and_none_to_write_into_it_says_how(twin):
    twin_calibrated = twin.with_values({"can11": {"damping_nm_s_rad": _measured(0.0042, "N·m·s/rad")}})
    with pytest.raises(TypeError, match="rd="):
        twin_calibrated.to_robot_description()
