"""CAN11 P4 runs the 451 commands from the Nov 30 speed ladder, including the drive's gain scales."""
import pytest

from sim2real.hardware import pendulum_acceptance as pa


@pytest.mark.parametrize("backend", ["analytical", "mujoco"])
@pytest.mark.parametrize("fault", [False, True])
def test_can11_tracking_with_the_deployment_controller(backend, fault):
    if backend == "mujoco":
        pytest.importorskip("bam_rack_twin.schedule")
        pytest.importorskip("mujoco")
    pytest.importorskip("robot_skills.tasks.acceptance")
    outcome = pa.driver("pendulum_can11", "twin", sim=backend, faults=["P4"] if fault else []).run_gate("P4")
    assert outcome["status"] == ("fail" if fault else "pass")
    assert outcome["evidence"]["samples"] == 451
    assert outcome["evidence"]["plan_sha256"] == "d147ef907c864adca67b3e1c3d2171c2e832118b1b37da287e113db98d996588"
    peak = outcome["measurements"][0]
    assert peak["high"] == 1.5
    if fault:
        assert peak["value"] > 100  # the snag holds the link near the bottom while the target swings through 180 degrees


def test_can11_uses_the_shoulder_fit_for_load_inertia():
    assert pa.station("pendulum_can11").inertia_kg_m2 == pytest.approx(0.10334)
