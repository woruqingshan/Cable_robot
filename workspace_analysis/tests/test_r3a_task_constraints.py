"""R3-A2 checks synthetic task geometry and independent rejection rules."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_r2_retargeting import solver, synthetic_fk
from workspace_analysis.retargeting.horizon_ik import HorizonIKConfig, jacobian_sparsity, solve_horizon
from workspace_analysis.retargeting.task_constraints import TaskGeometry, TaskWeights, measure_task, task_penalty


def geometry(**overrides):
    args = {"T_base_port": tuple(tuple(float(x) for x in row) for row in np.eye(4))}
    args.update(overrides)
    return TaskGeometry(**args)


def test_synthetic_axis_lateral_and_along_components():
    g = geometry(lateral_tolerance_m=.005)
    pose = np.eye(4)
    pose[:3, 3] = [.01, 0, .03]
    report = measure_task(pose, np.eye(4), g)
    assert report["lateral_error_m"] == pytest.approx(.01)
    assert report["along_axis_m"] == pytest.approx(.03)
    assert report["axis_angle_rad"] == pytest.approx(0)
    assert "TASK_LATERAL_EXCEEDED" in report["violations"]


def test_reversed_tool_axis_rejected_not_unsigned_alignment():
    g = geometry()
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("x", np.pi).as_matrix()
    report = measure_task(pose, pose, g)
    assert report["axis_angle_rad"] == pytest.approx(np.pi)
    assert "TASK_AXIS_EXCEEDED" in report["violations"]


def test_latch_direction_is_not_free_roll():
    g = geometry(latch_tolerance_rad=.10, orientation_relaxation_rad=.5)
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("z", .25).as_matrix()
    report = measure_task(pose, np.eye(4), g)
    assert report["axis_angle_rad"] == pytest.approx(0)
    assert report["latch_angle_rad"] == pytest.approx(.25)
    assert "TASK_LATCH_EXCEEDED" in report["violations"]
    assert "BOUNDED_ORIENTATION_RELAXATION_EXCEEDED" not in report["violations"]


def test_bounded_relaxation_and_soft_penalty_do_not_override_checker():
    g = geometry(latch_tolerance_rad=.5, orientation_relaxation_rad=.2)
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("z", .3).as_matrix()
    report = measure_task(pose, np.eye(4), g)
    assert report["orientation_relaxation_excess_rad"] == pytest.approx(.1)
    assert "BOUNDED_ORIENTATION_RELAXATION_EXCEEDED" in report["violations"]
    assert task_penalty(report, g, TaskWeights()).shape == (4,)
    assert not report["task_constraints_pass"]


def test_task_mode_acceptance_separate_from_strict_pose():
    ik = solver()
    goal = np.eye(4)
    goal[:3, :3] = Rotation.from_euler("z", .3).as_matrix()
    g = geometry(latch_tolerance_rad=.5, orientation_relaxation_rad=.4)
    result = solve_horizon(ik, [goal] * 10, np.zeros(5),
                           config=HorizonIKConfig(objective_mode="task_constrained"),
                           task_geometry=g)
    assert not result["strict_pose_complete"]
    assert result["task_complete"]
    assert result["steps"][0]["task_metrics"]["geometry_source"] == "SYNTHETIC"


def test_task_penalty_reduces_lateral_but_cannot_fake_position_pass():
    ik = solver()
    goal = synthetic_fk([.03, 0, 0, 0, 0])
    g = geometry(lateral_tolerance_m=.005)
    weighted = solve_horizon(ik, [goal] * 10, np.zeros(5), task_geometry=g)
    task = solve_horizon(ik, [goal] * 10, np.zeros(5),
                         config=HorizonIKConfig(objective_mode="task_constrained"), task_geometry=g)
    assert task["steps"][0]["task_metrics"]["lateral_error_m"] < weighted["steps"][0]["task_metrics"]["lateral_error_m"]
    assert not task["task_complete"]  # port center and 30 mm target conflict at fixed 5 mm tolerance
    assert "TASK_POSITION_TOLERANCE_EXCEEDED" in task["steps"][0]["task_violations"]


def test_invalid_geometry_and_missing_task_config_rejected():
    with pytest.raises(ValueError, match="SYNTHETIC"):
        geometry(source="measured")
    with pytest.raises(ValueError, match="perpendicular"):
        geometry(port_latch_port=(0, 0, 1))
    ik = solver()
    with pytest.raises(ValueError, match="geometry"):
        solve_horizon(ik, [np.eye(4)] * 10, np.zeros(5),
                      config=HorizonIKConfig(objective_mode="task_constrained"))


def test_task_jacobian_block_dependencies():
    mask = jacobian_sparsity(10, task_rows_per_step=4)
    assert mask.shape == (195, 50)
    assert mask[60, 0] and not mask[60, 5]
    assert mask[100, 0] and not mask[100, 5]
    assert mask[150, 0] and mask[150, 5] and not mask[150, 10]
