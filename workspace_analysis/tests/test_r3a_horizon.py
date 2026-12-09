"""R3-A1 tests use only the declared synthetic five-joint FK fixture."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from test_r2_retargeting import sample_action, solver, synthetic_fk
from workspace_analysis.retargeting.horizon_ik import (
    HorizonIKConfig, build_fixed_references, jacobian_sparsity,
    retarget_horizon, solve_horizon,
)


def targets(q_rows):
    return [synthetic_fk(q) for q in q_rows]


def test_fixed_references_precede_optimization_and_preserve_action():
    action = sample_action()
    action["values"] = [[.2, 0, 0, 0, 0, 0, 1] for _ in range(10)]
    ik = solver()
    fixed = build_fixed_references(action, ik, np.zeros(5), np.eye(4), np.eye(4),
                                   mode="source_faithful")
    x = [row[0][3] for row in fixed["target_goals"]]
    assert np.allclose(x, np.arange(1, 11) * .01)
    assert fixed["native_action"] == action["values"]
    assert fixed["gripper_intents"] == ["close"] * 10
    assert fixed["offline_only"] and not fixed["hardware_validated"]


def test_zero_horizon_returns_ten_five_and_no_motion_authority():
    ik = solver()
    result = solve_horizon(ik, targets(np.zeros((10, 5))), np.zeros(5))
    assert np.shape(result["q_candidate_rad"]) == (10, 5)
    assert result["strict_pose_complete"] and result["solver_success"]
    assert np.max(np.abs(result["q_candidate_rad"])) < 1e-7
    assert result["offline_only"] and result["physical_motion_not_run"]
    assert "RobotActionChunk" not in str(result)


def test_known_reachable_whole_horizon_and_fk_recheck():
    ik = solver()
    q = np.zeros((10, 5))
    q[:, 0] = np.arange(1, 11) * .004
    q[:, 1] = np.arange(1, 11) * -.002
    q[:, 3] = np.arange(1, 11) * .003
    result = solve_horizon(ik, targets(q), np.zeros(5))
    assert result["strict_pose_complete"]
    assert all(step["minimum_joint_margin_rad"] >= 0 for step in result["steps"])
    for step in result["steps"]:
        actual = synthetic_fk(step["q_rad"])
        assert np.allclose(actual, step["fk_T_base_tcp"], atol=1e-9)
        assert step["position_residual_m"] < .005
        assert step["orientation_residual_rad"] < .10


def test_unreachable_target_and_joint_bound_rejection():
    ik = solver()
    goal = np.eye(4); goal[0, 3] = 1.0
    result = solve_horizon(ik, [goal] * 10, np.zeros(5))
    assert not result["strict_pose_complete"]
    assert result["first_strict_pose_failure_index"] == 0
    assert all(-.2 <= x <= .2 for row in result["q_candidate_rad"] for x in row)
    assert "POSITION_RESIDUAL_EXCEEDED" in result["steps"][0]["strict_pose_violations"]


def test_position_only_keeps_orientation_failure_visible():
    ik = solver()
    goal = np.eye(4)
    goal[:3, :3] = Rotation.from_euler("z", .3).as_matrix()
    cfg = HorizonIKConfig(objective_mode="position_only")
    result = solve_horizon(ik, [goal] * 10, np.zeros(5), config=cfg)
    assert not result["strict_pose_complete"]
    assert all(step["position_residual_m"] <= .005 for step in result["steps"])
    assert any("ORIENTATION_RESIDUAL_EXCEEDED" in step["strict_pose_violations"]
               for step in result["steps"])


def test_near_limit_q0_remains_bounded():
    ik = solver()
    q0 = np.array([.19, 0, 0, 0, 0])
    goal = synthetic_fk([.2, 0, 0, 0, 0])
    result = solve_horizon(ik, [goal] * 10, q0)
    assert all(-.2 <= x <= .2 for row in result["q_candidate_rad"] for x in row)
    assert min(step["minimum_joint_margin_rad"] for step in result["steps"]) >= -1e-9


def test_smoothness_weight_changes_second_difference():
    ik = solver()
    q = np.zeros((10, 5)); q[:, 0] = np.array([.03, -.03] * 5)
    rough = solve_horizon(ik, targets(q), np.zeros(5),
                          config=HorizonIKConfig(continuity_weight=0., smoothness_weight=0.))
    smooth = solve_horizon(ik, targets(q), np.zeros(5),
                           config=HorizonIKConfig(continuity_weight=0., smoothness_weight=.5))
    rough_value = sum(s["second_difference_l2_rad_per_index2"] or 0 for s in rough["steps"])
    smooth_value = sum(s["second_difference_l2_rad_per_index2"] or 0 for s in smooth["steps"])
    assert smooth_value < rough_value


def test_sparse_jacobian_dependencies_and_dense_check():
    mask = jacobian_sparsity(10)
    assert mask.shape == (155, 50)
    assert mask[0, 0] and not mask[0, 5]
    assert mask[60, 0] and not mask[60, 5]
    assert mask[65, 0] and mask[65, 5]
    assert mask[110, 0] and mask[110, 5] and not mask[110, 10]
    ik = solver()
    fixed = targets(np.zeros((10, 5)))
    sparse = solve_horizon(ik, fixed, np.zeros(5))
    dense = solve_horizon(ik, fixed, np.zeros(5),
                          config=replace(HorizonIKConfig(), use_jac_sparsity=False))
    assert np.allclose(sparse["q_candidate_rad"], dense["q_candidate_rad"], atol=1e-8)


def test_invalid_horizon_seed_and_policy_rejected():
    ik = solver()
    with pytest.raises(ValueError, match="ten poses"):
        solve_horizon(ik, targets(np.zeros((9, 5))), np.zeros(5))
    with pytest.raises(ValueError, match="seed"):
        solve_horizon(ik, targets(np.zeros((10, 5))), np.zeros(5), seed=np.ones((10, 5)))
    action = sample_action(); action["policy"]["checkpoint_revision"] = "wrong"
    with pytest.raises(ValueError):
        retarget_horizon(action, ik, np.zeros(5), np.eye(4), np.eye(4),
                         mode="source_faithful")


def test_full_action_pipeline_and_independent_constraint_rejection():
    action = sample_action()
    action["values"] = [[0., 0., 0., 0., 0., 0., 0.] for _ in range(10)]
    ik = solver(workspace_check=lambda q, pose: False,
                collision_check=lambda q, pose: True)
    result = retarget_horizon(action, ik, np.zeros(5), np.eye(4), np.eye(4),
                              mode="tool_local")
    assert len(result["references"]["native_action"]) == 10
    assert np.shape(result["solution"]["q_candidate_rad"]) == (10, 5)
    assert result["solution"]["workspace_check"] == "REJECTED"
    assert result["solution"]["collision_check"] == "PASS"
    assert not result["solution"]["strict_pose_complete"]
    assert "WORKSPACE_REJECTED" in result["solution"]["steps"][0]["strict_pose_violations"]
    assert result["offline_only"] and not result["hardware_validated"]
