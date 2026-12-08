"""R2 software tests. Synthetic FK cases are NOT JetRover kinematic validation."""

import copy
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from workspace_analysis.retargeting.source_action import (
    SourceContractError, interpret_chunk, interpret_step, source_goal)
from workspace_analysis.retargeting.reference_ik import IKConfig, ReferencePoseIK
from workspace_analysis.retargeting.pipeline import retarget_offline, target_goal


ROOT = Path(__file__).resolve().parents[2]
R17 = ROOT / "docs/model_adaptation/results/r17_r2_action_export.json"


def sample_action():
    return json.loads(R17.read_text())["runs"]["duplicated_single_wrist"]["action"]


def test_r17_contract_and_raw_preserved():
    source = sample_action()
    result = interpret_chunk(source)
    assert len(result.deltas) == 10
    assert np.array_equal(result.raw_actions, source["values"])
    assert result.research_only and not result.hardware_validated


@pytest.mark.parametrize("key,value", [
    ("native_action_space", "jetrover_joint_abs_rad_v1"),
    ("shape", [10, 6]), ("synthetic", True),
])
def test_bad_contract_rejected(key, value):
    action = sample_action(); action[key] = value
    with pytest.raises(SourceContractError): interpret_chunk(action)


def test_bad_identity_and_nonfinite_rejected():
    action = sample_action(); action["policy"]["checkpoint_revision"] = "wrong"
    with pytest.raises(SourceContractError): interpret_chunk(action)
    action = sample_action(); action["values"][0][0] = float("nan")
    with pytest.raises(SourceContractError): interpret_chunk(action)


def test_zero_axis_combination_clipping_and_gripper():
    zero = interpret_step([0] * 7)
    assert zero.translation_source_base_m == (0., 0., 0.)
    assert zero.axis_angle_source_base_rad == (0., 0., 0.)
    assert zero.gripper.intent == "hold"
    step = interpret_step([2, -.5, .4, 0, .5, -2, -1.])
    assert step.raw_action[0] == 2
    assert np.allclose(step.translation_source_base_m, [.05, -.025, .02])
    assert np.allclose(step.axis_angle_source_base_rad, [0, .25, -.5])
    assert step.gripper.intent == "open"
    assert interpret_step([0, 0, 0, 0, 0, 0, .1]).gripper.intent == "close"


def test_robosuite_left_multiply_and_base_translation():
    start = np.eye(4)
    start[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    step = interpret_step([1, 0, 0, 1, 0, 0, 0])
    goal = source_goal(start, step)
    assert np.allclose(goal[:3, 3], [.05, 0, 0])
    assert np.allclose(goal[:3, :3],
                       Rotation.from_rotvec([.5, 0, 0]).as_matrix() @ start[:3, :3])
    assert np.allclose(source_goal(start, interpret_step([0]*7)), start)
    prior = Rotation.from_euler("y", .2).as_matrix()
    retained = source_goal(start, interpret_step([0]*7), previous_goal_orientation=prior)
    assert np.allclose(retained[:3, :3], prior)


class SyntheticFiveDoF:
    """Isolated solver fixture; deliberately NOT a JetRover URDF or FK."""
    limits = np.array([[-.2, .2]] * 5)
    joint_order = tuple(f"synthetic_{i}" for i in range(5))

    def validate_q(self, q):
        q = np.asarray(q, dtype=float)
        if q.shape != (5,) or not np.isfinite(q).all() or np.any(q < -.2) or np.any(q > .2):
            raise ValueError("invalid synthetic q")
        return q.copy()


def synthetic_fk(q):
    q = SyntheticFiveDoF().validate_q(q)
    t = np.eye(4)
    t[:3, 3] = q[:3]
    t[:3, :3] = Rotation.from_euler("xy", q[3:]).as_matrix()
    return t


def solver(**kwargs):
    return ReferencePoseIK(SyntheticFiveDoF(), fk=synthetic_fk,
                           config=IKConfig(position_tolerance_m=.002,
                                           orientation_tolerance_rad=.02,
                                           continuity_weight=1e-6), **kwargs)


def test_generic_ik_known_fk_and_warm_start():
    ik = solver(); q0 = np.zeros(5); goal = synthetic_fk([.08, -.03, .01, .05, -.04])
    answer = ik.solve(goal, q0)
    assert answer.accepted and answer.position_residual_m < .002
    assert answer.orientation_residual_rad < .02
    assert answer.workspace == answer.collision == "NOT_CHECKED"
    nearby = ik.solve(goal, answer.q_rad)
    assert nearby.accepted and nearby.joint_step_rad < answer.joint_step_rad


def test_orientation_only_target_and_joint_bounds():
    ik = solver(); target = synthetic_fk([0, 0, 0, .1, -.1])
    answer = ik.solve(target, np.zeros(5), mode="weighted_orientation")
    assert answer.accepted
    unreachable = np.eye(4); unreachable[:3, 3] = [1, 0, 0]
    failed = ik.solve(unreachable, np.zeros(5))
    assert not failed.accepted and "POSITION_RESIDUAL_EXCEEDED" in failed.failure_reason
    assert all(-.2 <= v <= .2 for v in failed.q_rad)


def test_five_dof_cannot_satisfy_arbitrary_roll():
    ik = solver(); target = np.eye(4)
    target[:3, :3] = Rotation.from_euler("z", .2).as_matrix()
    weighted = ik.solve(target, np.zeros(5), mode="weighted_orientation")
    assert not weighted.accepted
    assert "ORIENTATION_RESIDUAL_EXCEEDED" in weighted.failure_reason
    pos_only = ik.solve(target, np.zeros(5), mode="position_only")
    assert pos_only.accepted and pos_only.orientation_residual_rad > .02


def test_independent_workspace_rejection():
    ik = solver(workspace_check=lambda q, t: False)
    result = ik.solve(np.eye(4), np.zeros(5))
    assert not result.accepted and result.workspace == "REJECTED"


def test_mapping_modes_differ_with_unaligned_frames():
    src = np.eye(4); dst = np.eye(4); mapping = np.eye(4)
    src[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    next_source = source_goal(src, interpret_step([1, 0, 0, 0, 0, 0, 0]))
    faithful = target_goal(src, next_source, dst, mode="source_faithful", T_target_base_source_base=mapping)
    local = target_goal(src, next_source, dst, mode="tool_local", T_target_base_source_base=mapping)
    assert np.allclose(faithful[:3, 3], [.05, 0, 0])
    assert np.allclose(local[:3, 3], [0, -.05, 0])


def test_ten_step_pipeline_and_first_failure():
    action = sample_action()
    action["values"] = [[0.02, 0, 0, 0, 0, 0, 1] for _ in range(10)]
    ik = solver(); result = retarget_offline(action, ik, np.zeros(5), np.eye(4),
                                              np.eye(4), mode="source_faithful")
    assert result["completed_steps"] == 10 and result["first_failure_index"] is None
    assert result["hardware_validated"] is False
    assert result["time_semantics"].startswith("UNKNOWN")
    action["values"][3][0] = 100
    gated_ik = solver(workspace_check=lambda q, t: t[0, 3] < .01)
    failed = retarget_offline(action, gated_ik, np.zeros(5), np.eye(4),
                              np.eye(4), mode="source_faithful")
    assert failed["first_failure_index"] == 3
    assert failed["completed_steps"] == 3
    assert len(failed["native_action"]) == 10
