"""R2-E offline diagnostics; no ROS node, controller, or motion publication."""

import os
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from experiments.r2e_failure_analysis import (
    BASELINE_CONFIG, EXPECTED_URDF_SHA, _seeded_solve, load_cases,
    margins, replay_baseline,
)
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.pipeline import target_goal


def vendor_model():
    config = os.environ.get("R2E_MODEL_CONFIG")
    if not config:
        pytest.skip("NOT_RUN: actual JetRover vendor Xacro path not configured")
    model = load_model(Path(config))
    assert model.metadata()["expanded_urdf_sha256"] == EXPECTED_URDF_SHA
    return model


def test_missing_original_run_rejected(tmp_path):
    with pytest.raises(ValueError, match="exactly 41"):
        load_cases(tmp_path)


def test_mismatched_request_identity_rejected(tmp_path):
    responses = []
    for i in range(41):
        (tmp_path / f"observation_{i:06d}.json").write_text(json.dumps({"request_id": f"request-{i}", "observation_seq": i}))
        (tmp_path / f"shadow_{i:06d}.json").write_text(json.dumps({"request_id": "wrong" if i == 0 else f"request-{i}", "observation_seq": i}))
        responses.append(json.dumps({"request_id": f"request-{i}", "observation_seq": i}))
    (tmp_path / "inference_responses.jsonl").write_text("\n".join(responses) + "\n")
    with pytest.raises(ValueError, match="request or sequence mismatch"):
        load_cases(tmp_path)


def test_real_41_request_alignment_and_baseline():
    run = os.environ.get("R2E_RUN")
    if not run:
        pytest.skip("NOT_RUN: original 41-request run not configured")
    cases, manifest = load_cases(Path(run))
    assert len(cases) == 41 and len(manifest) == 83
    ids = [obs["request_id"] for obs, _, _ in cases]
    assert len(set(ids)) == 41
    rows = replay_baseline(cases, vendor_model())
    assert sum(r["modes"]["source_faithful"]["first_failure_index"] is None for r in rows) == 6
    assert sum(r["modes"]["source_faithful"]["first_failure_index"] == 0 for r in rows) == 32
    assert [r["modes"]["source_faithful"]["first_failure_index"] for r in rows] == [
        r["modes"]["tool_local"]["first_failure_index"] for r in rows]


def test_vendor_fk_ik_known_reachable():
    model = vendor_model()
    ik = ReferencePoseIK(model, config=BASELINE_CONFIG)
    q = model.limits.mean(axis=1)
    target = ik.tcp(q)
    result = ik.solve(target, q)
    assert result.accepted
    assert result.position_residual_m < 1e-5
    assert result.orientation_residual_rad < 1e-5


def test_near_limit_q_and_seed_diagnostics():
    model = vendor_model()
    ik = ReferencePoseIK(model, config=BASELINE_CONFIG)
    q = model.limits.mean(axis=1)
    q[2] = model.limits[2, 1] - .01
    model.validate_q(q)
    assert margins(model, q)[2] == pytest.approx(.01)
    target = ik.tcp(q)
    alternate = model.limits.mean(axis=1)
    result = _seeded_solve(ik, target, q, alternate, BASELINE_CONFIG)
    assert result["optimizer_success"]
    assert np.isfinite(result["position_residual_m"])


def test_position_only_and_weighted_are_distinct_acceptance_contracts():
    model = vendor_model()
    ik = ReferencePoseIK(model, config=BASELINE_CONFIG)
    q = model.limits.mean(axis=1)
    goal = ik.tcp(q)
    goal[:3, :3] = Rotation.from_euler("x", 90, degrees=True).as_matrix() @ goal[:3, :3]
    position = ik.solve(goal, q, mode="position_only")
    weighted = ik.solve(goal, q, mode="weighted_orientation")
    assert position.accepted
    assert position.position_residual_m <= .005
    assert position.orientation_residual_rad > .10
    assert weighted.mode == "weighted_orientation"


def test_solver_budget_config_is_explicit():
    assert BASELINE_CONFIG.max_nfev == 150
    assert BASELINE_CONFIG.position_tolerance_m == .005
    assert BASELINE_CONFIG.orientation_tolerance_rad == .10


def test_solver_budget_on_known_fk_target():
    from workspace_analysis.retargeting.reference_ik import IKConfig
    model = vendor_model()
    ik = ReferencePoseIK(model, config=BASELINE_CONFIG)
    q = model.limits.mean(axis=1)
    target = ik.tcp(q)
    for budget in (30, 150, 300):
        config = IKConfig(max_nfev=budget)
        result = _seeded_solve(ik, target, q, q, config)
        assert result["accepted"] and result["nfev"] <= budget


def test_frame_modes_equivalent_when_aligned():
    model = vendor_model()
    ik = ReferencePoseIK(model)
    current = ik.tcp(model.limits.mean(axis=1))
    next_pose = current.copy()
    next_pose[:3, 3] += [.01, -.02, .03]
    next_pose[:3, :3] = Rotation.from_euler("z", 12, degrees=True).as_matrix() @ current[:3, :3]
    a = target_goal(current, next_pose, current, mode="source_faithful", T_target_base_source_base=np.eye(4))
    b = target_goal(current, next_pose, current, mode="tool_local", T_target_base_source_base=np.eye(4))
    assert np.allclose(a, b, atol=1e-12)


def test_frame_modes_diverge_for_synthetic_unaligned_pose():
    model = vendor_model()
    ik = ReferencePoseIK(model)
    target_current = ik.tcp(model.limits.mean(axis=1))
    source_current = target_current.copy()
    source_current[:3, :3] = source_current[:3, :3] @ Rotation.from_euler("z", 90, degrees=True).as_matrix()
    source_next = source_current.copy()
    source_next[:3, 3] += [.01, 0, 0]
    source_next[:3, :3] = Rotation.from_euler("x", 15, degrees=True).as_matrix() @ source_current[:3, :3]
    a = target_goal(source_current, source_next, target_current, mode="source_faithful", T_target_base_source_base=np.eye(4))
    b = target_goal(source_current, source_next, target_current, mode="tool_local", T_target_base_source_base=np.eye(4))
    assert np.linalg.norm(a[:3, 3] - b[:3, 3]) > 1e-3
    assert Rotation.from_matrix(a[:3, :3] @ b[:3, :3].T).magnitude() > .01


def test_no_execution_surface_in_analysis_module():
    path = Path(__file__).resolve().parents[1] / "experiments" / "r2e_failure_analysis.py"
    source = path.read_text()
    assert "offline_only/research_only" in source
    assert "RobotActionChunk" not in source
    assert "set_servo" not in source
