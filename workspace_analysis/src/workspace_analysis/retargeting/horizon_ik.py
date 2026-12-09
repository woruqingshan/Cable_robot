"""R3-A1: offline, joint-bounded IK for a fixed whole action horizon.

The LIBERO action is interpreted once. Reference poses never depend on the
optimizer's candidate FK, so finite-difference evaluations cannot move goals.
This module does not create an executable robot action or time trajectory.
"""

from dataclasses import asdict, dataclass
from time import perf_counter

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial.transform import Rotation

from ..geometry.se3 import validate_transform
from .pipeline import target_goal
from .source_action import interpret_chunk, source_goal
from .task_constraints import TaskGeometry, TaskWeights, measure_task, task_penalty


@dataclass(frozen=True)
class HorizonIKConfig:
    objective_mode: str = "weighted_orientation"  # position_only or task_constrained
    position_scale_m: float = 0.005
    orientation_scale_rad: float = 0.10
    joint_step_scale_rad: float = 0.10
    smoothness_scale_rad: float = 0.10
    position_weight: float = 1.0
    orientation_weight: float = 0.05
    continuity_weight: float = 0.002
    smoothness_weight: float = 0.002
    position_tolerance_m: float = 0.005  # frozen R2 acceptance
    orientation_tolerance_rad: float = 0.10  # frozen R2 acceptance
    max_nfev: int = 120
    use_jac_sparsity: bool = True

    def __post_init__(self):
        if self.objective_mode not in ("weighted_orientation", "position_only", "task_constrained"):
            raise ValueError("unsupported horizon objective_mode")
        scales = (self.position_scale_m, self.orientation_scale_rad,
                  self.joint_step_scale_rad, self.smoothness_scale_rad)
        weights = (self.position_weight, self.orientation_weight,
                   self.continuity_weight, self.smoothness_weight)
        tolerances = (self.position_tolerance_m, self.orientation_tolerance_rad)
        if (any(not np.isfinite(x) or x <= 0 for x in scales + tolerances)
                or any(not np.isfinite(x) or x < 0 for x in weights)
                or self.position_weight == 0 or self.max_nfev < 1):
            raise ValueError("invalid horizon scales, weights, tolerances or budget")


def build_fixed_references(action, ik, q0, source_T0, frame_map, *, mode):
    """Freeze ten source and target TCP goals under declared uncalibrated frames."""
    if mode not in ("source_faithful", "tool_local"):
        raise ValueError("unknown coordinate mode")
    chunk = interpret_chunk(action)  # validates real checkpoint and full [10,7]
    q0 = ik.model.validate_q(q0)
    source = validate_transform(source_T0)
    mapping = validate_transform(frame_map)
    target = ik.tcp(q0)
    source_goals, target_goals = [], []
    previous_goal_orientation = source[:3, :3].copy()
    for delta in chunk.deltas:
        src_next = source_goal(source, delta,
                               previous_goal_orientation=previous_goal_orientation)
        dst_next = target_goal(source, src_next, target, mode=mode,
                               T_target_base_source_base=mapping)
        source_goals.append(src_next.tolist())
        target_goals.append(dst_next.tolist())
        source, target = src_next, dst_next
        previous_goal_orientation = src_next[:3, :3].copy()
    return {
        "action_id": chunk.action_id, "native_action": [list(x) for x in chunk.raw_actions],
        "policy_identity": dict(chunk.policy_identity), "coordinate_mode": mode,
        "source_T0": validate_transform(source_T0).tolist(),
        "target_T0": ik.tcp(q0).tolist(), "frame_map": mapping.tolist(),
        "source_goals": source_goals, "target_goals": target_goals,
        "gripper_intents": [x.gripper.intent for x in chunk.deltas],
        "reference_policy": "frozen_hypothetical_perfect_tracking",
        "calibration_status": "synthetic_uncalibrated",
        "time_semantics": "UNKNOWN_training_action_interval_no_execution_timing",
        "offline_only": True, "research_only": True, "hardware_validated": False,
    }


def jacobian_sparsity(horizon, joint_count=5, task_rows_per_step=0):
    """Exact dependency pattern for pose, first and second joint differences."""
    h, n = horizon, joint_count
    if h < 1 or n < 1:
        raise ValueError("positive horizon and joint count required")
    if task_rows_per_step not in (0, 4):
        raise ValueError("task residual block must be absent or four-dimensional")
    rows = (6+task_rows_per_step)*h + n*h + n*(h-1)
    mask = lil_matrix((rows, n*h), dtype=int)
    for t in range(h):
        mask[6*t:6*t+6, n*t:n*(t+1)] = 1
        if task_rows_per_step:
            mask[6*h+task_rows_per_step*t:6*h+task_rows_per_step*(t+1), n*t:n*(t+1)] = 1
        row = (6+task_rows_per_step)*h + n*t
        mask[row:row+n, n*t:n*(t+1)] = 1
        if t > 0:
            mask[row:row+n, n*(t-1):n*t] = 1
    for t in range(1, h):
        row = (6+task_rows_per_step+n)*h + n*(t-1)
        mask[row:row+n, n*t:n*(t+1)] = 1
        mask[row:row+n, n*(t-1):n*t] = 1
        if t > 1:
            mask[row:row+n, n*(t-2):n*(t-1)] = 1
    return mask.tocsr()


def solve_horizon(ik, target_poses, q0, *, config=HorizonIKConfig(), seed=None,
                  task_geometry: TaskGeometry | None = None, task_weights=TaskWeights()):
    """Return all joint candidates and independent fixed-threshold diagnostics."""
    targets = [validate_transform(t) for t in target_poses]
    h = len(targets)
    if h != 10:
        raise ValueError("R3-A policy horizon must contain exactly ten poses")
    q0 = ik.model.validate_q(q0)
    if config.objective_mode == "task_constrained" and task_geometry is None:
        raise ValueError("task_constrained requires explicit SYNTHETIC task geometry")
    if task_geometry is not None and not isinstance(task_geometry, TaskGeometry):
        raise ValueError("task_geometry must be a validated TaskGeometry")
    if len(q0) != 5 or np.asarray(ik.limits).shape != (5, 2):
        raise ValueError("R3-A requires a bounded five-joint model")
    bounds = np.asarray(ik.limits, dtype=float)
    if seed is None:
        x0 = np.tile(q0, (h, 1))
    else:
        x0 = np.asarray(seed, dtype=float)
        if (x0.shape != (h, 5) or not np.isfinite(x0).all()
                or np.any(x0 < bounds[:, 0]) or np.any(x0 > bounds[:, 1])):
            raise ValueError("invalid ten-by-five bounded seed")
    x0 = np.clip(x0, bounds[:, 0] + 1e-10, bounds[:, 1] - 1e-10)
    lower, upper = np.tile(bounds[:, 0], h), np.tile(bounds[:, 1], h)
    pose_weight = np.sqrt(config.position_weight)
    rot_weight = (np.sqrt(config.orientation_weight)
                  if config.objective_mode != "position_only" else 0.)
    step_weight = np.sqrt(config.continuity_weight)
    smooth_weight = np.sqrt(config.smoothness_weight)

    def residual(flat):
        q = flat.reshape(h, 5)
        pose_parts, task_parts, joint_parts = [], [], []
        port_axis = None
        if config.objective_mode == "task_constrained":
            port = validate_transform(task_geometry.T_base_port)
            port_axis = port[:3, :3] @ np.asarray(task_geometry.port_axis_port)
        for t in range(h):
            actual = ik.tcp(q[t])
            pose_parts.append(pose_weight * (actual[:3, 3]-targets[t][:3, 3]) / config.position_scale_m)
            rotvec = Rotation.from_matrix(targets[t][:3, :3] @ actual[:3, :3].T).as_rotvec()
            if port_axis is not None:
                axial = float(np.dot(rotvec, port_axis))
                excess = np.sign(axial) * max(abs(axial)-task_geometry.orientation_relaxation_rad, 0.)
                rotvec = rotvec - axial*port_axis + excess*port_axis
                task_parts.append(task_penalty(measure_task(actual, targets[t], task_geometry),
                                               task_geometry, task_weights))
            pose_parts.append(rot_weight * rotvec / config.orientation_scale_rad)
        for t in range(h):
            prior = q0 if t == 0 else q[t-1]
            joint_parts.append(step_weight * (q[t]-prior) / config.joint_step_scale_rad)
        for t in range(1, h):
            prior2 = q0 if t == 1 else q[t-2]
            joint_parts.append(smooth_weight * (q[t]-2*q[t-1]+prior2) / config.smoothness_scale_rad)
        return np.concatenate(pose_parts + task_parts + joint_parts)

    started = perf_counter()
    outcome = least_squares(residual, x0.ravel(), bounds=(lower, upper), method="trf",
                            max_nfev=config.max_nfev,
                            jac_sparsity=jacobian_sparsity(h, task_rows_per_step=
                                4 if config.objective_mode == "task_constrained" else 0)
                                if config.use_jac_sparsity else None)
    q = outcome.x.reshape(h, 5)
    if not np.isfinite(q).all():
        raise RuntimeError("nonfinite horizon optimizer output")
    steps = []
    for t in range(h):
        actual = ik.tcp(q[t])
        xyz = actual[:3, 3] - targets[t][:3, 3]
        rotvec = Rotation.from_matrix(targets[t][:3, :3] @ actual[:3, :3].T).as_rotvec()
        p_error, r_error = float(np.linalg.norm(xyz)), float(np.linalg.norm(rotvec))
        prior = q0 if t == 0 else q[t-1]
        difference = q[t]-prior
        acceleration = None if t == 0 else q[t]-2*q[t-1]+(q0 if t == 1 else q[t-2])
        margin = np.minimum(q[t]-bounds[:, 0], bounds[:, 1]-q[t])
        violations = []
        if p_error > config.position_tolerance_m:
            violations.append("POSITION_RESIDUAL_EXCEEDED")
        if r_error > config.orientation_tolerance_rad:
            violations.append("ORIENTATION_RESIDUAL_EXCEEDED")
        if np.any(margin < -1e-9):
            violations.append("JOINT_LIMIT_EXCEEDED")
        workspace = ("NOT_CHECKED" if ik.workspace_check is None else
                     ("PASS" if ik.workspace_check(q[t], actual) else "REJECTED"))
        collision = ("NOT_CHECKED" if ik.collision_check is None else
                     ("PASS" if ik.collision_check(q[t], actual) else "REJECTED"))
        if workspace == "REJECTED":
            violations.append("WORKSPACE_REJECTED")
        if collision == "REJECTED":
            violations.append("COLLISION_REJECTED")
        task = None if task_geometry is None else measure_task(actual, targets[t], task_geometry)
        task_violations = [] if task is None else list(task["violations"])
        if task is not None and p_error > config.position_tolerance_m:
            task_violations.append("TASK_POSITION_TOLERANCE_EXCEEDED")
        if task is not None and workspace == "REJECTED":
            task_violations.append("TASK_WORKSPACE_REJECTED")
        if task is not None and collision == "REJECTED":
            task_violations.append("TASK_COLLISION_REJECTED")
        steps.append({"index": t, "q_rad": q[t].tolist(),
                      "target_T_base_tcp": targets[t].tolist(), "fk_T_base_tcp": actual.tolist(),
                      "position_residual_xyz_m": xyz.tolist(), "position_residual_m": p_error,
                      "orientation_residual_rotvec_rad": rotvec.tolist(),
                      "orientation_residual_rad": r_error,
                      "joint_step_l2_rad_per_index": float(np.linalg.norm(difference)),
                      "joint_step_max_rad_per_index": float(np.max(np.abs(difference))),
                      "second_difference_l2_rad_per_index2": None if acceleration is None else float(np.linalg.norm(acceleration)),
                      "second_difference_max_rad_per_index2": None if acceleration is None else float(np.max(np.abs(acceleration))),
                      "joint_margin_rad": margin.tolist(), "minimum_joint_margin_rad": float(np.min(margin)),
                      "workspace": workspace, "collision": collision,
                      "strict_pose_pass": not violations, "strict_pose_violations": violations,
                      "task_metrics": task, "task_pass": None if task is None else not task_violations,
                      "task_violations": task_violations})
    failures = [step["index"] for step in steps if not step["strict_pose_pass"]]
    task_failures = [step["index"] for step in steps if step["task_pass"] is False]
    return {"status": "CANDIDATE_RESEARCH_ONLY", "offline_only": True,
            "research_only": True, "hardware_validated": False,
            "physical_motion_not_run": True, "calibration_status": "synthetic_uncalibrated",
            "time_semantics": "UNKNOWN_training_action_interval_no_execution_timing",
            "q0_rad": q0.tolist(), "q_candidate_rad": q.tolist(), "steps": steps,
            "strict_pose_complete": bool(outcome.success and not failures),
            "position_only_complete": bool(outcome.success and all(
                step["position_residual_m"] <= config.position_tolerance_m
                and step["workspace"] != "REJECTED" and step["collision"] != "REJECTED"
                for step in steps)),
            "first_strict_pose_failure_index": failures[0] if failures else None,
            "strict_pose_passed_steps": h-len(failures),
            "task_complete": None if task_geometry is None else bool(outcome.success and not task_failures),
            "first_task_failure_index": None if not task_failures else task_failures[0],
            "solver_success": bool(outcome.success), "solver_status": int(outcome.status),
            "solver_message": str(outcome.message), "nfev": int(outcome.nfev),
            "njev": None if outcome.njev is None else int(outcome.njev),
            "cost": float(outcome.cost), "elapsed_s": perf_counter()-started,
            "config": asdict(config),
            "task_geometry": None if task_geometry is None else asdict(task_geometry),
            "task_weights": None if task_geometry is None else asdict(task_weights),
            "joint_limits": "PASS" if all(
                step["minimum_joint_margin_rad"] >= -1e-9 for step in steps) else "REJECTED",
            "workspace_check": "NOT_CHECKED" if ik.workspace_check is None else (
                "PASS" if all(step["workspace"] == "PASS" for step in steps) else "REJECTED"),
            "collision_check": "NOT_CHECKED" if ik.collision_check is None else (
                "PASS" if all(step["collision"] == "PASS" for step in steps) else "REJECTED")}


def retarget_horizon(action, ik, q0, source_T0, frame_map, *, mode,
                     config=HorizonIKConfig(), seed=None, task_geometry=None,
                     task_weights=TaskWeights()):
    references = build_fixed_references(action, ik, q0, source_T0, frame_map, mode=mode)
    result = solve_horizon(ik, references["target_goals"], q0, config=config, seed=seed,
                           task_geometry=task_geometry, task_weights=task_weights)
    return {"references": references, "solution": result,
            "gripper_intents": references["gripper_intents"],
            "offline_only": True, "research_only": True, "hardware_validated": False}
