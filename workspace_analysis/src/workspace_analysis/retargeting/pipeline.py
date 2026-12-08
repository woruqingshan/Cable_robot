"""R2-C: hypothetical, offline-only sequential task-space retargeting."""

from dataclasses import asdict, dataclass
from time import perf_counter

import numpy as np
from ..geometry.se3 import validate_transform
from .source_action import interpret_chunk, source_goal


@dataclass(frozen=True)
class RetargetingStep:
    index: int
    source_current_T: tuple
    source_goal_T: tuple
    target_current_T: tuple
    target_goal_T: tuple
    gripper_intent: str
    ik: dict


def _tuple_matrix(t):
    return tuple(tuple(float(v) for v in row) for row in t)


def target_goal(source_current, source_next, target_current, *, mode, T_target_base_source_base):
    """Map a source spatial delta, or re-express it in the target TCP frame.

    The constant base-frame correspondence is a declared research assumption.
    No physical source/target calibration is implied by either mode.
    """
    src = validate_transform(source_current)
    nxt = validate_transform(source_next)
    dst = validate_transform(target_current)
    mapping = validate_transform(T_target_base_source_base)
    out = dst.copy()
    dpos_source = nxt[:3, 3] - src[:3, 3]
    drot_source = nxt[:3, :3] @ src[:3, :3].T
    if mode == "source_faithful":
        rotation = mapping[:3, :3]
        out[:3, 3] += rotation @ dpos_source
        out[:3, :3] = rotation @ drot_source @ rotation.T @ dst[:3, :3]
    elif mode == "tool_local":
        dpos_local = src[:3, :3].T @ dpos_source
        drot_local = src[:3, :3].T @ drot_source @ src[:3, :3]
        out[:3, 3] += dst[:3, :3] @ dpos_local
        out[:3, :3] = dst[:3, :3] @ drot_local
    else:
        raise ValueError("mode must be source_faithful or tool_local")
    return validate_transform(out)


def retarget_offline(action, ik, q0, source_T0, T_target_base_source_base, *, mode,
                     calibration_status="synthetic_uncalibrated"):
    if calibration_status != "synthetic_uncalibrated":
        raise ValueError("R2 accepts only explicitly uncalibrated synthetic mapping")
    source = validate_transform(source_T0)
    previous_source_goal_orientation = source[:3, :3].copy()
    mapping = validate_transform(T_target_base_source_base)
    chunk = interpret_chunk(action)
    q = ik.model.validate_q(q0)
    began = perf_counter()
    steps = []
    failure_index = None
    for delta in chunk.deltas:
        actual = ik.tcp(q)
        src_next = source_goal(source, delta,
                               previous_goal_orientation=previous_source_goal_orientation)
        goal = target_goal(source, src_next, actual, mode=mode,
                           T_target_base_source_base=mapping)
        candidate = ik.solve(goal, q, mode="weighted_orientation")
        steps.append(RetargetingStep(delta.index, _tuple_matrix(source), _tuple_matrix(src_next),
                                     _tuple_matrix(actual), _tuple_matrix(goal),
                                     delta.gripper.intent, asdict(candidate)))
        if not candidate.accepted:
            failure_index = delta.index
            break
        q = np.asarray(candidate.q_rad)
        source = src_next  # hypothetical perfect source tracking, not measured feedback
        previous_source_goal_orientation = src_next[:3, :3].copy()
    return {
        "status": "COMPLETE_RESEARCH_ONLY" if failure_index is None else "REJECTED_RESEARCH_ONLY",
        "action_id": chunk.action_id, "mode": mode,
        "offline_only": True, "research_only": True, "hardware_validated": False,
        "calibration_status": calibration_status,
        "tracking_assumption": "hypothetical_perfect_tracking",
        "time_semantics": "UNKNOWN_training_action_interval_no_execution_timing",
        "source_to_target_T": _tuple_matrix(mapping),
        "source_T0": _tuple_matrix(validate_transform(source_T0)),
        "native_action": [list(row) for row in chunk.raw_actions],
        "source_interpretation": [asdict(item) for item in chunk.deltas],
        "steps": [asdict(step) for step in steps],
        "first_failure_index": failure_index,
        "completed_steps": len(steps) if failure_index is None else failure_index,
        "chunk_completion_rate": (len(steps) if failure_index is None else failure_index) / len(chunk.deltas),
        "workspace_check": "NOT_CHECKED" if ik.workspace_check is None else "PER_STEP",
        "collision_check": "NOT_CHECKED" if ik.collision_check is None else "PER_STEP",
        "conversion_elapsed_s": perf_counter() - began,
    }
