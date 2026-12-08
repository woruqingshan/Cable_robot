"""R2-A: interpret official LIBERO OSC_POSE actions without execution authority.

Controller semantics are pinned to robosuite v1.4.1 osc_pose.json, Controller.scale_action,
OperationalSpaceController.set_goal and control_utils.set_goal_{position,orientation}.
No action timing or source-to-JetRover calibration is inferred here.
"""

from dataclasses import dataclass
from typing import Mapping

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry.se3 import validate_transform


CHANNELS = ["delta_x", "delta_y", "delta_z", "delta_axis_angle_x",
            "delta_axis_angle_y", "delta_axis_angle_z", "gripper_command"]
OPENPI_REVISION = "c1e40ac360185778c98cf20da2820e22d2d415e7"
CHECKPOINT_SHA = "303a4e354814928e1d29b75e310f2c1ac7e7e29b62f48395b631045ca1cffc73"
STATS_SHA = "b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84"
SCALE = np.array([.05, .05, .05, .5, .5, .5], dtype=float)


class SourceContractError(ValueError):
    pass


@dataclass(frozen=True)
class GripperIntent:
    raw_command: float
    intent: str  # open, close, or hold; no JetRover physical target


@dataclass(frozen=True)
class TaskSpaceDelta:
    index: int
    raw_action: tuple[float, ...]
    clipped_arm_input: tuple[float, ...]
    translation_source_base_m: tuple[float, ...]
    axis_angle_source_base_rad: tuple[float, ...]
    gripper: GripperIntent
    controller: str = "robosuite_v1.4.1_OSC_POSE_control_delta"
    reference_frame: str = "source_base"
    time_semantics: str = "UNKNOWN_training_action_interval"


@dataclass(frozen=True)
class SourceActionChunk:
    action_id: str
    raw_actions: tuple[tuple[float, ...], ...]
    deltas: tuple[TaskSpaceDelta, ...]
    policy_identity: Mapping[str, object]
    provenance: Mapping[str, object]
    offline_only: bool = True
    research_only: bool = True
    hardware_validated: bool = False


def _field(record, name):
    return record[name] if isinstance(record, dict) else getattr(record, name)


def validate_policy_chunk(action):
    """Reject mismatched or synthetic output before interpreting any numeric channel."""
    try:
        from vla_protocol.action import PolicyActionChunk
        action = action if isinstance(action, PolicyActionChunk) else PolicyActionChunk.model_validate(action)
        p = _field(action, "policy")
        expected = {
            "policy_type": "pi05_libero",
            "policy_version": "official_openpi_libero_research_v1",
            "framework_revision": OPENPI_REVISION,
            "checkpoint_revision": CHECKPOINT_SHA,
            "processor_id": "official_openpi_pi05_libero_v1",
            "normalization_id": "libero_quantile_checkpoint_stats_v1",
        }
        if any(_field(p, k) != v for k, v in expected.items()):
            raise SourceContractError("POLICY_IDENTITY_MISMATCH")
        meta = _field(action, "research_metadata")
        if (not isinstance(meta, dict) or meta.get("offline_only") is not True
                or meta.get("execution_enabled") is not False
                or meta.get("checkpoint_norm_stats_sha256") != STATS_SHA
                or meta.get("time_offsets_source") != "research_only_20hz_evaluation_assumption_training_interval_unknown"
                or meta.get("training_action_interval_verified") is not False):
            raise SourceContractError("RESEARCH_PROVENANCE_MISMATCH")
        if (_field(action, "native_action_space") != "pi05_libero_osc_pose_native_v1"
                or _field(action, "channel_names") != CHANNELS
                or _field(action, "units") != ["controller_input"] * 7
                or _field(action, "semantics") != "unknown"
                or _field(action, "synthetic") is not False
                or _field(action, "shape") != [10, 7]):
            raise SourceContractError("ACTION_CONTRACT_MISMATCH")
        h = _field(action, "horizon")
        if h is None or _field(h, "generated") != 10 or _field(h, "transmitted") != 10:
            raise SourceContractError("INCOMPLETE_NATIVE_HORIZON")
        raw = np.asarray(_field(action, "values"), dtype=float)
        if raw.shape != (10, 7) or not np.isfinite(raw).all():
            raise SourceContractError("INVALID_NATIVE_VALUES")
        return raw.copy(), dict(expected), dict(meta)
    except (KeyError, TypeError, AttributeError, ValueError) as exc:
        if isinstance(exc, SourceContractError):
            raise
        raise SourceContractError(f"INVALID_POLICY_CHUNK: {exc}") from exc


def interpret_step(row, index=0):
    """Retain raw values, then reproduce v1.4.1 arm clipping and symmetric scaling."""
    raw = np.asarray(row, dtype=float)
    if raw.shape != (7,) or not np.isfinite(raw).all():
        raise SourceContractError("INVALID_NATIVE_STEP")
    clipped = np.clip(raw[:6], -1., 1.)
    scaled = clipped * SCALE
    # PandaGripper.format_action uses sign, not magnitude: + closes, - opens.
    grip = "close" if raw[6] > 0 else "open" if raw[6] < 0 else "hold"
    return TaskSpaceDelta(index, tuple(raw.tolist()), tuple(clipped.tolist()),
                          tuple(scaled[:3].tolist()), tuple(scaled[3:].tolist()),
                          GripperIntent(float(raw[6]), grip))


def interpret_chunk(action):
    raw, identity, metadata = validate_policy_chunk(action)
    return SourceActionChunk(_field(action, "action_id"),
                             tuple(tuple(row) for row in raw.tolist()),
                             tuple(interpret_step(row, i) for i, row in enumerate(raw)),
                             identity, {"research_metadata": metadata,
                                        "controller_config": "robosuite_v1.4.1/osc_pose.json",
                                        "input_clip": [-1., 1.], "arm_scale": SCALE.tolist(),
                                        "source_state_required_for_absolute_goal": True,
                                        "gripper_physical_position_unknown": True,
                                        "training_action_interval_verified": False})


def source_goal(current_source_pose, delta, *, previous_goal_orientation=None):
    """Robosuite OSC goal from *current* source EE pose, not a previous goal.

    R_goal = Exp(axis-angle in source base) @ R_current (left multiplication).
    Robosuite retains its previous orientation goal for a zero rotation command;
    if that prior goal is unavailable, the current orientation is the explicit
    diagnostic assumption.
    """
    current = validate_transform(current_source_pose)
    goal = current.copy()
    goal[:3, 3] += np.asarray(delta.translation_source_base_m)
    rotvec = np.asarray(delta.axis_angle_source_base_rad)
    if np.any(~np.isclose(rotvec, 0., rtol=1e-5, atol=1e-8)):
        goal[:3, :3] = Rotation.from_rotvec(rotvec).as_matrix() @ current[:3, :3]
    elif previous_goal_orientation is not None:
        prior = np.eye(4)
        prior[:3, :3] = previous_goal_orientation
        goal[:3, :3] = validate_transform(prior)[:3, :3]
    return validate_transform(goal)
