"""R2-B: generic bounded reference-pose IK, reusing the project's FK.

This solver does not own robot geometry. The production constructor uses the
existing PyKDL ForwardKinematics; an injected FK is only for isolated tests.
"""

from dataclasses import dataclass
from time import perf_counter
from typing import Callable

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ..geometry.se3 import validate_transform


@dataclass(frozen=True)
class IKConfig:
    position_tolerance_m: float = 0.005
    orientation_tolerance_rad: float = 0.10
    position_weight: float = 1.0
    orientation_weight: float = 0.02
    continuity_weight: float = 0.001
    max_nfev: int = 150

    def __post_init__(self):
        values = (self.position_tolerance_m, self.orientation_tolerance_rad,
                  self.position_weight, self.orientation_weight, self.continuity_weight)
        if any(not np.isfinite(v) or v < 0 for v in values) or min(values[:2]) <= 0 or self.max_nfev < 1:
            raise ValueError("invalid IK tolerances, weights or evaluation budget")


@dataclass(frozen=True)
class IKCandidate:
    mode: str
    accepted: bool
    q_rad: tuple[float, ...]
    target_T_base_tcp: tuple[tuple[float, ...], ...]
    fk_T_base_tcp: tuple[tuple[float, ...], ...]
    position_residual_m: float
    orientation_residual_rad: float
    joint_step_rad: float
    joint_limits: str
    workspace: str
    collision: str
    failure_reason: str | None
    nfev: int
    elapsed_s: float


def _matrix_tuple(t):
    return tuple(tuple(float(v) for v in row) for row in t)


class ReferencePoseIK:
    def __init__(self, model, *, fk=None, T_ee_tcp=None, workspace_check: Callable | None = None,
                 collision_check: Callable | None = None, config: IKConfig = IKConfig()):
        self.model = model
        if fk is None:
            from ..robot.fk import ForwardKinematics
            fk = ForwardKinematics(model)
        self.fk = fk
        self.tool = validate_transform(np.eye(4) if T_ee_tcp is None else T_ee_tcp)
        self.workspace_check = workspace_check
        self.collision_check = collision_check
        self.config = config
        self.limits = np.asarray(model.limits, dtype=float)
        if (self.limits.ndim != 2 or self.limits.shape[1] != 2
                or not np.isfinite(self.limits).all()
                or np.any(self.limits[:, 0] >= self.limits[:, 1])):
            raise ValueError("invalid bounded joint limits")

    def tcp(self, q):
        return validate_transform(self.fk(self.model.validate_q(q)) @ self.tool)

    def solve(self, target_T_base_tcp, q_previous, *, mode="weighted_orientation"):
        if mode not in ("position_only", "weighted_orientation"):
            raise ValueError("unknown IK mode")
        cfg = self.config
        target = validate_transform(target_T_base_tcp)
        previous = self.model.validate_q(q_previous)
        started = perf_counter()
        def residual(q):
            pose = self.tcp(q)
            pos = np.sqrt(cfg.position_weight) * (pose[:3, 3] - target[:3, 3])
            parts = [pos]
            if mode == "weighted_orientation":
                rotation_error = Rotation.from_matrix(target[:3, :3] @ pose[:3, :3].T).as_rotvec()
                parts.append(np.sqrt(cfg.orientation_weight) * rotation_error)
            parts.append(np.sqrt(cfg.continuity_weight) * (q - previous))
            return np.concatenate(parts)
        # At exact bounds, trust-region reflective requires a strictly interior seed.
        epsilon = np.minimum(1e-10, (self.limits[:, 1] - self.limits[:, 0]) / 4)
        seed = np.clip(previous, self.limits[:, 0] + epsilon, self.limits[:, 1] - epsilon)
        result = least_squares(residual, seed, bounds=(self.limits[:, 0], self.limits[:, 1]),
                               method="trf", max_nfev=cfg.max_nfev)
        q = self.model.validate_q(result.x)
        actual = self.tcp(q)
        p_error = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
        r_error = float(Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).magnitude())
        workspace = "NOT_CHECKED" if self.workspace_check is None else (
            "PASS" if self.workspace_check(q, actual) else "REJECTED")
        collision = "NOT_CHECKED" if self.collision_check is None else (
            "PASS" if self.collision_check(q, actual) else "REJECTED")
        reasons = []
        if not result.success: reasons.append("OPTIMIZER_DID_NOT_CONVERGE")
        if p_error > cfg.position_tolerance_m: reasons.append("POSITION_RESIDUAL_EXCEEDED")
        if mode == "weighted_orientation" and r_error > cfg.orientation_tolerance_rad:
            reasons.append("ORIENTATION_RESIDUAL_EXCEEDED")
        if workspace == "REJECTED": reasons.append("WORKSPACE_REJECTED")
        if collision == "REJECTED": reasons.append("COLLISION_REJECTED")
        return IKCandidate(mode, not reasons, tuple(q.tolist()), _matrix_tuple(target),
                           _matrix_tuple(actual), p_error, r_error,
                           float(np.linalg.norm(q - previous)), "PASS", workspace, collision,
                           ",".join(reasons) or None, int(result.nfev), perf_counter() - started)
