"""R3-A2 synthetic IDC task geometry and independent constraint checks.

These quantities describe research geometry only. They do not certify an RJ45
port, camera calibration, collision-free path, or executable motion.
"""

from dataclasses import asdict, dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ..geometry.se3 import validate_transform


def _unit(values, name):
    vector = np.asarray(values, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError(f"{name} must be a finite three-vector")
    norm = np.linalg.norm(vector)
    if norm <= 1e-9:
        raise ValueError(f"{name} must be nonzero")
    return vector / norm


def _feature_perpendicular(feature, axis, name):
    projected = _unit(feature, name)
    projected = projected - np.dot(projected, axis) * axis
    return _unit(projected, name + " perpendicular component")


@dataclass(frozen=True)
class TaskGeometry:
    T_base_port: tuple
    port_axis_port: tuple = (0., 0., 1.)
    port_latch_port: tuple = (1., 0., 0.)
    tool_axis_tcp: tuple = (0., 0., 1.)
    tool_latch_tcp: tuple = (1., 0., 0.)
    lateral_tolerance_m: float = 0.005
    axis_tolerance_rad: float = 0.10
    latch_tolerance_rad: float = 0.15
    orientation_relaxation_rad: float = 0.30
    source: str = "SYNTHETIC"

    def __post_init__(self):
        if self.source != "SYNTHETIC":
            raise ValueError("R3-A accepts only explicitly SYNTHETIC task geometry")
        matrix = validate_transform(self.T_base_port)
        object.__setattr__(self, "T_base_port", tuple(tuple(float(x) for x in row) for row in matrix))
        port_axis = _unit(self.port_axis_port, "port_axis_port")
        tool_axis = _unit(self.tool_axis_tcp, "tool_axis_tcp")
        port_latch = _feature_perpendicular(self.port_latch_port, port_axis, "port_latch_port")
        tool_latch = _feature_perpendicular(self.tool_latch_tcp, tool_axis, "tool_latch_tcp")
        for name, value in (("port_axis_port", port_axis), ("tool_axis_tcp", tool_axis),
                            ("port_latch_port", port_latch), ("tool_latch_tcp", tool_latch)):
            object.__setattr__(self, name, tuple(value.tolist()))
        for name in ("lateral_tolerance_m", "axis_tolerance_rad", "latch_tolerance_rad",
                     "orientation_relaxation_rad"):
            value = getattr(self, name)
            if not np.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be positive and finite")
        if any(getattr(self, name) > np.pi for name in ("axis_tolerance_rad", "latch_tolerance_rad",
                                                      "orientation_relaxation_rad")):
            raise ValueError("angular tolerances must not exceed pi")


@dataclass(frozen=True)
class TaskWeights:
    axis: float = 1.0
    lateral: float = 1.0
    latch: float = 0.5
    relaxation: float = 0.2

    def __post_init__(self):
        if any(not np.isfinite(value) or value < 0 for value in asdict(self).values()):
            raise ValueError("task weights must be finite and nonnegative")


def measure_task(pose, target_pose, geometry: TaskGeometry):
    """Report signed insertion direction, lateral error, latch and roll bounds."""
    actual = validate_transform(pose)
    target = validate_transform(target_pose)
    port = validate_transform(geometry.T_base_port)
    axis = port[:3, :3] @ np.asarray(geometry.port_axis_port)
    port_latch = port[:3, :3] @ np.asarray(geometry.port_latch_port)
    tool_axis = actual[:3, :3] @ np.asarray(geometry.tool_axis_tcp)
    tool_latch = actual[:3, :3] @ np.asarray(geometry.tool_latch_tcp)
    axis_angle = float(np.arctan2(np.linalg.norm(np.cross(axis, tool_axis)),
                                  np.dot(axis, tool_axis)))  # reverse direction is pi, not zero
    offset = actual[:3, 3] - port[:3, 3]
    along = float(np.dot(offset, axis))
    lateral_vector = offset - along * axis
    lateral = float(np.linalg.norm(lateral_vector))
    # Latch feature is explicitly projected into the port's transverse plane.
    projected_latch = tool_latch - np.dot(tool_latch, axis) * axis
    latch_norm = np.linalg.norm(projected_latch)
    if latch_norm <= 1e-9:
        latch_angle = np.pi
    else:
        projected_latch /= latch_norm
        latch_angle = abs(float(np.arctan2(np.dot(axis, np.cross(port_latch, projected_latch)),
                                         np.dot(port_latch, projected_latch))))
    rv = Rotation.from_matrix(target[:3, :3] @ actual[:3, :3].T).as_rotvec()
    axial_rotation = abs(float(np.dot(rv, axis)))
    excess = max(axial_rotation - geometry.orientation_relaxation_rad, 0.)
    violations = []
    if axis_angle > geometry.axis_tolerance_rad:
        violations.append("TASK_AXIS_EXCEEDED")
    if lateral > geometry.lateral_tolerance_m:
        violations.append("TASK_LATERAL_EXCEEDED")
    if latch_angle > geometry.latch_tolerance_rad:
        violations.append("TASK_LATCH_EXCEEDED")
    if excess > 1e-6:
        violations.append("BOUNDED_ORIENTATION_RELAXATION_EXCEEDED")
    return {"axis_angle_rad": axis_angle, "lateral_error_m": lateral,
            "lateral_error_vector_m": lateral_vector.tolist(), "along_axis_m": along,
            "latch_angle_rad": latch_angle, "axial_orientation_error_rad": axial_rotation,
            "orientation_relaxation_excess_rad": excess,
            "task_constraints_pass": not violations, "violations": violations,
            "geometry_source": "SYNTHETIC"}


def task_penalty(measurement, geometry: TaskGeometry, weights: TaskWeights):
    """Soft optimizer terms; callers must separately enforce measured bounds."""
    return np.asarray([
        np.sqrt(weights.axis) * max(measurement["axis_angle_rad"]-geometry.axis_tolerance_rad, 0.) / geometry.axis_tolerance_rad,
        np.sqrt(weights.lateral) * max(measurement["lateral_error_m"]-geometry.lateral_tolerance_m, 0.) / geometry.lateral_tolerance_m,
        np.sqrt(weights.latch) * max(measurement["latch_angle_rad"]-geometry.latch_tolerance_rad, 0.) / geometry.latch_tolerance_rad,
        np.sqrt(weights.relaxation) * measurement["orientation_relaxation_excess_rad"] / geometry.orientation_relaxation_rad,
    ], dtype=float)
