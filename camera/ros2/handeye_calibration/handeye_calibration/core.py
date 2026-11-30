"""ROS-independent checkerboard geometry, camera intrinsics and pose validation."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class BoardSpec:
    corners_x: int = 9
    corners_y: int = 6
    square_mm: float = 10.0

    def __post_init__(self):
        if (type(self.corners_x) is not int or type(self.corners_y) is not int
                or not 3 <= self.corners_x <= 30 or not 3 <= self.corners_y <= 30):
            raise ValueError("internal corner counts must be integers in [3, 30]")
        if not math.isfinite(self.square_mm) or not 1 <= self.square_mm <= 100:
            raise ValueError("measured square side must be in [1, 100] mm")

    @property
    def square_m(self):
        return self.square_mm / 1000.0

    def object_points(self):
        points = np.zeros((self.corners_x * self.corners_y, 3), dtype=np.float64)
        points[:, :2] = np.mgrid[0:self.corners_x, 0:self.corners_y].T.reshape(-1, 2) * self.square_m
        return points

    def as_dict(self):
        return {"corners_x": self.corners_x, "corners_y": self.corners_y,
                "square_mm": self.square_mm, "square_m": self.square_m,
                "squares_x": self.corners_x + 1, "squares_y": self.corners_y + 1,
                "pattern_width_m": (self.corners_x + 1) * self.square_m,
                "pattern_height_m": (self.corners_y + 1) * self.square_m,
                "phase_distinguishes_180_deg": bool((self.corners_x + self.corners_y) % 2)}


def intrinsics_from_info(info, *, rectified):
    """Use P with zero distortion for image_rect_raw; use K+D for raw images."""
    width, height = int(info["width"]), int(info["height"])
    if not 0 < width <= 4096 or not 0 < height <= 4096:
        raise ValueError("invalid CameraInfo dimensions")
    if info.get("distortion_model") not in ("plumb_bob", "rational_polynomial"):
        raise ValueError("unsupported CameraInfo distortion model")
    k = np.asarray(info["k"], dtype=np.float64)
    p = np.asarray(info["p"], dtype=np.float64)
    d = np.asarray(info["d"], dtype=np.float64)
    if k.shape != (9,) or p.shape != (12,) or not 4 <= d.size <= 14:
        raise ValueError("malformed CameraInfo matrices")
    if not (np.isfinite(k).all() and np.isfinite(p).all() and np.isfinite(d).all()):
        raise ValueError("non-finite CameraInfo matrices")
    matrix = p.reshape(3, 4)[:, :3] if rectified else k.reshape(3, 3)
    distortion = np.zeros(5, dtype=np.float64) if rectified else d
    if matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or not np.allclose(matrix[2], [0, 0, 1], atol=1e-8):
        raise ValueError("invalid CameraInfo focal lengths or projection row")
    return {"matrix": matrix, "distortion": distortion,
            "frame_id": str(info["frame_id"]), "width": width, "height": height,
            "rectified": bool(rectified), "intrinsics_source": "P_zero_distortion" if rectified else "K_D"}


def corner_phase(gray, corners, corners_x):
    """Relative color of the square outside corner zero; detects 180° flips for a 10×7 board."""
    points = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
    origin = points[0]
    u = points[1] - origin
    v = points[corners_x] - origin
    if abs(np.cross(u, v)) < 4:
        raise ValueError("checkerboard corner axes are degenerate")

    def sample(position):
        x, y = np.rint(position).astype(int)
        if x < 2 or y < 2 or x >= gray.shape[1] - 2 or y >= gray.shape[0] - 2:
            raise ValueError("checkerboard margin is too small for orientation check")
        return float(np.median(gray[y-2:y+3, x-2:x+3]))

    first = sample(origin - 0.45 * u - 0.45 * v)
    neighbor = sample(origin + 0.45 * u - 0.45 * v)
    contrast = abs(first - neighbor)
    if contrast < 15:
        raise ValueError("checkerboard origin color contrast is insufficient")
    return {"origin_square_phase": "black" if first < neighbor else "white",
            "contrast_gray": contrast, "axis_cross_px2": float(np.cross(u, v))}


def detect_checkerboard(rgb, board, intrinsics, *, max_reprojection_px=1.5):
    image = np.asarray(rgb)
    if image.dtype != np.uint8 or image.shape != (intrinsics["height"], intrinsics["width"], 3):
        raise ValueError("RGB frame does not match CameraInfo size or rgb8 type")
    gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
    size = (board.corners_x, board.corners_y)
    flags = getattr(cv2, "CALIB_CB_EXHAUSTIVE", 0) | getattr(cv2, "CALIB_CB_ACCURACY", 0)
    found, corners = cv2.findChessboardCornersSB(gray, size, flags=flags)
    method = "findChessboardCornersSB"
    if not found:
        found, corners = cv2.findChessboardCorners(
            gray, size, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        method = "findChessboardCorners+cornerSubPix"
        if found:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                      (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01))
    if not found or corners is None or len(corners) != board.corners_x * board.corners_y:
        raise ValueError("checkerboard internal corners not detected")
    corners = np.asarray(corners, dtype=np.float64).reshape(-1, 2)
    if (np.min(corners[:, 0]) < 5 or np.min(corners[:, 1]) < 5
            or np.max(corners[:, 0]) > image.shape[1] - 6
            or np.max(corners[:, 1]) > image.shape[0] - 6):
        raise ValueError("checkerboard too close to image border")
    phase = corner_phase(gray, corners, board.corners_x)
    object_points = board.object_points()
    ok, rotation_vector, translation_vector = cv2.solvePnP(
        object_points, corners, intrinsics["matrix"], intrinsics["distortion"],
        flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or not np.isfinite(rotation_vector).all() or not np.isfinite(translation_vector).all():
        raise ValueError("checkerboard PnP failed")
    if float(translation_vector[2, 0]) <= 0:
        raise ValueError("checkerboard pose is behind the camera")
    projected, _ = cv2.projectPoints(object_points, rotation_vector, translation_vector,
                                     intrinsics["matrix"], intrinsics["distortion"])
    error = np.linalg.norm(projected.reshape(-1, 2) - corners, axis=1)
    rms = float(np.sqrt(np.mean(error ** 2)))
    if not math.isfinite(rms) or rms > max_reprojection_px:
        raise ValueError(f"reprojection RMS {rms:.3f} px exceeds {max_reprojection_px:.3f} px")
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(rotation_vector)[0]
    transform[:3, 3] = translation_vector.reshape(3)
    return {"corners_px": corners.tolist(), "T_camera_target": transform.tolist(),
            "reprojection_rms_px": rms, "reprojection_max_px": float(np.max(error)),
            "detector": method, **phase}


def checked_transform(value, name):
    matrix = np.asarray(value, dtype=np.float64)
    if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
        raise ValueError(f"{name} must be a finite 4×4 transform")
    if not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-8):
        raise ValueError(f"{name} has an invalid homogeneous row")
    rotation = matrix[:3, :3]
    if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-4) or abs(np.linalg.det(rotation) - 1) > 1e-4:
        raise ValueError(f"{name} has an invalid rotation")
    return matrix


def inverse(transform):
    matrix = checked_transform(transform, "transform")
    result = np.eye(4)
    result[:3, :3] = matrix[:3, :3].T
    result[:3, 3] = -matrix[:3, :3].T @ matrix[:3, 3]
    return result


def angular_distance_deg(a, b):
    rotation = np.asarray(a)[:3, :3].T @ np.asarray(b)[:3, :3]
    cosine = np.clip((np.trace(rotation) - 1) / 2, -1, 1)
    return float(np.degrees(np.arccos(cosine)))
