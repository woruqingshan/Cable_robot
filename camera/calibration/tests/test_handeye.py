"""Geometry and safety gates with known synthetic transforms; no robot or ROS needed."""
import importlib.util
from hashlib import sha256
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ros2" / "handeye_calibration"))
from handeye_calibration.core import BoardSpec, checked_transform, detect_checkerboard, inverse, intrinsics_from_info

spec = importlib.util.spec_from_file_location("handeye_solve", ROOT / "calibration" / "solve.py")
solve = importlib.util.module_from_spec(spec)
spec.loader.exec_module(solve)


def pose(vector, translation):
    result = np.eye(4)
    result[:3, :3] = cv2.Rodrigues(np.asarray(vector, dtype=float))[0]
    result[:3, 3] = translation
    return result


def test_known_handeye_transform_and_independent_validation():
    rng = np.random.default_rng(20261130)
    actual = pose([0.19, -0.13, 0.08], [0.032, -0.014, 0.071])
    board = pose([0.03, 0.08, -0.04], [0.4, 0.03, 0.95])
    rows = []
    for index in range(30):
        hand = pose(rng.uniform(-0.4, 0.4, 3),
                    [rng.uniform(-0.15, 0.15), rng.uniform(-0.15, 0.15), rng.uniform(0.2, 0.35)])
        camera_target = inverse(actual) @ inverse(hand) @ board
        assert camera_target[2, 3] > 0
        rows.append({"sample_id": f"sample_{index:04d}", "T_base_hand": hand.tolist(),
                     "T_camera_target": camera_target.tolist()})
    result = solve.solve_pairs(rows)
    recovered = np.asarray(result["methods"][result["selected_method"]]["T_hand_camera"])
    assert np.linalg.norm(recovered[:3, 3] - actual[:3, 3]) < 1e-8
    assert solve.angular_distance_deg(recovered, actual) < 1e-5
    assert result["methods"][result["selected_method"]]["validation"]["translation_rms_mm"] < 1e-5
    assert set(result["train_ids"]).isdisjoint(result["validation_ids"])


def test_reject_degenerate_pose_distribution():
    hand = np.eye(4).tolist()
    target = pose([0, 0, 0], [0, 0, 0.5]).tolist()
    with pytest.raises(ValueError, match="rotation or axis diversity"):
        solve.solve_pairs([{"sample_id": str(i), "T_base_hand": hand,
                           "T_camera_target": target} for i in range(16)])


def test_board_units_and_rectified_intrinsics():
    board = BoardSpec(9, 6, 10.0)
    assert np.isclose(board.object_points()[1, 0], 0.01)
    assert board.as_dict()["pattern_width_m"] == 0.1
    info = {"width": 848, "height": 480, "frame_id": "wrist_color_optical_frame",
            "distortion_model": "plumb_bob", "k": [400, 0, 420, 0, 401, 240, 0, 0, 1],
            "p": [402, 0, 421, 0, 0, 403, 241, 0, 0, 0, 1, 0],
            "d": [0.1, 0.01, 0, 0, 0]}
    rect = intrinsics_from_info(info, rectified=True)
    raw = intrinsics_from_info(info, rectified=False)
    assert rect["matrix"][0, 0] == 402 and np.all(rect["distortion"] == 0)
    assert raw["matrix"][0, 0] == 400 and raw["distortion"][0] == 0.1
    with pytest.raises(ValueError):
        BoardSpec(9, 6, -1)


def test_transform_rejects_reflection():
    reflected = np.eye(4)
    reflected[0, 0] = -1
    with pytest.raises(ValueError, match="invalid rotation"):
        checked_transform(reflected, "reflection")


def test_printed_checkerboard_detection_and_pnp():
    board = BoardSpec()
    squares = np.full((480, 848), 127, dtype=np.uint8)
    for y in range(7):
        for x in range(10):
            squares[60 + 50*y:110 + 50*y, 130 + 50*x:180 + 50*x] = 255 if (x+y) % 2 else 0
    intrinsics = {"height": 480, "width": 848,
                  "matrix": np.array([[500., 0, 424.], [0, 500., 240.], [0, 0, 1]]),
                  "distortion": np.zeros(5)}
    result = detect_checkerboard(np.repeat(squares[:, :, None], 3, axis=2), board, intrinsics)
    assert result["reprojection_rms_px"] < 1
    assert result["origin_square_phase"] in ("black", "white")
    assert len(result["corners_px"]) == 54


def test_offline_session_file_round_trip(tmp_path):
    actual = pose([0.1, 0.05, -0.08], [0.02, 0.01, 0.05])
    board_pose = pose([0, 0.1, 0], [0.2, 0.01, 0.9])
    rng = np.random.default_rng(91)
    session = tmp_path / "handeye"
    (session / "samples").mkdir(parents=True)
    urdf = b"<robot name='synthetic'/>"
    servo = b"synthetic: true\n"
    (session / "expanded_urdf.urdf").write_bytes(urdf)
    (session / "servo_configuration.yaml").write_bytes(servo)
    config_hash = sha256(servo).hexdigest()
    (session / "manifest.json").write_text(json.dumps({
        "schema_version": 1, "camera_link": "link4", "base_frame": "base_link",
        "camera_optical_frame_id": "wrist_color_optical_frame",
        "physical_joint_calibration": False, "board": BoardSpec().as_dict(),
        "urdf_sha256": sha256(urdf).hexdigest(), "servo_configuration_sha256": config_hash,
        "quality": {"max_reprojection_px": 1.5}}))
    for index in range(20):
        hand = pose(rng.uniform(-0.35, 0.35, 3),
                    [rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), 0.3])
        target = inverse(actual) @ inverse(hand) @ board_pose
        name = f"sample_{index:04d}"
        folder = session / "samples" / name
        folder.mkdir()
        image = b"synthetic-png-placeholder"
        (folder / "rgb.png").write_bytes(image)
        (folder / "sample.json").write_text(json.dumps({
            "sample_id": name, "quality": {"accepted": True},
            "camera_link": "link4", "base_frame": "base_link",
            "camera_optical_frame_id": "wrist_color_optical_frame",
            "physical_joint_calibration": False, "raw_pulses": [500]*6,
            "nominal_joint_rad": [0.0]*6, "reprojection_rms_px": 0.2,
            "image_feedback_receive_skew_ns": 20_000_000,
            "conversion": {"configuration_sha256": config_hash},
            "rgb_png": "rgb.png", "rgb_sha256": sha256(image).hexdigest(),
            "T_base_hand": hand.tolist(), "T_camera_target": target.tolist()}))
    output = tmp_path / "result"
    solve.main([str(session), "--output", str(output)])
    result = json.loads((output / "calibration.json").read_text())
    assert result["parent_frame"] == "link4"
    assert result["physical_joint_calibration"] is False
    assert np.linalg.norm(np.asarray(result["translation_m"]) - actual[:3, 3]) < 1e-8
    assert (output / "calibration.yaml").is_file()
