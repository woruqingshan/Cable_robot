"""Offline π₀.₅-independent hand-eye solve; requires no ROS, robot or GPU.

T_base_hand @ T_hand_camera @ T_camera_target = T_base_target.
The hand frame is the camera's actual mounting link, normally link4.
"""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
from datetime import datetime, timezone

import cv2
import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / "ros2" / "handeye_calibration"
sys.path.insert(0, str(PACKAGE))
from handeye_calibration.core import angular_distance_deg, checked_transform  # noqa: E402


METHODS = {"Tsai": cv2.CALIB_HAND_EYE_TSAI, "Park": cv2.CALIB_HAND_EYE_PARK,
           "Horaud": cv2.CALIB_HAND_EYE_HORAUD}


def quaternion_xyzw(rotation):
    r = np.asarray(rotation, dtype=np.float64)
    q = np.empty(4, dtype=np.float64)
    trace = float(np.trace(r))
    if trace > 0:
        s = 2 * np.sqrt(trace + 1)
        q[:] = [(r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s,
                (r[1, 0] - r[0, 1]) / s, s / 4]
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2 * np.sqrt(max(0, 1 + r[i, i] - r[j, j] - r[k, k]))
        q[i] = s / 4
        q[j] = (r[j, i] + r[i, j]) / s
        q[k] = (r[k, i] + r[i, k]) / s
        q[3] = (r[k, j] - r[j, k]) / s
    q /= np.linalg.norm(q)
    return q.tolist()


def rotation_diversity(hand_poses):
    first = hand_poses[0][:3, :3]
    vectors = []
    angles = []
    for pose in hand_poses[1:]:
        vector, _ = cv2.Rodrigues(first.T @ pose[:3, :3])
        vector = vector.reshape(3)
        degrees = float(np.degrees(np.linalg.norm(vector)))
        angles.append(degrees)
        if degrees >= 2:
            vectors.append(vector / np.linalg.norm(vector))
    singular = np.linalg.svd(np.asarray(vectors), compute_uv=False) if len(vectors) >= 2 else np.array([0, 0])
    ratio = float(singular[1] / singular[0]) if singular[0] > 0 and len(singular) > 1 else 0.0
    result = {"max_relative_rotation_deg": max(angles, default=0.0),
              "distinct_rotation_axes": len(vectors), "axis_second_singular_ratio": ratio}
    if result["max_relative_rotation_deg"] < 10 or ratio < 0.08:
        raise ValueError(f"insufficient hand rotation or axis diversity: {result}")
    return result


def consensus_transform(poses):
    result = np.eye(4)
    result[:3, 3] = np.mean([pose[:3, 3] for pose in poses], axis=0)
    u, _, vt = np.linalg.svd(sum(pose[:3, :3] for pose in poses))
    sign = np.eye(3)
    sign[-1, -1] = np.linalg.det(u @ vt)
    result[:3, :3] = u @ sign @ vt
    return result


def residuals(poses, reference):
    return [{"translation_mm": float(np.linalg.norm(pose[:3, 3] - reference[:3, 3]) * 1000),
             "rotation_deg": angular_distance_deg(reference, pose)} for pose in poses]


def summary(rows):
    return {"translation_rms_mm": float(np.sqrt(np.mean([x["translation_mm"] ** 2 for x in rows]))),
            "rotation_rms_deg": float(np.sqrt(np.mean([x["rotation_deg"] ** 2 for x in rows]))),
            "translation_max_mm": max(x["translation_mm"] for x in rows),
            "rotation_max_deg": max(x["rotation_deg"] for x in rows)}


def solve_pairs(pairs, *, seed=17, validation_fraction=0.2, minimum_samples=12):
    """Return transforms and held-out fixed-board consistency, never physical accuracy claims."""
    if len(pairs) < minimum_samples or minimum_samples < 8:
        raise ValueError(f"need at least {minimum_samples} valid samples")
    if not 0.1 <= validation_fraction <= 0.4:
        raise ValueError("validation fraction must be in [0.1, 0.4]")
    ids = [str(row["sample_id"]) for row in pairs]
    if len(ids) != len(set(ids)):
        raise ValueError("duplicate sample IDs")
    hands = [checked_transform(row["T_base_hand"], "T_base_hand") for row in pairs]
    targets = [checked_transform(row["T_camera_target"], "T_camera_target") for row in pairs]
    if any(target[2, 3] <= 0 for target in targets):
        raise ValueError("target must be in front of camera")
    order = np.random.default_rng(seed).permutation(len(pairs))
    validation_count = max(3, round(len(pairs) * validation_fraction))
    valid_idx, train_idx = order[:validation_count], order[validation_count:]
    if len(train_idx) < 8:
        raise ValueError("not enough training poses after independent validation split")
    diversity = rotation_diversity([hands[i] for i in train_idx])
    results = {}
    for name, method in METHODS.items():
        try:
            rotation, translation = cv2.calibrateHandEye(
                [hands[i][:3, :3] for i in train_idx], [hands[i][:3, 3] for i in train_idx],
                [targets[i][:3, :3] for i in train_idx], [targets[i][:3, 3] for i in train_idx],
                method=method)
            x = np.eye(4)
            x[:3, :3], x[:3, 3] = rotation, np.asarray(translation).reshape(3)
            checked_transform(x, "T_hand_camera")
            board_poses = [hands[i] @ x @ targets[i] for i in range(len(pairs))]
            reference = consensus_transform([board_poses[i] for i in train_idx])
            all_residuals = residuals(board_poses, reference)
            training = summary([all_residuals[i] for i in train_idx])
            validation = summary([all_residuals[i] for i in valid_idx])
            med_t = float(np.median([r["translation_mm"] for r in all_residuals]))
            med_r = float(np.median([r["rotation_deg"] for r in all_residuals]))
            mad_t = float(np.median([abs(r["translation_mm"] - med_t) for r in all_residuals]))
            mad_r = float(np.median([abs(r["rotation_deg"] - med_r) for r in all_residuals]))
            outliers = [ids[i] for i, r in enumerate(all_residuals)
                        if r["translation_mm"] > max(5, med_t + 3 * 1.4826 * mad_t)
                        or r["rotation_deg"] > max(2, med_r + 3 * 1.4826 * mad_r)]
            results[name] = {"status": "PASS", "T_hand_camera": x.tolist(),
                             "T_base_target_consensus": reference.tolist(),
                             "translation_m": x[:3, 3].tolist(),
                             "quaternion_xyzw": quaternion_xyzw(x[:3, :3]),
                             "training": training, "validation": validation,
                             "per_sample": {ids[i]: all_residuals[i] for i in range(len(ids))},
                             "possible_outlier_ids": outliers}
        except (cv2.error, ValueError, np.linalg.LinAlgError) as exc:
            results[name] = {"status": "FAILED", "error": str(exc)}
    passing = {name: row for name, row in results.items() if row["status"] == "PASS"}
    if not passing:
        raise ValueError(f"all hand-eye methods failed: {results}")
    selected = min(passing, key=lambda name: (
        passing[name]["validation"]["translation_rms_mm"],
        passing[name]["validation"]["rotation_rms_deg"]))
    return {"status": "SOFTWARE_SOLVED_UNCALIBRATED_INPUT", "selected_method": selected,
            "sample_count": len(pairs), "train_ids": [ids[i] for i in train_idx],
            "validation_ids": [ids[i] for i in valid_idx], "rotation_diversity": diversity,
            "methods": results,
            "interpretation": "fixed-board consistency from nominal uncalibrated FK; not independent physical accuracy"}


def load_session(path):
    path = Path(path).expanduser().resolve()
    manifest = json.loads((path / "manifest.json").read_text())
    if manifest.get("schema_version") != 1 or manifest.get("camera_link") != "link4":
        raise ValueError("session schema or confirmed link4 camera mount differs")
    if manifest.get("physical_joint_calibration") is not False:
        raise ValueError("session must declare nominal, uncalibrated joint positions")
    if sha256((path / "expanded_urdf.urdf").read_bytes()).hexdigest() != manifest.get("urdf_sha256"):
        raise ValueError("frozen expanded URDF checksum mismatch")
    if sha256((path / "servo_configuration.yaml").read_bytes()).hexdigest() != manifest.get("servo_configuration_sha256"):
        raise ValueError("frozen servo configuration checksum mismatch")
    samples = []
    for file in sorted((path / "samples").glob("*/sample.json")):
        row = json.loads(file.read_text())
        sample_id = file.parent.name
        if row.get("sample_id") != sample_id or row.get("quality", {}).get("accepted") is not True:
            raise ValueError(f"invalid sample identity or quality: {file}")
        if row.get("camera_link") != manifest["camera_link"] or row.get("base_frame") != manifest["base_frame"]:
            raise ValueError(f"sample frame differs from manifest: {file}")
        if row.get("camera_optical_frame_id") != manifest.get("camera_optical_frame_id"):
            raise ValueError(f"sample optical frame differs from manifest: {file}")
        if row.get("conversion", {}).get("configuration_sha256") != manifest["servo_configuration_sha256"]:
            raise ValueError(f"sample nominal conversion config differs from manifest: {file}")
        if row.get("physical_joint_calibration") is not False:
            raise ValueError(f"sample falsely claims physical joint calibration: {file}")
        if len(row.get("raw_pulses", [])) != 6 or len(row.get("nominal_joint_rad", [])) != 6:
            raise ValueError(f"sample lacks six raw pulses and nominal angles: {file}")
        if row.get("reprojection_rms_px", float("inf")) > manifest["quality"]["max_reprojection_px"]:
            raise ValueError(f"sample exceeds reprojection limit: {file}")
        if row.get("image_feedback_receive_skew_ns", float("inf")) > 100_000_000:
            raise ValueError(f"sample exceeds image/feedback receive skew limit: {file}")
        image = file.parent / row["rgb_png"]
        if sha256(image.read_bytes()).hexdigest() != row["rgb_sha256"]:
            raise ValueError(f"RGB checksum mismatch: {file}")
        samples.append({"sample_id": sample_id, "T_base_hand": row["T_base_hand"],
                        "T_camera_target": row["T_camera_target"]})
    return manifest, samples


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--seed", type=int, default=17)
    parser.add_argument("--minimum-samples", type=int, default=12)
    args = parser.parse_args(argv)
    manifest, pairs = load_session(args.session)
    result = solve_pairs(pairs, seed=args.seed, minimum_samples=args.minimum_samples)
    result.update(schema_version=1, session=str(args.session.resolve()),
                  base_frame=manifest["base_frame"], hand_frame=manifest["camera_link"],
                  camera_frame=manifest.get("camera_optical_frame_id"),
                  target_frame="checkerboard_first_internal_corner",
                  board=manifest["board"], urdf_sha256=manifest["urdf_sha256"],
                  solved_utc=datetime.now(timezone.utc).isoformat())
    selected = result["methods"][result["selected_method"]]
    calibration = {"schema_version": 1, "status": result["status"],
                   "frame_definition": "T_link4_camera maps camera optical coordinates into link4",
                   "parent_frame": manifest["camera_link"],
                   "child_frame": manifest.get("camera_optical_frame_id"),
                   "T_parent_child": selected["T_hand_camera"],
                   "translation_m": selected["translation_m"],
                   "quaternion_xyzw": selected["quaternion_xyzw"],
                   "method": result["selected_method"],
                   "validation": selected["validation"],
                   "physical_joint_calibration": False,
                   "robot_execution_authorized": False}
    output = args.output or args.session.resolve() / "results" / datetime.now(timezone.utc).strftime("solve_%Y%m%dT%H%M%SZ")
    output.mkdir(parents=True, exist_ok=False)
    (output / "report.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    (output / "calibration.json").write_text(json.dumps(calibration, indent=2, allow_nan=False) + "\n")
    (output / "calibration.yaml").write_text(yaml.safe_dump(calibration, sort_keys=False))
    print(json.dumps({"output": str(output), "selected_method": result["selected_method"],
                      "validation": selected["validation"], "sample_count": len(pairs)}))


if __name__ == "__main__":
    main()
