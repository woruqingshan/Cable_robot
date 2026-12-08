"""Offline JetRover vendor-URDF FK/IK and R1.7 action probe; never controls hardware."""

import argparse
from dataclasses import asdict
from hashlib import sha256
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import yaml

from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.retargeting.reference_ik import IKConfig, ReferencePoseIK
from workspace_analysis.retargeting.pipeline import retarget_offline


IDS = (1, 2, 3, 4, 5, 10)
NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "r_joint")


def nominal_q(snapshot, vendor_config):
    if (snapshot.get("valid") is not True or snapshot.get("source_type") != "vendor_sdk_get_state_service"
            or snapshot.get("servo_ids") != list(IDS) or snapshot.get("physical_calibrated") is not False
            or set(snapshot.get("pulses", {})) != {str(i) for i in IDS}):
        raise ValueError("INCOMPLETE_OR_UNTRUSTED_VENDOR_SERVICE_SNAPSHOT")
    raw = vendor_config.read_bytes()
    config = yaml.safe_load(raw)["/**"]["ros__parameters"]
    scale = math.radians(240) / 1000
    q = []
    for name, servo_id in zip(NAMES, IDS):
        row = config[name]
        pulse = snapshot["pulses"][str(servo_id)]
        if row["id"] != servo_id or type(pulse) is not int or not 0 <= pulse <= 1000:
            raise ValueError("SERVO_CONFIG_OR_PULSE_MISMATCH")
        if not min(row["min"], row["max"]) <= pulse <= max(row["min"], row["max"]):
            raise ValueError("PULSE_OUTSIDE_VENDOR_CONFIG")
        delta = row["init"] - pulse if row["min"] > row["max"] else pulse - row["init"]
        q.append(delta * scale)
    return q, sha256(raw).hexdigest()


def run(model_config, vendor_config, snapshot_path, r17_path, *, max_nfev):
    snapshot = json.loads(snapshot_path.read_text())
    q_all, config_sha = nominal_q(snapshot, vendor_config)
    model = load_model(model_config)
    q0 = model.validate_q(q_all[:5])
    fk = ForwardKinematics(model)
    T0 = fk(q0)
    ik = ReferencePoseIK(model, fk=fk, T_ee_tcp=np.eye(4),
                         config=IKConfig(max_nfev=max_nfev))
    margin = lambda q: np.minimum(np.asarray(q) - model.limits[:, 0], model.limits[:, 1] - np.asarray(q)).tolist()
    cases = {}
    def solve(label, target, previous, mode="weighted_orientation"):
        candidate = ik.solve(target, previous, mode=mode)
        cases[label] = {**asdict(candidate), "joint_margin_rad": margin(candidate.q_rad)}
        return candidate
    solve("zero", T0, q0)
    reachable_q = q0.copy()
    reachable_q[0] += .02 if q0[0] + .02 < model.limits[0, 1] else -.02
    known = fk(reachable_q)
    near = solve("known_fk_reachable", known, q0)
    if near.accepted:
        solve("warm_start_same_goal", known, near.q_rad)
    translated = T0.copy(); translated[:3, 3] += [.005, 0, 0]
    solve("small_translation", translated, q0, "position_only")
    rotated = T0.copy(); rotated[:3, :3] = Rotation.from_rotvec([.03, .02, .01]).as_matrix() @ T0[:3, :3]
    solve("small_rotation", rotated, q0)
    incompatible = T0.copy()
    incompatible[:3, :3] = Rotation.from_rotvec([.9, .7, .4]).as_matrix() @ T0[:3, :3]
    solve("demanding_orientation", incompatible, q0)
    far = T0.copy(); far[:3, 3] += [1., 0, 0]
    solve("out_of_workspace_position", far, q0)
    limit_rejection = None
    try:
        beyond = q0.copy(); beyond[0] = model.limits[0, 1] + .001
        model.validate_q(beyond)
    except ValueError as exc:
        limit_rejection = str(exc)
    if limit_rejection is None:
        raise AssertionError("URDF joint limit did not reject out-of-bounds q")
    runs = json.loads(r17_path.read_text())["runs"]
    pipeline = {}
    for run_name, row in runs.items():
        pipeline[run_name] = {}
        for mode in ("source_faithful", "tool_local"):
            pipeline[run_name][mode] = retarget_offline(
                row["action"], ik, q0, T0, np.eye(4), mode=mode)
    return {"scope": "offline_only/research_only", "hardware_validated": False,
            "physical_motion_not_run": True, "calibration_status": "synthetic_uncalibrated",
            "source_pose_assumption": "source_T0_equals_uncalibrated_JetRover_EE_pose",
            "frame_map_assumption": "identity_unmeasured", "tcp_assumption": "EE_equals_TCP_unmeasured",
            "snapshot_sha256": sha256(snapshot_path.read_bytes()).hexdigest(),
            "snapshot": snapshot, "vendor_config_sha256": config_sha,
            "model_metadata": model.metadata(), "q0_nominal_rad": q0.tolist(),
            "gripper_nominal_rad_not_tcp": q_all[5],
            "q0_joint_margin_rad": margin(q0), "T_base_ee_q0": T0.tolist(),
            "ik_cases": cases, "limit_rejection": limit_rejection,
            "r17_source_sha256": json.loads(r17_path.read_text())["source_sha256"],
            "r17_pipeline": pipeline}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model-config", type=Path, required=True)
    p.add_argument("--vendor-config", type=Path, required=True)
    p.add_argument("--snapshot", type=Path, required=True)
    p.add_argument("--r17", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--max-nfev", type=int, default=120)
    args = p.parse_args()
    if not 1 <= args.max_nfev <= 1000:
        p.error("max-nfev must be 1..1000")
    result = run(args.model_config, args.vendor_config, args.snapshot, args.r17,
                 max_nfev=args.max_nfev)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({"model_sha256": result["model_metadata"]["expanded_urdf_sha256"],
                      "q0_nominal_rad": result["q0_nominal_rad"],
                      "cases": {key: {"accepted": value["accepted"],
                                      "position_residual_m": value["position_residual_m"],
                                      "orientation_residual_rad": value["orientation_residual_rad"],
                                      "failure_reason": value["failure_reason"]}
                                for key, value in result["ik_cases"].items()},
                      "chunks": {name: {mode: {"completed_steps": item["completed_steps"],
                                                "first_failure_index": item["first_failure_index"]}
                                        for mode, item in modes.items()}
                                 for name, modes in result["r17_pipeline"].items()}}))


if __name__ == "__main__":
    main()
