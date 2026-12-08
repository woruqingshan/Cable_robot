"""Reproduce R2 source-action evidence; optionally run actual PyKDL robot IK offline.

No ROS node/controller or execution action is created. Missing PyKDL/URDF is
reported as NOT_RUN, never silently replaced with an invented JetRover model.
"""

import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from workspace_analysis.retargeting.source_action import (
    CHECKPOINT_SHA, STATS_SHA, OPENPI_REVISION, interpret_chunk, interpret_step)


def metrics(rows):
    native = np.asarray(rows, dtype=float)
    if native.shape != (10, 7) or not np.isfinite(native).all():
        raise ValueError("expected ten finite seven-channel native actions")
    began = perf_counter()
    steps = [interpret_step(row, i) for i, row in enumerate(native)]
    translation = np.asarray([s.translation_source_base_m for s in steps])
    rotation = np.asarray([s.axis_angle_source_base_rad for s in steps])
    return {"native_min": native.min(axis=0).tolist(), "native_max": native.max(axis=0).tolist(),
            "arm_components_clipped": int(np.count_nonzero(np.abs(native[:, :6]) > 1)),
            "translation_norm_m": np.linalg.norm(translation, axis=1).tolist(),
            "axis_angle_norm_rad": np.linalg.norm(rotation, axis=1).tolist(),
            "gripper_intent": [s.gripper.intent for s in steps],
            "source_conversion_s": perf_counter() - began}


def _load_matrix(path):
    matrix = np.asarray(json.loads(Path(path).read_text()), dtype=float)
    if matrix.shape != (4, 4):
        raise ValueError("expected 4x4 transform JSON")
    return matrix


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--r16", type=Path, required=True)
    p.add_argument("--r17", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--model-config", type=Path, help="actual JetRover model YAML; requires ROS/PyKDL CPU environment")
    p.add_argument("--q0", type=Path, help="JSON list of five starting joint radians")
    p.add_argument("--source-pose", type=Path, help="JSON 4x4 synthetic source initial pose")
    p.add_argument("--frame-map", type=Path, help="JSON 4x4 uncalibrated target-base <- source-base mapping")
    p.add_argument("--ee-tcp", type=Path, help="JSON 4x4 JetRover EE-to-TCP transform")
    args = p.parse_args()
    r16, r17 = json.loads(args.r16.read_text()), json.loads(args.r17.read_text())
    if (r16["source_revision"] != OPENPI_REVISION or
            r16["checkpoint"]["params_metadata_sha256"] != CHECKPOINT_SHA or
            r16["checkpoint"]["norm_stats_sha256"] != STATS_SHA):
        raise ValueError("R1.6 source identity mismatch")
    output = {"offline_only": True, "research_only": True, "hardware_validated": False,
              "r16_full_run_sha256": r16["source_full_run_sha256"],
              "r17_full_run_sha256": r17["source_sha256"],
              "r16": {"baseline": metrics(r16["baseline_action"]["values"])},
              "r17": {}, "jetrover_urdf_ik": "NOT_RUN", "reason": "PyKDL and vendor URDF unavailable in audited AutoDL environment"}
    for name, item in r17["runs"].items():
        chunk = interpret_chunk(item["action"])
        output["r17"][name] = {"action_id": chunk.action_id,
                                "camera_mode": item["action"]["research_metadata"]["camera"]["camera_mode"],
                                "metrics": metrics(chunk.raw_actions)}
    if args.model_config:
        if not all((args.q0, args.source_pose, args.frame_map, args.ee_tcp)):
            p.error("real model IK requires --q0 --source-pose --frame-map --ee-tcp")
        from workspace_analysis.robot.model import load_model
        from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
        from workspace_analysis.retargeting.pipeline import retarget_offline
        model = load_model(args.model_config)
        ik = ReferencePoseIK(model, T_ee_tcp=_load_matrix(args.ee_tcp))
        q0 = json.loads(args.q0.read_text())
        source_pose, frame_map = _load_matrix(args.source_pose), _load_matrix(args.frame_map)
        output["jetrover_urdf_ik"] = {}
        for name, item in r17["runs"].items():
            output["jetrover_urdf_ik"][name] = {
                mode: retarget_offline(item["action"], ik, q0, source_pose, frame_map, mode=mode)
                for mode in ("source_faithful", "tool_local")}
        output["model_metadata"] = model.metadata()
        output["reason"] = "offline synthetic_uncalibrated frame mapping; no robot execution"
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2) + "\n")
    print(args.output)


if __name__ == "__main__":
    main()
