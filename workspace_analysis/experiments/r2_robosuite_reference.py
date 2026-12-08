"""Numerically compare R2-A with unmodified robosuite v1.4.1 functions.

Pass a directory of official source files downloaded separately from the
v1.4.1 tag. AST selects the original functions without importing MuJoCo or
copying the controller into this repository. Pinned file hashes guard identity.
"""

import argparse
import ast
from hashlib import sha256
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from workspace_analysis.retargeting.source_action import interpret_step, source_goal


HASHES = {
    "base_controller.py": "6dc278b614e78d8c3e7656b430c59cc600c42fcd1db0f4293bea1bf4925541dd",
    "control_utils.py": "c599f39eaae07b581155ec42c498cb3888cd3e50f72062bd1d2ff13b69e164b5",
    "transform_utils.py": "f2580092ef324104d3757a5c4b9ddec7d69601a86e1f7725a167ea36aa76fc7b",
    "panda_gripper.py": "1c395d5ab96d097aa95e4542981901a6d54609d27fb72217788a7e63167052f5",
    "osc_pose.json": "f734733e8a3a14acdaf9e6c482a7edaa0e89885eec8e4a66a1c4c031de9f3f7f",
}


def original_function(path, function, namespace, owner=None):
    tree = ast.parse(path.read_text())
    nodes = tree.body
    if owner:
        nodes = next(n.body for n in nodes if isinstance(n, ast.ClassDef) and n.name == owner)
    node = next(n for n in nodes if isinstance(n, ast.FunctionDef) and n.name == function)
    node.decorator_list = []
    exec(compile(ast.Module(body=[node], type_ignores=[]), str(path), "exec"), namespace)
    return namespace[function]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference-dir", type=Path, required=True)
    parser.add_argument("--r17", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    root = args.reference_dir
    for name, expected in HASHES.items():
        if sha256((root / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"robosuite v1.4.1 source mismatch: {name}")
    config = json.loads((root / "osc_pose.json").read_text())
    if config["type"] != "OSC_POSE" or config["control_delta"] is not True:
        raise ValueError("unsupported reference controller")
    transforms = {"np": np, "math": math, "EPS": np.finfo(float).eps * 4}
    for name in ("axisangle2quat", "quat2mat"):
        original_function(root / "transform_utils.py", name, transforms)
    source_utils = {"np": np, "trans": SimpleNamespace(**transforms)}
    ref_position = original_function(root / "control_utils.py", "set_goal_position", source_utils)
    ref_orientation = original_function(root / "control_utils.py", "set_goal_orientation", source_utils)
    ref_scale = original_function(root / "base_controller.py", "scale_action", {"np": np}, "Controller")
    ref_gripper = original_function(root / "panda_gripper.py", "format_action", {"np": np}, "PandaGripper")
    controller = SimpleNamespace(input_min=np.full(6, config["input_min"]),
                                 input_max=np.full(6, config["input_max"]),
                                 output_min=np.asarray(config["output_min"]),
                                 output_max=np.asarray(config["output_max"]),
                                 action_scale=None, action_output_transform=None,
                                 action_input_transform=None)
    runs = json.loads(args.r17.read_text())["runs"]
    rows = [[0]*7, [2, -.5, .4, 0, .5, -2, -1]]
    rows += [row for run in runs.values() for row in run["action"]["values"]]
    max_scale = max_position = max_orientation = 0.0
    for i, row in enumerate(rows):
        ours = interpret_step(row, i)
        official_scaled = ref_scale(controller, np.asarray(row[:6], dtype=float))
        ours_scaled = np.asarray(ours.translation_source_base_m + ours.axis_angle_source_base_rad)
        max_scale = max(max_scale, float(np.max(np.abs(ours_scaled - official_scaled))))
        current = np.eye(4)
        current[:3, 3] = [.13, -.09, .25]
        current[:3, :3] = Rotation.from_euler("xyz", [.3, -.4, .2]).as_matrix()
        ours_goal = source_goal(current, ours)
        position = ref_position(official_scaled[:3], current[:3, 3])
        orientation = ref_orientation(official_scaled[3:], current[:3, :3])
        max_position = max(max_position, float(np.max(np.abs(ours_goal[:3, 3] - position))))
        max_orientation = max(max_orientation, float(np.max(np.abs(ours_goal[:3, :3] - orientation))))
        gripper = SimpleNamespace(dof=1, speed=.01, current_action=np.array([0., 0.]))
        ref_gripper(gripper, np.array([row[6]], dtype=float))
        if (row[6] > 0 and not gripper.current_action[0] < 0
                or row[6] < 0 and not gripper.current_action[0] > 0):
            raise AssertionError("gripper sign mismatch")
    if max_scale > 1e-12 or max_position > 1e-12 or max_orientation > 1e-6:
        raise AssertionError("R2-A differs from pinned robosuite functions")
    result = {"reference": "robosuite_v1.4.1", "source_sha256": HASHES,
              "rows_checked": len(rows), "max_abs_scale_difference": max_scale,
              "max_abs_position_difference_m": max_position,
              "max_abs_rotation_matrix_difference": max_orientation,
              "gripper_sign_checked": True, "status": "SOFTWARE_PASS"}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()
