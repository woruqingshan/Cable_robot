"""Offline R2-E diagnostics for the frozen 41-request R1.7-Live run.

Reads camera observations only to check identity and nominal q. No image or
hardware payload is copied into the output. Never publishes robot commands.
"""

import argparse
from collections import Counter
from dataclasses import asdict
from hashlib import sha256
import csv
import json
from pathlib import Path
from time import perf_counter

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import IKConfig, ReferencePoseIK
from workspace_analysis.retargeting.pipeline import retarget_offline, target_goal
from workspace_analysis.retargeting.source_action import interpret_chunk, source_goal


MODES = ("source_faithful", "tool_local")
EXPECTED_URDF_SHA = "47f65164e846490d5ca99ee4e3c6d88ff0902f9b976f73ac6978b99c10248851"
BASELINE_CONFIG = IKConfig(position_tolerance_m=.005, orientation_tolerance_rad=.10,
                           position_weight=1.0, orientation_weight=.02,
                           continuity_weight=.001, max_nfev=150)


def file_sha(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def margins(model, q):
    q = np.asarray(q, dtype=float)
    return np.minimum(q - model.limits[:, 0], model.limits[:, 1] - q).tolist()


def load_cases(run):
    """Validate one-to-one original observation, response and shadow linkage."""
    run = Path(run)
    obs = sorted(run.glob("observation_*.json"))
    shadows = sorted(run.glob("shadow_*.json"))
    responses_path = run / "inference_responses.jsonl"
    if len(obs) != 41 or len(shadows) != 41 or not responses_path.is_file():
        raise ValueError("R2E requires exactly 41 original observations and shadows")
    responses = [json.loads(line) for line in responses_path.read_text().splitlines() if line]
    if len(responses) != 41:
        raise ValueError("R2E requires exactly 41 original responses")
    cases = []
    manifest = {"inference_responses.jsonl": file_sha(responses_path)}
    seen = set()
    for index, (op, sp, action) in enumerate(zip(obs, shadows, responses)):
        if op.name != f"observation_{index:06d}.json" or sp.name != f"shadow_{index:06d}.json":
            raise ValueError("nonsequential original file names")
        observation, shadow = json.loads(op.read_text()), json.loads(sp.read_text())
        rid = observation.get("request_id")
        if (not rid or rid in seen or action.get("request_id") != rid or shadow.get("request_id") != rid
                or any(row.get("observation_seq") != index for row in (observation, action, shadow))):
            raise ValueError(f"request or sequence mismatch at index {index}")
        seen.add(rid)
        if shadow.get("feedback_sequence") != observation["feedback_report"]["sequence"]:
            raise ValueError(f"feedback sequence mismatch at index {index}")
        if not np.allclose(observation["joints"]["positions"], shadow["q0_nominal_rad"], atol=1e-10):
            raise ValueError(f"nominal q0 mismatch at index {index}")
        if observation["conversion_evidence"].get("raw_pulses") is None:
            raise ValueError(f"missing real Pulse at index {index}")
        # The transport logger adds RTT and encoding measurements outside the
        # PolicyActionChunk schema. Validate only the embedded protocol fields.
        policy_action = {k: v for k, v in action.items() if k not in ("round_trip_s", "encoding_s")}
        chunk = interpret_chunk(policy_action)  # strict checkpoint, processor and action provenance
        if set(shadow.get("results", {})) != set(MODES):
            raise ValueError(f"missing shadow mode at index {index}")
        for mode in MODES:
            original = shadow["results"][mode]
            if (original.get("action_id") != chunk.action_id or
                    not np.allclose(original.get("native_action"), chunk.raw_actions, atol=1e-12)):
                raise ValueError(f"shadow action mismatch at index {index}, {mode}")
        manifest[op.name], manifest[sp.name] = file_sha(op), file_sha(sp)
        cases.append((observation, policy_action, shadow))
    return cases, manifest


def step_metrics(step, model):
    ik = step["ik"]
    target = np.asarray(step["target_goal_T"])
    achieved = np.asarray(ik["fk_T_base_tcp"])
    xyz = achieved[:3, 3] - target[:3, 3]
    return {"index": step["index"], "accepted": ik["accepted"],
            "failure_reason": ik["failure_reason"], "position_residual_xyz_m": xyz.tolist(),
            "position_residual_m": ik["position_residual_m"],
            "orientation_residual_rad": ik["orientation_residual_rad"],
            "target_T_base_tcp": target.tolist(), "achieved_T_base_tcp": achieved.tolist(),
            "target_position_m": target[:3, 3].tolist(),
            "achieved_position_m": achieved[:3, 3].tolist(),
            "nfev": ik["nfev"], "solver_status": "CONVERGED_OR_TERMINATED_WITHIN_BUDGET" if
            "OPTIMIZER_DID_NOT_CONVERGE" not in (ik["failure_reason"] or "") else "NOT_CONVERGED",
            "joint_margin_rad": margins(model, ik["q_rad"]),
            "q_candidate_rad": ik["q_rad"], "workspace": ik["workspace"],
            "collision": ik["collision"]}


def replay_baseline(cases, model):
    ik = ReferencePoseIK(model, config=BASELINE_CONFIG)
    rows = []
    for index, (obs, action, shadow) in enumerate(cases):
        q0 = model.validate_q(obs["joints"]["positions"])
        initial = ik.tcp(q0)
        row = {"observation_seq": index, "request_id": obs["request_id"],
               "action_id": action["action_id"], "feedback_sequence": shadow["feedback_sequence"],
               "q0_nominal_rad": q0.tolist(), "q0_margin_rad": margins(model, q0),
               "q0_tcp_position_m": initial[:3, 3].tolist(),
               "q0_tcp_orientation_xyzw": Rotation.from_matrix(initial[:3, :3]).as_quat().tolist(),
               "raw_pulses": obs["conversion_evidence"]["raw_pulses"], "modes": {}}
        for mode in MODES:
            result = retarget_offline(action, ik, q0, initial, np.eye(4), mode=mode)
            original = shadow["results"][mode]
            if (result["completed_steps"] != original["completed_steps"] or
                    result["first_failure_index"] != original["first_failure_index"] or
                    [s["ik"]["failure_reason"] for s in result["steps"]] !=
                    [s["ik"]["failure_reason"] for s in original["steps"]]):
                raise RuntimeError(f"BASELINE_MISMATCH request {index} mode {mode}")
            row["modes"][mode] = {"completed_steps": result["completed_steps"],
                                  "first_failure_index": result["first_failure_index"],
                                  "elapsed_s": result["conversion_elapsed_s"],
                                  "steps": [step_metrics(s, model) for s in result["steps"]]}
        rows.append(row)
    for mode in MODES:
        distribution = Counter(r["modes"][mode]["first_failure_index"] for r in rows)
        if distribution != {None: 6, 0: 32, 5: 2, 7: 1}:
            raise RuntimeError(f"BASELINE_DISTRIBUTION_MISMATCH {mode}: {distribution}")
    return rows


def _first_goal(shadow):
    return np.asarray(shadow["results"]["source_faithful"]["steps"][0]["target_goal_T"], dtype=float)


def _seeded_solve(ik, target, anchor, seed, config):
    """Diagnostic: vary x0 while holding the continuity anchor fixed.

    ReferencePoseIK.solve normally uses q_previous for both quantities. This
    isolated replay separates numerical initialization from the objective.
    """
    started = perf_counter()
    bounds = ik.limits
    x0 = np.clip(seed, bounds[:, 0] + 1e-10, bounds[:, 1] - 1e-10)
    def residual(q):
        pose = ik.tcp(q)
        p = np.sqrt(config.position_weight) * (pose[:3, 3] - target[:3, 3])
        r = Rotation.from_matrix(target[:3, :3] @ pose[:3, :3].T).as_rotvec()
        return np.r_[p, np.sqrt(config.orientation_weight) * r,
                     np.sqrt(config.continuity_weight) * (q - anchor)]
    result = least_squares(residual, x0, bounds=(bounds[:, 0], bounds[:, 1]),
                           method="trf", max_nfev=config.max_nfev)
    achieved = ik.tcp(result.x)
    p_err = float(np.linalg.norm(achieved[:3, 3] - target[:3, 3]))
    r_err = float(Rotation.from_matrix(target[:3, :3] @ achieved[:3, :3].T).magnitude())
    return {"accepted": bool(result.success and p_err <= config.position_tolerance_m and
                             r_err <= config.orientation_tolerance_rad),
            "position_residual_m": p_err, "orientation_residual_rad": r_err,
            "optimizer_success": bool(result.success), "status_code": int(result.status),
            "message": result.message, "nfev": int(result.nfev),
            "q_rad": result.x.tolist(), "joint_margin_rad": margins(ik.model, result.x),
            "elapsed_s": perf_counter() - started}


def _replay_mode(action, ik, q0, source0, mapping_mode, ik_mode):
    """Diagnostic sequential expansion using production goals and alternate IK mode."""
    source = np.asarray(source0).copy()
    previous_orientation = source[:3, :3].copy()
    q = ik.model.validate_q(q0)
    records = []
    for delta in interpret_chunk(action).deltas:
        src_next = source_goal(source, delta, previous_goal_orientation=previous_orientation)
        goal = target_goal(source, src_next, ik.tcp(q), mode=mapping_mode,
                           T_target_base_source_base=np.eye(4))
        candidate = ik.solve(goal, q, mode=ik_mode)
        records.append({"index": delta.index, "accepted": candidate.accepted,
                        "position_residual_m": candidate.position_residual_m,
                        "orientation_residual_rad": candidate.orientation_residual_rad,
                        "joint_step_rad": candidate.joint_step_rad,
                        "nfev": candidate.nfev, "elapsed_s": candidate.elapsed_s,
                        "failure_reason": candidate.failure_reason})
        if not candidate.accepted:
            break
        q = np.asarray(candidate.q_rad)
        source, previous_orientation = src_next, src_next[:3, :3].copy()
    return {"completed_steps": 10 if len(records) == 10 and records[-1]["accepted"] else len(records)-1,
            "first_failure_index": None if len(records) == 10 and records[-1]["accepted"] else len(records)-1,
            "steps": records}


def run_diagnostics(cases, rows, model, seed):
    ik = ReferencePoseIK(model, config=BASELINE_CONFIG)
    rng = np.random.default_rng(seed)
    q_all = np.asarray([row["q0_nominal_rad"] for row in rows])
    center = model.limits.mean(axis=1)
    e1, e2_seed, e2_state, e3, e4 = [], [], [], [], []
    for index, ((obs, action, shadow), baseline) in enumerate(zip(cases, rows)):
        q0 = np.asarray(baseline["q0_nominal_rad"])
        goal = _first_goal(shadow)
        first = baseline["modes"]["source_faithful"]["steps"][0]
        delta = interpret_chunk(action).deltas[0]
        e1.append({"observation_seq": index, "request_id": obs["request_id"],
                   "raw_action": list(delta.raw_action),
                   "translation_xyz_m": list(delta.translation_source_base_m),
                   "translation_norm_m": float(np.linalg.norm(delta.translation_source_base_m)),
                   "rotation_norm_rad": float(np.linalg.norm(delta.axis_angle_source_base_rad)),
                   "gripper_intent": delta.gripper.intent,
                   "target_displacement_m": float(np.linalg.norm(goal[:3, 3]-ik.tcp(q0)[:3, 3])),
                   **first, "q0_margin_rad": baseline["q0_margin_rad"]})
        # A: fixed original target and continuity anchor; only numerical x0 varies.
        seeds = {"original": q0, "joint3_inward_0p20": q0.copy(),
                 "halfway_to_limit_center": (q0 + center)/2,
                 "bounded_random_0p15": np.clip(q0 + rng.uniform(-.15, .15, 5),
                                                 model.limits[:, 0], model.limits[:, 1])}
        direction = 1 if q0[2] > center[2] else -1
        seeds["joint3_inward_0p20"][2] = np.clip(q0[2]-direction*.20,
                                                   model.limits[2, 0], model.limits[2, 1])
        for label, alternate in seeds.items():
            model.validate_q(alternate)
            e2_seed.append({"observation_seq": index, "seed_label": label,
                            "seed_q_rad": alternate.tolist(),
                            "target_fixed": True, "continuity_anchor_original_q0": True,
                            **_seeded_solve(ik, goal, q0, alternate, BASELINE_CONFIG)})
        # B: state is counterfactual; source goal is reconstructed from its FK.
        for label in ("joint3_inward_0p20", "halfway_to_limit_center", "bounded_random_0p15"):
            alternate = seeds[label]
            for mode in MODES:
                result = retarget_offline(action, ik, alternate, ik.tcp(alternate), np.eye(4), mode=mode)
                e2_state.append({"observation_seq": index, "state_label": label, "mode": mode,
                                 "q0_rad": alternate.tolist(), "q0_margin_rad": margins(model, alternate),
                                 "completed_steps": result["completed_steps"],
                                 "first_failure_index": result["first_failure_index"],
                                 "first_position_residual_m": result["steps"][0]["ik"]["position_residual_m"],
                                 "first_orientation_residual_rad": result["steps"][0]["ik"]["orientation_residual_rad"],
                                 "elapsed_s": result["conversion_elapsed_s"]})
        # Position-only changes the objective and acceptance semantics.
        for mode in MODES:
            diag = _replay_mode(action, ik, q0, ik.tcp(q0), mode, "position_only")
            e3.append({"observation_seq": index, "mode": mode, "ik_mode": "position_only",
                       **diag})
    # Objective and budget ablations on all first-step cases, fixed 5 mm acceptance.
    objective = []
    for index, (_, _, shadow) in enumerate(cases):
        goal = _first_goal(shadow)
        q0 = q_all[index]
        for label, orientation_weight, continuity_weight, budget in (
                ("baseline", .02, .001, 150), ("orientation_low", .005, .001, 150),
                ("orientation_high", .10, .001, 150), ("continuity_zero", .02, 0., 150),
                ("budget_30", .02, .001, 30), ("budget_300", .02, .001, 300)):
            cfg = IKConfig(position_tolerance_m=.005, orientation_tolerance_rad=.10,
                           position_weight=1., orientation_weight=orientation_weight,
                           continuity_weight=continuity_weight, max_nfev=budget)
            outcome = _seeded_solve(ik, goal, q0, q0, cfg)
            if label == "baseline":
                if abs(outcome["position_residual_m"] - e1[index]["position_residual_m"]) > 1e-8:
                    raise AssertionError("diagnostic solver differs from frozen first-step result")
                e1[index]["solver_status_code"] = outcome["status_code"]
                e1[index]["solver_message"] = outcome["message"]
                e1[index]["optimizer_success"] = outcome["optimizer_success"]
            objective.append({"observation_seq": index, "setting": label,
                              "orientation_weight": orientation_weight,
                              "continuity_weight": continuity_weight,
                              "max_nfev": budget, **outcome})
    # Threshold sweep only reclassifies the fixed baseline candidate; no re-solving.
    thresholds = []
    for p_tol in (.003, .005, .01, .02):
        for r_tol in (.05, .10, .20):
            count = sum(x["position_residual_m"] <= p_tol and
                        x["orientation_residual_rad"] <= r_tol and x["solver_status"] != "NOT_CONVERGED"
                        for x in e1)
            thresholds.append({"position_tolerance_m": p_tol, "orientation_tolerance_rad": r_tol,
                               "first_step_reclassified_accepted": count})
    # Coordinate experiments use the real vendor FK, but all frame inputs are synthetic.
    q0 = q_all[0]
    source0 = ik.tcp(q0)
    delta = interpret_chunk(cases[0][1]).deltas[0]
    ninety = Rotation.from_euler("z", 90, degrees=True).as_matrix()
    offset = Rotation.from_euler("x", 45, degrees=True).as_matrix()
    for label, source_rotation, mapping_rotation, tool_rotation in (
            ("baseline_equivalent", np.eye(3), np.eye(3), np.eye(3)),
            ("source_rotated_90deg", ninety, np.eye(3), np.eye(3)),
            ("base_map_rotated_90deg", np.eye(3), ninety, np.eye(3)),
            ("tcp_rotated_45deg", np.eye(3), np.eye(3), offset)):
        tool = np.eye(4); tool[:3, :3] = tool_rotation
        alternate_ik = ReferencePoseIK(model, T_ee_tcp=tool, config=BASELINE_CONFIG)
        src = source0.copy(); src[:3, :3] = source0[:3, :3] @ source_rotation
        dst = alternate_ik.tcp(q0)
        mapping = np.eye(4); mapping[:3, :3] = mapping_rotation
        nxt = source_goal(src, delta, previous_goal_orientation=src[:3, :3])
        goals = {mode: target_goal(src, nxt, dst, mode=mode,
                                  T_target_base_source_base=mapping) for mode in MODES}
        solutions = {mode: alternate_ik.solve(goals[mode], q0) for mode in MODES}
        separation_m = float(np.linalg.norm(goals[MODES[0]][:3, 3]-goals[MODES[1]][:3, 3]))
        separation_rad = float(Rotation.from_matrix(
            goals[MODES[0]][:3, :3] @ goals[MODES[1]][:3, :3].T).magnitude())
        e4.append({"scenario": label, "synthetic_frame_assumption": True,
                   "source_rotation": source_rotation.tolist(), "mapping_rotation": mapping_rotation.tolist(),
                   "tool_rotation": tool_rotation.tolist(), "goal_position_separation_m": separation_m,
                   "goal_orientation_separation_rad": separation_rad,
                   "modes": {mode: {"goal_T": goals[mode].tolist(),
                                    "accepted": solutions[mode].accepted,
                                    "position_residual_m": solutions[mode].position_residual_m,
                                    "orientation_residual_rad": solutions[mode].orientation_residual_rad}
                             for mode in MODES}})
    if e4[0]["goal_position_separation_m"] > 1e-10 or e4[0]["goal_orientation_separation_rad"] > 1e-10:
        raise AssertionError("equivalent baseline frames produced different goals")
    if not any(x["goal_position_separation_m"] > 1e-6 or
               x["goal_orientation_separation_rad"] > 1e-6 for x in e4[1:]):
        raise AssertionError("nontrivial frames failed to separate mapping modes")
    return {"e1_first_step": e1, "e2_fixed_goal_seed": e2_seed,
            "e2_counterfactual_q0": e2_state, "e3_position_only": e3,
            "e3_objective_budget": objective, "e3_threshold_reclassification": thresholds,
            "e4_frame_scenarios": e4}


def summarize(rows, diagnostics):
    e1 = diagnostics["e1_first_step"]
    q = np.asarray([r["q0_nominal_rad"] for r in rows])
    margin = np.asarray([r["q0_margin_rad"] for r in rows])
    def numeric(values):
        a = np.asarray(values, dtype=float)
        return {"min": float(a.min()), "median": float(np.median(a)),
                "mean": float(a.mean()), "max": float(a.max())}
    fail = [x for x in e1 if not x["accepted"]]
    passed = [x for x in e1 if x["accepted"]]
    e2a = diagnostics["e2_fixed_goal_seed"]
    e2b = diagnostics["e2_counterfactual_q0"]
    e3 = diagnostics["e3_position_only"]
    obj = diagnostics["e3_objective_budget"]
    return {"sample_count": len(rows), "temporally_correlated_single_run": True,
            "baseline_first_step_accepted": len(passed),
            "baseline_complete_chunks": sum(r["modes"]["source_faithful"]["first_failure_index"] is None for r in rows),
            "first_step_failure_reasons": dict(Counter(x["failure_reason"] for x in fail)),
            "first_step_position_error_m": {"accepted": numeric([x["position_residual_m"] for x in passed]),
                                            "rejected": numeric([x["position_residual_m"] for x in fail])},
            "first_step_translation_norm_m": {"accepted": numeric([x["translation_norm_m"] for x in passed]),
                                              "rejected": numeric([x["translation_norm_m"] for x in fail])},
            "first_step_orientation_error_rad": {"accepted": numeric([x["orientation_residual_rad"] for x in passed]),
                                                "rejected": numeric([x["orientation_residual_rad"] for x in fail])},
            "first_step_nfev": {"accepted": numeric([x["nfev"] for x in passed]),
                                "rejected": numeric([x["nfev"] for x in fail])},
            "q0_range_rad": {str(i+1): numeric(q[:, i]) for i in range(5)},
            "q0_joint_margin_range_rad": {str(i+1): numeric(margin[:, i]) for i in range(5)},
            "q0_min_margin_rad": numeric(margin.min(axis=1)),
            "fixed_goal_seed_first_step_acceptance": {label: sum(r["accepted"] for r in e2a if r["seed_label"] == label)
                                                       for label in sorted({r["seed_label"] for r in e2a})},
            "counterfactual_q0": {label: {mode: {"first_step_accepted": sum(
                r["first_failure_index"] != 0 for r in e2b if r["state_label"] == label and r["mode"] == mode),
                "full_chunk_complete": sum(r["first_failure_index"] is None for r in e2b
                                           if r["state_label"] == label and r["mode"] == mode)}
                for mode in MODES} for label in sorted({r["state_label"] for r in e2b})},
            "position_only": {mode: {"first_step_accepted": sum(r["first_failure_index"] != 0 for r in e3 if r["mode"] == mode),
                                    "full_chunk_complete": sum(r["first_failure_index"] is None for r in e3 if r["mode"] == mode)}
                              for mode in MODES},
            "objective_budget_first_step_acceptance": {label: sum(r["accepted"] for r in obj if r["setting"] == label)
                                                       for label in sorted({r["setting"] for r in obj})},
            "objective_budget_not_converged": {label: sum(not r["optimizer_success"] for r in obj if r["setting"] == label)
                                               for label in sorted({r["setting"] for r in obj})},
            "e4_goal_separation": [{"scenario": x["scenario"], "translation_m": x["goal_position_separation_m"],
                                    "orientation_rad": x["goal_orientation_separation_rad"]}
                                   for x in diagnostics["e4_frame_scenarios"]],
            "constraints": {"workspace": "NOT_CHECKED", "collision": "NOT_CHECKED"},
            "acceptance": {"position_tolerance_m": .005, "orientation_tolerance_rad": .10}}


def write_public(public_dir, rows, diagnostics, summary, manifest_hash):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = Path(public_dir)
    out.mkdir(parents=True, exist_ok=True)
    first = diagnostics["e1_first_step"]
    public = {"scope": "offline_only/research_only", "hardware_validated": False,
              "physical_motion_not_run": True, "raw_images_in_repository": False,
              "input_manifest_sha256": manifest_hash,
              "analysis_script_sha256": file_sha(Path(__file__)), "summary": summary,
              "threshold_reclassification": diagnostics["e3_threshold_reclassification"]}
    (out / "summary.json").write_text(json.dumps(public, indent=2) + "\n")
    with (out / "per_case.csv").open("w", newline="") as handle:
        writer = csv.DictWriter(handle, lineterminator="\n", fieldnames=["observation_seq", "request_id_sha256", "completed_steps",
                  "first_failure_index", "translation_norm_m", "rotation_norm_rad", "position_residual_m",
                  "orientation_residual_rad", "nfev", "q0_min_margin_rad", "q0_joint3_margin_rad",
                  "position_only_completed_steps", "position_only_orientation_residual_rad"])
        writer.writeheader()
        pos_only = {r["observation_seq"]: r for r in diagnostics["e3_position_only"] if r["mode"] == MODES[0]}
        for x in first:
            i = x["observation_seq"]
            po = pos_only[i]
            writer.writerow({"observation_seq": i,
                             "request_id_sha256": sha256(x["request_id"].encode()).hexdigest(),
                             "completed_steps": rows[i]["modes"][MODES[0]]["completed_steps"],
                             "first_failure_index": rows[i]["modes"][MODES[0]]["first_failure_index"],
                             "translation_norm_m": x["translation_norm_m"],
                             "rotation_norm_rad": x["rotation_norm_rad"],
                             "position_residual_m": x["position_residual_m"],
                             "orientation_residual_rad": x["orientation_residual_rad"],
                             "nfev": x["nfev"], "q0_min_margin_rad": min(x["q0_margin_rad"]),
                             "q0_joint3_margin_rad": x["q0_margin_rad"][2],
                             "position_only_completed_steps": po["completed_steps"],
                             "position_only_orientation_residual_rad": po["steps"][0]["orientation_residual_rad"]})
    selected = {"typical_first_fail": next(x["observation_seq"] for x in first if not x["accepted"]),
                "largest_position_error": max(first, key=lambda x: x["position_residual_m"])["observation_seq"],
                "closest_failed_to_5mm": min((x for x in first if not x["accepted"]),
                                            key=lambda x: abs(x["position_residual_m"]-.005))["observation_seq"],
                "complete_chunk": next(i for i, row in enumerate(rows) if row["modes"][MODES[0]]["first_failure_index"] is None),
                "fail_index_5": next(i for i, row in enumerate(rows) if row["modes"][MODES[0]]["first_failure_index"] == 5),
                "fail_index_7": next(i for i, row in enumerate(rows) if row["modes"][MODES[0]]["first_failure_index"] == 7)}
    cases = {}
    for label, i in selected.items():
        step = rows[i]["modes"][MODES[0]]["steps"][0]
        cases[label] = {"observation_seq": i, "request_id_sha256": sha256(rows[i]["request_id"].encode()).hexdigest(),
                        "raw_action": first[i]["raw_action"], "q0_nominal_rad": rows[i]["q0_nominal_rad"],
                        "q0_margin_rad": rows[i]["q0_margin_rad"],
                        "solver_status_code": first[i]["solver_status_code"],
                        "solver_message": first[i]["solver_message"],
                        "first_step": step,
                        "first_failure_index": rows[i]["modes"][MODES[0]]["first_failure_index"],
                        "failure_step": rows[i]["modes"][MODES[0]]["steps"][-1] if
                        rows[i]["modes"][MODES[0]]["first_failure_index"] is not None else None}
    (out / "selected_cases.json").write_text(json.dumps(cases, indent=2) + "\n")
    idx = np.arange(41)
    accepted = np.asarray([x["accepted"] for x in first])
    p_mm = np.asarray([x["position_residual_m"]*1000 for x in first])
    d_mm = np.asarray([x["translation_norm_m"]*1000 for x in first])
    margin = np.asarray([min(x["q0_margin_rad"]) for x in first])
    def finish(fig, ax, filename, note):
        ax.grid(alpha=.25); fig.text(.01, .01, note, fontsize=8)
        fig.tight_layout(rect=(0, .05, 1, 1)); fig.savefig(out / filename, dpi=150); plt.close(fig)
    note = "N=41, one correlated real shadow run; synthetic uncalibrated frame map; first-step IK: p<=5 mm, R<=0.10 rad"
    fig, ax = plt.subplots(figsize=(8, 4)); ax.bar(idx, p_mm, color=np.where(accepted, "#2b8cbe", "#de2d26")); ax.axhline(5, color="black", ls="--"); ax.set(xlabel="Observation sequence", ylabel="First-step position residual (mm)", title="Frozen weighted IK: first-step errors"); finish(fig, ax, "01_first_step_position.svg", note)
    fig, ax = plt.subplots(figsize=(7, 4)); ax.scatter(d_mm[accepted], p_mm[accepted], label="accepted", color="#2b8cbe"); ax.scatter(d_mm[~accepted], p_mm[~accepted], label="rejected", color="#de2d26"); ax.axhline(5, color="black", ls="--"); ax.set(xlabel="Scaled source translation norm (mm)", ylabel="IK position residual (mm)", title="Action magnitude vs first-step residual"); ax.legend(); finish(fig, ax, "02_translation_vs_error.svg", note)
    fig, ax = plt.subplots(figsize=(7, 4)); ax.scatter(idx[accepted], margin[accepted], label="accepted", color="#2b8cbe"); ax.scatter(idx[~accepted], margin[~accepted], label="rejected", color="#de2d26"); ax.set(xlabel="Observation sequence", ylabel="Minimum q0 joint margin (rad)", title="Actual q0 limit margin"); ax.legend(); finish(fig, ax, "03_q0_margin.svg", note)
    po = {r["observation_seq"]: r for r in diagnostics["e3_position_only"] if r["mode"] == MODES[0]}
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    axes[0].scatter(p_mm, [po[i]["steps"][0]["position_residual_m"]*1000 for i in range(41)], color="#756bb1")
    axes[0].axhline(5,color="black",ls="--"); axes[0].axvline(5,color="black",ls=":")
    axes[0].set(xlabel="Weighted position error (mm)", ylabel="Position-only position error (mm)")
    axes[1].scatter([first[i]["orientation_residual_rad"] for i in range(41)],
                    [po[i]["steps"][0]["orientation_residual_rad"] for i in range(41)], color="#756bb1")
    axes[1].axhline(.10,color="black",ls="--"); axes[1].axvline(.10,color="black",ls=":")
    axes[1].set(xlabel="Weighted orientation error (rad)", ylabel="Position-only orientation error (rad)")
    fig.suptitle("Same first-step goals: position and orientation tradeoff")
    for axis in axes: axis.grid(alpha=.25)
    fig.text(.01,.01,note + "; position-only does not enforce orientation",fontsize=8)
    fig.tight_layout(rect=(0,.06,1,.95)); fig.savefig(out / "04_position_only_vs_weighted.svg",dpi=150); plt.close(fig)
    labels = ["actual", "joint3 inward", "halfway center", "bounded random"]
    counts = [summary["baseline_first_step_accepted"]] + [summary["counterfactual_q0"][k][MODES[0]]["first_step_accepted"] for k in ("joint3_inward_0p20", "halfway_to_limit_center", "bounded_random_0p15")]
    fig, ax = plt.subplots(figsize=(8, 4)); ax.bar(labels, counts, color="#31a354"); ax.set(ylabel="First-step accepted / 41", title="Counterfactual q0: recomputed goals"); finish(fig, ax, "05_counterfactual_q0.svg", note + "; 3 alternatives are synthetic, no physical robot move")
    fs = diagnostics["e4_frame_scenarios"]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4)); x = np.arange(len(fs))
    axes[0].bar(x, [s["goal_position_separation_m"]*1000 for s in fs],color="#3182bd")
    axes[1].bar(x, [s["goal_orientation_separation_rad"]*180/np.pi for s in fs],color="#9e9ac8")
    for axis in axes: axis.set_xticks(x,[s["scenario"] for s in fs],rotation=15); axis.grid(alpha=.25)
    axes[0].set(ylabel="Mode goal position difference (mm)")
    axes[1].set(ylabel="Mode goal orientation difference (deg)")
    fig.suptitle("Synthetic frame mapping changes the two modes")
    fig.text(.01,.01,"Real vendor URDF IK, synthetic frame assumptions; same first real native action; no physical calibration",fontsize=8)
    fig.tight_layout(rect=(0,.07,1,.95)); fig.savefig(out / "06_frame_mode_separation.svg",dpi=150); plt.close(fig)
    # Matplotlib emits trailing spaces in SVG path commands; normalize generated
    # text so the committed research figures pass git diff --check.
    for figure in out.glob("*.svg"):
        figure.write_text("\n".join(line.rstrip() for line in figure.read_text().splitlines()) + "\n")


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--run", type=Path, required=True)
    p.add_argument("--model-config", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--stage", choices=("baseline", "full"), default="full")
    p.add_argument("--seed", type=int, default=20261208)
    p.add_argument("--public-output", type=Path, help="sanitized metrics and SVGs, no images or hardware logs")
    return p.parse_args()


def main():
    args = parse_args()
    started = perf_counter()
    cases, hashes = load_cases(args.run)
    model = load_model(args.model_config)
    metadata = model.metadata()
    if metadata["expanded_urdf_sha256"] != EXPECTED_URDF_SHA:
        raise ValueError("vendor expanded URDF hash differs from frozen R2-D run")
    for _, _, shadow in cases:
        if shadow["model_metadata"]["expanded_urdf_sha256"] != EXPECTED_URDF_SHA:
            raise ValueError("shadow URDF identity mismatch")
    rows = replay_baseline(cases, model)
    output = {"scope": "offline_only/research_only", "physical_motion_not_run": True,
              "stage": args.stage, "seed": args.seed, "input_manifest": hashes,
              "model_config_sha256": file_sha(args.model_config),
              "analysis_script_sha256": file_sha(Path(__file__)),
              "expanded_urdf_sha256": EXPECTED_URDF_SHA,
              "ik_config": asdict(BASELINE_CONFIG), "request_count": len(rows),
              "baseline_distribution": {mode: {str(k): v for k, v in Counter(
                  r["modes"][mode]["first_failure_index"] for r in rows).items()}
                  for mode in MODES}, "baseline_rows": rows}
    if args.stage == "full":
        diagnostics = run_diagnostics(cases, rows, model, args.seed)
        output["diagnostics"] = diagnostics
        output["summary"] = summarize(rows, diagnostics)
        if args.public_output:
            manifest_hash = sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest()
            write_public(args.public_output, rows, diagnostics, output["summary"], manifest_hash)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, indent=2) + "\n")
    print(json.dumps({"status": "BASELINE_REPRODUCED" if args.stage == "baseline" else "R2E_DIAGNOSTICS_COMPLETE",
                      "distribution": output["baseline_distribution"],
                      "summary": output.get("summary"),
                      "elapsed_s": perf_counter() - started, "output": str(args.output)}))


if __name__ == "__main__":
    main()
