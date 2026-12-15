"""Replay recovered actions and compare at a new measured start. No control I/O."""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from r2e_failure_analysis import load_cases, MODES, BASELINE_CONFIG, margins
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.pipeline import retarget_offline
from workspace_analysis.retargeting.horizon_ik import build_fixed_references, solve_horizon
from deployment.local.phase1_adapter import ArmMap, URDF, CONFIG, NAMES

MANIFEST = "4710f5dbd39adeaa9966c699e6230cd043e3b984b94652e552a63a79ce4514e2"


def recover(run, baseline):
    cases, hashes = load_cases(run)
    if sha256(json.dumps(hashes, sort_keys=True).encode()).hexdigest() != MANIFEST:
        raise ValueError("historical inputs changed")
    d = json.loads(baseline.read_text())
    if d["input_manifest"] != hashes or d["expanded_urdf_sha256"] != URDF:
        raise ValueError("replay identity")
    selected = []
    for row in d["baseline_rows"]:
        if not all(row["modes"][m]["completed_steps"] == 10 for m in MODES):
            continue
        idx = row["observation_seq"]
        obs, action, shadow = cases[idx]
        if obs["request_id"] != row["request_id"] or obs["conversion_evidence"]["configuration_sha256"] != CONFIG:
            raise ValueError("conversion identity")
        maxdiff = 0.
        for mode in MODES:
            for step, orig in zip(row["modes"][mode]["steps"], shadow["results"][mode]["steps"], strict=True):
                for key, src in (("q_candidate_rad", orig["ik"]["q_rad"]),
                                 ("target_T_base_tcp", orig["target_goal_T"])):
                    maxdiff = max(maxdiff, float(np.max(np.abs(np.array(step[key])-src))))
        if maxdiff > 1e-8:
            raise ValueError("replay differs from shadow")
        selected.append(dict(sequence=idx, action=action, historical=row, max_replay_delta=maxdiff))
    if [r["sequence"] for r in selected] != [9, 10, 27, 29, 38, 40]:
        raise ValueError("unexpected strict set")
    return selected


def evaluate(ik, adapter, goals, qs, solved, q0):
    steps = []
    for i, (target, q, ok) in enumerate(zip(goals, qs, solved, strict=True)):
        target = np.asarray(target)
        q = np.asarray(q)
        def errors(actual):
            return [float(np.linalg.norm(target[:3,3]-actual[:3,3])),
                    float(Rotation.from_matrix(target[:3,:3] @ actual[:3,:3].T).magnitude())]
        e = errors(ik.tcp(q))
        try:
            p = adapter.encode([q], names=NAMES, units="absolute_rad", model_sha=URDF)
            eq = errors(ik.tcp(adapter.decode(p)[0]))
            pulse, reason = p[0].tolist(), None
        except ValueError as exc:
            pulse, eq, reason = None, None, str(exc)
        valid = bool(ok and e[0] <= .005 and e[1] <= .10)
        steps.append(dict(index=i, target=target.tolist(), q_rad=q.tolist(), margin_rad=margins(ik.model,q),
                          solver_success=bool(ok), error_m_rad=e, strict=valid, pulse=pulse,
                          conversion_error=reason, quantized_error_m_rad=eq,
                          strict_quantized=bool(valid and eq and eq[0] <= .005 and eq[1] <= .10)))
    def first(k):
        return next((x["index"] for x in steps if not x[k]), None)
    return dict(steps=steps, first_failure=first("strict"), first_quantized_failure=first("strict_quantized"),
                full_strict=len(steps)==10 and first("strict") is None,
                position_only_pass=len(steps)==10 and all(s["solver_success"] and s["error_m_rad"][0]<=.005 for s in steps),
                task_geometry="UNKNOWN", physical_clearance="NOT_VERIFIED")


def analyze(item, mode, q0, ik, adapter):
    action = item["action"]
    t0 = ik.tcp(q0)
    r2 = retarget_offline(action, ik, q0, t0, np.eye(4), mode=mode)
    refs = build_fixed_references(action, ik, q0, t0, np.eye(4), mode=mode)
    goals = refs["target_goals"]
    def good(reason):
        return "OPTIMIZER_DID_NOT_CONVERGE" not in (reason or "")
    rows = r2["steps"]
    results = {"R2_original":evaluate(ik,adapter,[s["target_goal_T"] for s in rows],
                   [s["ik"]["q_rad"] for s in rows],[good(s["ik"]["failure_reason"]) for s in rows],q0)}
    results["R2_original"]["original"]=r2
    for method in ("weighted_orientation","position_only"):
        prev = q0
        answers = []
        for goal in goals:
            ans = ik.solve(goal,prev,mode=method)
            answers.append(ans)
            prev = ans.q_rad
        results[method] = evaluate(ik,adapter,goals,[a.q_rad for a in answers],
                                   [good(a.failure_reason) for a in answers],q0)
        results[method]["diagnostic_including_rejected_suffix"] = [asdict(a) for a in answers]
    h = solve_horizon(ik, goals, q0)
    results["R3_horizon"] = evaluate(ik,adapter,goals,h["q_candidate_rad"],[h["solver_success"]]*10,q0)
    results["R3_horizon"]["solution"] = h
    return dict(sequence=item["sequence"], mode=mode, references=refs, results=results)

def main():
    ap=argparse.ArgumentParser()
    for key in ("run","baseline","snapshot","config","limits","out"):
        ap.add_argument("--"+key,type=Path,required=True)
    args=ap.parse_args()
    model=load_model("workspace_analysis/config/workspace.yaml")
    adapter=ArmMap(model,args.config,json.loads(args.limits.read_text()))
    snap=json.loads(args.snapshot.read_text())
    if snap.get("valid") is not True or snap["source_type"]!="vendor_sdk_get_state_service":
        raise ValueError("measured service snapshot required")
    start=[snap["pulses"][str(i)] for i in (1,2,3,4,5,10)]
    q0=adapter.decode([start[:5]])[0]
    ik=ReferencePoseIK(model,config=BASELINE_CONFIG)
    items=recover(args.run,args.baseline)
    args.out.mkdir(exist_ok=False)
    def save(name,value):
        (args.out/name).write_text(json.dumps(value,allow_nan=False,indent=2)+"\n")
    save("recovered.json",items)
    save("identity.json",dict(snapshot=snap,q0=q0.tolist(),model=model.metadata(),configuration=CONFIG,
         ik=asdict(BASELINE_CONFIG),source_pose="FK(q0)",base_map="identity",tcp="EE",calibrated=False))
    for item in items:
        for mode in MODES:
            case=analyze(item,mode,q0,ik,adapter)
            save(f"{item['sequence']}_{mode}.json",case)
            r=case["results"]
            print(item["sequence"],mode,[(k,v["first_failure"],v["first_quantized_failure"]) for k,v in r.items()],
                  r["R2_original"]["steps"][0]["pulse"],flush=True)


if __name__=="__main__":
    main()
