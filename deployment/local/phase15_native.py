"""Fixed-reference native OSC comparison. Gripper intent prevents resampling."""
import json
from pathlib import Path
from hashlib import sha256
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase15_suite import save, analyze_row
from deployment.local.phase12_tracking import sample40
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase14_taskspace import margins
from deployment.local.phase1_trajectory import strict, pose_error, review_path
from deployment.local.phase1_supervised import require
from workspace_analysis.retargeting.source_action import interpret_chunk, source_goal


def evaluate(tr, p, a, region):
    chunk = interpret_chunk(a)
    ref = tr.fk(p)
    x = p.copy()
    refs, rows, errors, rejected = [], [], [], []
    reason = None
    intents = []
    for d in chunk.deltas:
        prev = ref
        ref = source_goal(ref, d, previous_goal_orientation=prev[:3,:3])
        refs.append(ref.tolist())
        intents.append(d.gripper.intent)
        if reason:
            continue
        try:
            row = tr.solve(x, ref)
        except ValueError as exc:
            reason = str(exc)
            break_at = len(rows)+1
            sol = tr.ik.solve(ref, tr.q(x))
            rejected.append(dict(step=break_at, q=list(sol.q_rad), ik=[sol.position_residual_m,
                                 sol.orientation_residual_rad], accepted=bool(sol.accepted)))
            continue
        end = np.array(row["pulse"])
        row["margins"] = margins(tr, end)
        rows.append(analyze_row(tr, row))
        try:
            review_path(tr,x,end,region)
        except ValueError as exc:
            errors.append([len(rows), str(exc)])
        w = Rotation.from_matrix(ref[:3,:3] @ prev[:3,:3].T).as_rotvec()
        residuals = []
        for t in np.linspace(0,1,max(20,int(max(abs(end-x[:5]))))+1):
            g = prev.copy()
            g[:3,3] += (ref[:3,3]-prev[:3,3])*t
            g[:3,:3] = Rotation.from_rotvec(w*t).as_matrix() @ prev[:3,:3]
            residuals.append(pose_error(g,tr.fk(np.rint(x[:5]+t*(end-x[:5])).astype(int))))
        peak = np.max(residuals,axis=0).tolist()
        rows[-1]["peak"] = peak
        if not strict(peak):
            errors.append([len(rows),"interpolated residual"])
        x[:5] = end
    require(len(refs)==10, "incomplete references")
    blocked = ["contact semantics not verified"]
    if any(v!="hold" for v in intents):
        blocked.append("nonzero gripper intent")
    if reason or errors:
        blocked.append("incomplete or invalid path")
    return dict(seq=a["observation_seq"], native=a["values"], goals=refs, intents=intents,
                rows=rows, prefix=len(rows), first_failure=reason, rejected=rejected, path_errors=errors,
                QUANTIZED_PATH_PASS=len(rows)==10 and not errors, resampled=None,
                resampling_blocked=blocked, physical="SKIPPED_INFEASIBLE")


def main(history, screen):
    sample40(history)
    raw = (history/"inference_responses.jsonl").read_bytes()
    p = np.array(json.loads((screen/"offline.json").read_text())["initial"])
    region = json.loads((screen/"request.json").read_text())["region"]
    cases = []
    tr = rig()
    for i, line in enumerate(raw.splitlines()):
        a = {k:v for k,v in json.loads(line).items() if k not in ("round_trip_s","encoding_s")}
        require(i==a["observation_seq"], "sequence")
        cases.append(evaluate(tr,p,a,region))
    require(len(cases)==41, "archive")
    save(screen/"vla.json",dict(source="REAL_VLA_ACTION", frame="base identity, nominal TCP",
         native_sha256=sha256(raw).hexdigest(), initial=p.tolist(), cases=cases))


if __name__=="__main__":
    main(*map(Path,sys.argv[1:]))
