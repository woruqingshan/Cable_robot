"""Phase 1.2 sources for the existing supervised batch executor."""
from hashlib import sha256
from pathlib import Path
import json
import numpy as np

from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import review_path
from workspace_analysis.retargeting.pipeline import retarget_offline
from workspace_analysis.retargeting.source_action import interpret_chunk


def sample40(history):
    data = (Path(history)/"inference_responses.jsonl").read_bytes()
    require(sha256(data).hexdigest() ==
            "dc4b3f684a1d527bedb1a30fa7ecf935ad3352c892dcbc03f486f147ab8bcb51",
            "historical output changed")
    action = json.loads(data.splitlines()[40])
    require(action["observation_seq"] == 40, "wrong sequence")
    action = {k:v for k,v in action.items() if k not in ("round_trip_s", "encoding_s")}
    interpret_chunk(action)
    return action


def fixed_reference(tr, start, action):
    ideal = retarget_offline(action, tr.ik, tr.q(start), tr.fk(start), np.eye(4),
                             mode="source_faithful")
    require(ideal["completed_steps"] == 10, "incomplete ideal R2")
    return [np.array(s["target_goal_T"]) for s in ideal["steps"]]


def j3_row(tr, p, target, duration):
    # Isolate J3: hold other axes by sending no commands to them.
    require(type(target) is int and np.isfinite(duration) and .02 <= duration <= 30,
            "invalid diagnostic trial")
    pulse = p[:5].copy()
    pulse[2] = target
    q = tr.q(pulse)
    fk = tr.fk(pulse)
    from deployment.local.phase1_adapter import URDF
    return dict(start=p.tolist(), q0_rad=tr.q(p).tolist(), fk0=tr.fk(p).tolist(),
                target_rad=q.tolist(), pulse=pulse.tolist(), goal=fk.tolist(),
                rounded_fk=fk.tolist(), urdf=URDF, requested_s=duration,
                duration_s=max(duration, abs(int(p[2])-target)/tr.rate))


def plan12(tr, start, req, actions):
    kind = req["kind"]
    p = start.copy()
    rows = []
    if kind == "witness":
        dest = np.array(req["destination"])
        n = req["points"]
        require(dest.shape == (5,) and dest.dtype.kind in "iu" and type(n) is int and n > 0,
                "invalid joint witness")
        pts = np.rint(np.linspace(p[:5], dest, n+1)[1:]).astype(int)
        trial = tr.preview(start, witness=tr.a.decode(pts))
        require(trial["first_failure"] is None, "incomplete T2")
        rows = trial["steps"]
    elif kind == "joint3":
        for label, target, seconds in req["trials"]:
            row = j3_row(tr, p, target, seconds)
            row["trial"] = label
            rows.append(row)
            p[:5] = row["pulse"]
    elif kind == "global":
        action = actions[40]
        for i, goal in enumerate(fixed_reference(tr, start, action)):
            row = tr.solve(p, goal)
            row["native"] = action["values"][i]
            rows.append(row)
            p[:5] = row["pulse"]
    else:
        raise ValueError("unknown phase 1.2 experiment")
    require(rows, "empty experiment")
    for r in rows:
        review_path(tr, np.array(r["start"]), r["pulse"], req["region"])
    return {kind:rows}, {}


def measured_row(tr, actual, stage, template, actions, i):
    if stage == "joint3":
        result = j3_row(tr, actual, template["pulse"][2], template["requested_s"])
        result["trial"] = template["trial"]
        return result
    if stage == "witness":
        goal = tr.ik.tcp(np.array(template["witness_rad"]))
    else:
        require(stage == "global" and template["native"] == actions[40]["values"][i],
                "fixed reference source mismatch")
        goal = np.array(template["goal"])
    return tr.solve(actual, goal)
