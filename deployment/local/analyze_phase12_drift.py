"""Evaluate frozen references on the recorded Local states. No control I/O."""
import argparse
import json
from pathlib import Path
import numpy as np
from deployment.local.phase1_adapter import ArmMap
from deployment.local.phase1_supervised import CONFIG_FILE, require
from deployment.local.phase1_trajectory import Trajectory, pose_error, strict
from deployment.local.phase12_tracking import fixed_reference, sample40
from workspace_analysis.retargeting.source_action import interpret_chunk
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.robot.model import load_model

OLD = Path("docs/real_operation/experiments/phase1_long_20261215")


def rig():
    model = load_model("workspace_analysis/config/workspace.yaml")
    return Trajectory(ArmMap(model, CONFIG_FILE, [[0,1000]]*5), ReferencePoseIK(model), 22)


def errors(goal, actual):
    mm, rad = pose_error(goal, actual)
    return [mm*1000, rad]


def compare(history):
    tr = rig()
    a = sample40(history)
    native = json.loads((OLD/"candidates.json").read_text())["40"]["native_10x7"]
    require(a["values"] == native, "archived source mismatch")
    steps = [s for s in json.loads((OLD/"steps.json").read_text()) if s["stage"]=="T3"]
    feedback = [r for r in map(json.loads,(OLD/"feedback.jsonl").read_text().splitlines())
                if r["stage"]=="T3"]
    fixed = fixed_reference(tr, np.array(steps[0]["measured_start"]), a)
    np.testing.assert_allclose(fixed,json.loads((OLD/"r2_at_t3_start.json").read_text())["targets"],
                               rtol=0,atol=1e-9)
    prior = None
    rows = []
    for i,(r,delta,g) in enumerate(zip(steps,interpret_chunk(a).deltas,fixed,strict=True)):
        p = np.array(r["measured_start"])
        local = tr.vla_goal(p,delta,prior)
        prior = local[:3,:3]
        actual = tr.fk(r["measured_pulse"])
        frames = [f for f in feedback if f["step"]==i+1]
        require(frames[-1]["pulse"] == r["measured_pulse"] and len(frames)==r["samples"],
                "inconsistent measured trace")
        np.testing.assert_allclose(local,r["goal"],atol=1e-9,rtol=0)
        np.testing.assert_allclose(actual,r["nominal_fk"],atol=1e-9,rtol=0)
        # One-coordinate FK sensitivity, never used as a command or causal estimate.
        hybrid = r["measured_pulse"].copy()
        hybrid[2] = r["target_pulse"][2]
        result = dict(step=i+1,local=local.tolist(),global_reference=g.tolist(),
                      measured_fk=actual.tolist(),measured_start=p.tolist(),
                      local_error=errors(local,actual),global_error=errors(g,actual),
                      reference_shift=errors(g,local),local_pass=strict(pose_error(local,actual)),
                      fixed_pass=strict(pose_error(g,actual)),
                      shift_xyz_mm=((local-g)[:3,3]*1000).tolist(),
                      tracking_xyz_mm=((actual-local)[:3,3]*1000).tolist(),
                      j3_only_replaced_error=errors(local,tr.fk(hybrid)),
                      j3_target=r["target_pulse"][2],j3_actual=r["measured_pulse"][2])
        post=[f for f in frames if f["t_ms"]-r["publish_ms"] >= 1000*r["duration_s"]]
        result["duration_s_local"]=r["duration_s"]
        result["j3_post_duration"]=[f["pulse"][2] for f in post]
        result["j3_change_requested"]=r["target_pulse"][2]-p[2].item()
        result["settle_extra_ms"]=r["settled_ms"]-r["publish_ms"]-1000*r["duration_s"]
        if i+1<len(steps):
            result["j3_residual_at_next_read"]=r["target_pulse"][2]-steps[i+1]["measured_start"][2]
        try:
            row = tr.solve(p,g)
            result.update(global_offline_pulse=row["pulse"],global_offline_rad=row["target_rad"],
                          global_offline_fk=row["rounded_fk"],duration_s=row["duration_s"],
                          global_offline_error=errors(g,np.array(row["rounded_fk"])),
                          delta_pulse=(np.array(row["pulse"])-p[:5]).tolist())
        except ValueError as e:
            result["rejected"] = str(e)
        rows.append(result)
    return rows


def compare_starts(tr, action, a_file, rows):
    from workspace_analysis.retargeting.pipeline import retarget_offline
    from deployment.local.phase1_trajectory import review_path
    recorded = [s for s in json.loads((OLD/"steps.json").read_text()) if s["stage"]=="T3"]
    area = json.loads((a_file.parent/"summary.json").read_text())["request"]["region"]
    result = {"physical_execution":"NOT_RUN"}
    for name, initial in [("historical_T3",recorded[0]["measured_start"]),
                          ("last_A_endpoint_not_live",json.loads(a_file.read_text())[-1]["actual"])]:
        start = np.array(initial)
        prev = start.copy()
        baseline = retarget_offline(action,tr.ik,tr.q(start),tr.fk(start),np.eye(4),mode="source_faithful")
        result[name] = trial = dict(initial=initial,r2_completed=baseline["completed_steps"],
                                   first_rejection=None,steps=[])
        for i,s in enumerate(baseline["steps"]):
            goal = np.array(s["target_goal_T"])
            try:
                r = tr.solve(prev,goal)
            except ValueError as exc:
                trial["first_rejection"]=dict(step=i+1,reason=str(exc),goal=goal.tolist(),
                                              ik={k:v for k,v in s["ik"].items() if k!="elapsed_s"})
                break
            region = None
            try:
                review_path(tr,prev,r["pulse"],area)
            except ValueError as exc:
                region=str(exc)
            trial["steps"].append(dict(step=i+1,pulse=r["pulse"],goal=goal.tolist(),
                rounded_error=r["rounded_error"],delta=(r["pulse"]-prev[:5]).tolist(),
                duration_s=r["duration_s"],outside_A_box=region))
            prev[:5]=r["pulse"]
    # R2 starts each target delta at its previous unquantized IK FK, not the previous goal.
    def xyz(T):
        return 1000*np.array(T)[:3,3]
    drift = np.array([r["tracking_xyz_mm"] for r in rows])
    changes = np.array([xyz(s["fk0"])-xyz(last["nominal_fk"])
                        for s,last in zip(recorded[1:],recorded)])
    local = np.array([xyz(s["goal"])-xyz(s["fk0"]) for s in recorded])
    ideal = np.diff(np.array([xyz(recorded[0]["fk0"])]+[xyz(r["global_reference"]) for r in rows]),axis=0)
    ideal_q=json.loads((OLD/"r2_at_t3_start.json").read_text())["q_rad"]
    correction=local-ideal
    np.testing.assert_allclose(correction[1:], [xyz(r["global_reference"])-xyz(tr.ik.tcp(np.array(q)))
        for q,r in zip(ideal_q[:-1],rows[:-1])],rtol=0,atol=1e-8)
    rounded=np.array([xyz(tr.fk(s["target_pulse"])) for s in recorded])
    solved=np.array([xyz(tr.ik.tcp(np.array(s["target_rad"]))) for s in recorded])
    ik=solved-np.array([xyz(s["goal"]) for s in recorded])
    quant=rounded-solved
    follow=np.array([xyz(s["nominal_fk"]) for s in recorded])-rounded
    np.testing.assert_allclose(ik+quant+follow,drift,atol=1e-8,rtol=0)
    total = xyz(rows[-1]["measured_fk"])-xyz(rows[-1]["global_reference"])
    np.testing.assert_allclose(total,drift.sum(0)+changes.sum(0)+correction.sum(0),atol=1e-8,rtol=0)
    result["decomposition_mm"] = dict(global_xyz=total.tolist(),
        summed_local_xyz=drift.sum(0).tolist(),inter_step_xyz=changes.sum(0).tolist(),
        inter_step_points=changes.tolist(),reference_increment_xyz=correction.sum(0).tolist(),
        local_ik_xyz=ik.sum(0).tolist(),quantization_xyz=quant.sum(0).tolist(),
        measured_minus_rounded_xyz=follow.sum(0).tolist())
    return result



def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--history",type=Path,required=True)
    ap.add_argument("--out",type=Path,required=True)
    args=ap.parse_args()
    rows=compare(args.history)
    args.out.mkdir(exist_ok=True,parents=True)
    (args.out/"drift.json").write_text(json.dumps(rows,indent=2,allow_nan=False)+"\n")
    d=compare_starts(rig(),sample40(args.history),args.out/"A/steps.json",rows)
    (args.out/"global.json").write_text(json.dumps(d,indent=2,allow_nan=False)+"\n")
    for r in rows:
        print(r["step"],*[round(r[k][0],3) for k in
              ("local_error","global_error","reference_shift","j3_only_replaced_error")],
              r.get("delta_pulse",r.get("rejected")))
    print(rows[-1]["shift_xyz_mm"],rows[-1]["tracking_xyz_mm"])


if __name__=="__main__":
    main()
