"""R3-B: real vendor FK with explicitly synthetic, fixed ten-pose tasks.

Offline only. This script imports the existing FK and R2/R3 solvers. It neither
imports a robot driver nor produces a timed/executable action message.
"""
import argparse
from dataclasses import asdict
from hashlib import sha256
import csv
import json
from pathlib import Path
import platform
import subprocess
import sys

import numpy as np
import scipy
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "workspace_analysis/src"))
from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK, IKConfig
from workspace_analysis.retargeting.horizon_ik import solve_horizon, HorizonIKConfig
from workspace_analysis.retargeting.task_constraints import TaskGeometry, measure_task

PHASES = ("Approach", "Approach", "Pre-insertion", "Pre-insertion", "Alignment",
          "Insertion", "Insertion", "Retraction", "Retraction", "Retraction")
OFFSETS_M = (-.040, -.030, -.020, -.010, 0., .006, .012, .004, -.020, -.040)
MODES = ("R2_weighted", "R2_position_only", "R3_horizon", "R3_task")


def idc_goals(port):
    """Port +Z is inward, +X is latch. TCP=plug tip=EE is a synthetic assumption.

    12 mm insertion and these tolerances are research fixtures, not RJ45 specs.
    No lateral free approach is required in this first axial corridor experiment.
    """
    goals = []
    for offset in OFFSETS_M:
        t = np.array(port, dtype=float, copy=True)
        t[:3, 3] += offset * t[:3, 2]
        goals.append(t)
    return goals


def make_cases(fk):
    anchor_q = np.array([0., -.4, 1.2, np.pi/2-.8, 0.])
    anchor = fk(anchor_q)
    b1 = []
    for name, q0, goals in [
        ("zero", anchor_q, [anchor.copy() for _ in range(10)]),
        ("known_fk_path", anchor_q, [fk(anchor_q + r*np.array([.02,-.03,.04,-.01,.03]))
                                    for r in np.linspace(.1,1.,10)]),
        ("near_limit_fk", np.array([0.,-.8,2.04,.2,0.]),
         [fk([.01*r,-.8,2.04+.02*r,.2,0.]) for r in np.linspace(.1,1.,10)]),
        ("zigzag_fk", anchor_q, [fk(anchor_q + np.array([(-1)**i*.02,0,0,0,0])) for i in range(10)])]:
        b1.append(dict(name=name, stage="B1", q0=q0, goals=goals, port=goals[0]))
    for name, translation, rotvec in [("far_unreachable", [1.,0,0], [0,0,0]),
                                       ("orientation_conflict", [0,0,0], [.8,.5,.4])]:
        goal = anchor.copy()
        goal[:3,3] += translation
        goal[:3,:3] = Rotation.from_rotvec(rotvec).as_matrix() @ anchor[:3,:3]
        b1.append(dict(name=name, stage="B1", q0=anchor_q, goals=[goal.copy() for _ in range(10)], port=goal))
    seeds = {"near": anchor_q, "joint3_limit": np.array([0.,-1.1,2.06,1.16,0.])}
    b2 = []
    for distance in (-.04, 0., .08):
        for yaw in (-.35, 0., .35):
            port = anchor.copy()
            port[:3,3] += distance * anchor[:3,2]
            port[:3,:3] = Rotation.from_euler("z",yaw).as_matrix() @ anchor[:3,:3]
            goals = idc_goals(port)
            for seed_name, q0 in seeds.items():
                b2.append(dict(name=f"idc_d{distance:+.2f}_yaw{yaw:+.2f}_{seed_name}",
                               stage="B2", q0=q0, goals=goals, port=port,
                               distance_offset_m=distance, yaw_rad=yaw, initial=seed_name))
    return b1+b2


def evaluate(ik, case, mode):
    q0, goals = case["q0"], case["goals"]
    geometry = TaskGeometry(T_base_port=case["port"])
    solver_acceptance = None
    if mode.startswith("R2"):
        previous = q0.copy()
        answers = []
        for goal in goals:
            answer = ik.solve(goal, previous, mode="position_only" if mode.endswith("only") else "weighted_orientation")
            answers.append(answer)
            previous = np.asarray(answer.q_rad)
        q = np.asarray([a.q_rad for a in answers])
        elapsed = sum(a.elapsed_s for a in answers)
        nfev = sum(a.nfev for a in answers)
        # R2 API reports accepted, not separate optimizer termination information.
        solver_success = None
        solver_acceptance = [a.accepted for a in answers]
        config = asdict(ik.config)
    else:
        cfg = HorizonIKConfig(objective_mode="task_constrained" if mode == "R3_task" else "weighted_orientation")
        answer = solve_horizon(ik, goals, q0, config=cfg, task_geometry=geometry)
        q = np.asarray(answer["q_candidate_rad"])
        elapsed, nfev = answer["elapsed_s"], answer["nfev"]
        solver_success = answer["solver_success"]
        config = asdict(cfg)
    # Independently recompute every FK, bound, strict pose, task component and stroke.
    steps = []
    for i,(angles,goal) in enumerate(zip(q,goals)):
        actual = ik.tcp(ik.model.validate_q(angles))
        p = float(np.linalg.norm(actual[:3,3]-goal[:3,3]))
        r = float(Rotation.from_matrix(goal[:3,:3] @ actual[:3,:3].T).magnitude())
        task = measure_task(actual,goal,geometry)
        axial_error = abs(float(np.dot(actual[:3,3]-goal[:3,3],case["port"][:3,2])))
        strict = p <= .005 and r <= .10
        task_ok = p <= .005 and task["task_constraints_pass"] and axial_error <= .005
        steps.append(dict(index=i, phase=PHASES[i] if case["stage"]=="B2" else "FK_probe",
                          position_m=p, orientation_rad=r, axial_error_m=axial_error,
                          strict_pose_pass=strict, task_pass=bool(task_ok), task=task))
    dq = np.diff(np.vstack([q0,q]),axis=0)
    d2 = np.diff(dq,axis=0)
    margin = np.minimum(q-ik.limits[:,0],ik.limits[:,1]-q)
    strict_flags = [s["strict_pose_pass"] for s in steps]
    task_flags = [s["task_pass"] for s in steps]
    failures = [i for i,ok in enumerate(strict_flags) if not ok]
    convergence = (solver_success is not False and
                   (solver_acceptance is None or all(solver_acceptance)))
    strict_complete = convergence and all(strict_flags)
    task_complete = convergence and all(task_flags)
    return dict(case=case["name"],stage=case["stage"],mode=mode,
                strict_steps=sum(strict_flags),task_steps=sum(task_flags),
                strict_complete=bool(strict_complete),task_complete=bool(task_complete),
                first_strict_failure=None if not failures else failures[0],
                position_max_m=max(s["position_m"] for s in steps),
                orientation_max_rad=max(s["orientation_rad"] for s in steps),
                axis_max_rad=max(s["task"]["axis_angle_rad"] for s in steps),
                lateral_max_m=max(s["task"]["lateral_error_m"] for s in steps),
                latch_max_rad=max(s["task"]["latch_angle_rad"] for s in steps),
                joint_margin_min_rad=float(margin.min()),joint_step_max_rad=float(abs(dq).max()),
                second_difference_max_rad=float(abs(d2).max()),elapsed_s=elapsed,nfev=nfev,
                solver_success=solver_success,solver_step_acceptance=solver_acceptance,
                config=config,steps=steps,q_candidate_rad=q.tolist(),
                collision="NOT_CHECKED",physical_motion="PHYSICAL_MOTION_NOT_RUN")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir",type=Path,required=True)
    p.add_argument("--model-config",type=Path,default=ROOT/"workspace_analysis/config/workspace.yaml")
    args = p.parse_args()
    out=args.output_dir.resolve()
    if out.exists(): p.error("use a fresh output directory; previous experiments are immutable")
    model=load_model(args.model_config)
    ik=ReferencePoseIK(model,fk=ForwardKinematics(model),config=IKConfig())
    cases=make_cases(ik.fk)
    rows=[]
    for case in cases:
        for mode in MODES:
            row=evaluate(ik,case,mode)
            rows.append(row)
            print(json.dumps({k:row[k] for k in ["case","mode","strict_steps","task_steps","elapsed_s","solver_success"]}),flush=True)
    old=json.loads((ROOT/"docs/model_adaptation/results/r2d_20261208/vendor_model_metrics.json").read_text())
    old_hashes={Path(k).name:v for k,v in old["vendor_model"]["source_hashes"].items()}
    new_hashes={Path(k).name:v for k,v in model.source_hashes.items()}
    meta=dict(source="REAL_VENDOR_MODEL_SYNTHETIC_TARGETS",offline_only=True,hardware_validated=False,
              r2e_41_replay="DEFERRED_DATA_UNAVAILABLE",model=model.metadata(),
              historical_expanded_sha256=old["vendor_model"]["expanded_urdf_sha256"],
              all_xacro_inputs_match_r2d=old_hashes==new_hashes,
              historical_q0_fk_max_abs_diff=float(abs(ik.fk(old["q0_nominal_rad"])-np.array(old["T_base_ee_q0"])).max()),
              T_ee_tcp=np.eye(4).tolist(),tcp_assumption="SYNTHETIC_EE_equals_plug_tip_unmeasured",
              phases=list(PHASES),axis_offsets_m=list(OFFSETS_M),
              thresholds=dict(position_m=.005,orientation_rad=.10,task=asdict(TaskGeometry(T_base_port=np.eye(4)))),
              python=sys.version,numpy=np.__version__,scipy=scipy.__version__,platform=platform.platform(),
              git_head=subprocess.check_output(["git","rev-parse","HEAD"],cwd=ROOT,text=True).strip(),
              script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
              sequence_policy="same frozen goals; R2 continues diagnostics after rejection; not early-stop pipeline",
              convergence_note="R3 requires solver success; R2 termination unavailable separately, acceptance arrays retained",
              collision="NOT_CHECKED",physical_motion="PHYSICAL_MOTION_NOT_RUN")
    inputs=[]
    for case in cases:
        entry={k:(v.tolist() if isinstance(v,np.ndarray) else [x.tolist() for x in v] if k=="goals" else v) for k,v in case.items()}
        entry["goals_sha256"]=sha256(json.dumps(entry["goals"],separators=(",",":"),allow_nan=False).encode()).hexdigest()
        inputs.append(entry)
    out.mkdir(parents=True)
    (out/"experiment.json").write_text(json.dumps(dict(metadata=meta,cases=inputs,rows=rows),ensure_ascii=False,allow_nan=False)+"\n")
    fields=[k for k,v in rows[0].items() if not isinstance(v,(list,dict))]
    with (out/"metrics.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction="ignore",lineterminator="\n")
        w.writeheader();w.writerows(rows)
    summary={}
    for stage in ("B1","B2"):
        summary[stage]={}
        for mode in MODES:
            subset=[r for r in rows if r["stage"]==stage and r["mode"]==mode]
            times=[r["elapsed_s"] for r in subset]
            summary[stage][mode]=dict(cases=len(subset),strict_complete=sum(r["strict_complete"] for r in subset),
                                     task_complete=sum(r["task_complete"] for r in subset),
                                     solver_budget_exhausted=sum(r["solver_success"] is False for r in subset),
                                     mean_s=float(np.mean(times)),p95_s=float(np.percentile(times,95)))
    (out/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary),flush=True)


if __name__=="__main__": main()
