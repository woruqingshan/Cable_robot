"""Separate R3-B task-constraint ablations; the R3-A solver is unchanged."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(Path(__file__).resolve().parent))
from run_r3b_vendor import make_cases
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.horizon_ik import solve_horizon,HorizonIKConfig
from workspace_analysis.retargeting.task_constraints import TaskGeometry,measure_task


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir",type=Path,required=True)
    args=p.parse_args()
    if args.output_dir.exists():p.error("use a fresh output directory")
    ik=ReferencePoseIK(load_model(ROOT/"workspace_analysis/config/workspace.yaml"))
    base=next(c for c in make_cases(ik.fk) if c["name"]=="idc_d+0.00_yaw+0.00_near")
    port=base["port"]
    # A known reachable free approach: FK-generated joint1 sweep, then axial goals.
    approach=[ik.fk(base["q0"]+np.array([a,0,0,0,0])) for a in (.14,.10,.06,.02)]
    approach+=base["goals"][4:]
    roll=[]
    for target in base["goals"]:
        goal=target.copy()
        goal[:3,:3]=Rotation.from_rotvec(.25*port[:3,2]).as_matrix()@target[:3,:3]
        roll.append(goal)
    rows=[]
    for name,goals,relax,mode in [
        ("free_approach_horizon",approach,.30,"weighted_orientation"),
        ("free_approach_fixed_task",approach,.30,"task_constrained"),
        ("roll_relaxation_0.001",roll,.001,"task_constrained"),
        ("roll_relaxation_0.30",roll,.30,"task_constrained"),
        ("roll_relaxation_0.60",roll,.60,"task_constrained")]:
        geometry=TaskGeometry(T_base_port=port,orientation_relaxation_rad=relax)
        result=solve_horizon(ik,goals,base["q0"],config=HorizonIKConfig(objective_mode=mode),task_geometry=geometry)
        row=dict(name=name,source="SYNTHETIC_TASK_REFERENCE",relaxation_rad=relax,
                 q0=base["q0"].tolist(),goals=[g.tolist() for g in goals],
                 target_task_violations=[measure_task(g,g,geometry)["violations"] for g in goals],
                 result=result)
        rows.append(row)
        print(json.dumps(dict(name=name,strict=result["strict_pose_passed_steps"],
                              task=sum(s["task_pass"] for s in result["steps"]),solver_success=result["solver_success"])),flush=True)
    out=args.output_dir;out.mkdir(parents=True)
    (out/"ablations.json").write_text(json.dumps(dict(source="SYNTHETIC_TASK_REFERENCE",rows=rows,
        script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),model_sha256=ik.model.metadata()["expanded_urdf_sha256"],
        phase_conditioned_optimizer="NOT_IMPLEMENTED_baseline_preserved",
        note="Free approach reference is reachable by construction, but fixed port constraints apply to every step",
        physical_motion="PHYSICAL_MOTION_NOT_RUN"),allow_nan=False)+"\n")


if __name__=="__main__":main()
