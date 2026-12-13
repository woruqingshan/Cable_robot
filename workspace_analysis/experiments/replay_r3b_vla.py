"""Saved genuine VLA output on vendor FK; counterfactual q0 is always explicit.

This reuses the existing R2 source contract and fixed-reference builder. No GPU,
cameras, HTTP server, controller or hardware connection is required.
"""
import argparse
from dataclasses import asdict
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(Path(__file__).resolve().parent))
sys.path.insert(0,str(ROOT/"vla_protocol/src"))
from run_r3b_vendor import MODES,evaluate
from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.horizon_ik import build_fixed_references
from workspace_analysis.geometry.se3 import validate_transform


def load_inputs(config_path):
    cfg=json.loads(Path(config_path).read_text())
    if cfg["source"]!="REAL_VLA_ACTION_REPLAY" or cfg["calibration_status"]!="synthetic_uncalibrated":
        raise ValueError("explicit offline replay provenance required")
    if cfg["source_T0_rule"]!="FK_of_selected_counterfactual_q0":raise ValueError("unsupported source pose rule")
    for item in cfg["initial_states"]:
        if item["matches_action_observation"] is not False or item["provenance"] not in (
                "SYNTHETIC_Q0_COUNTERFACTUAL","HISTORICAL_UNMATCHED_Q0_COUNTERFACTUAL"):
            raise ValueError("Current saved export has no matched original q0; cannot relabel it")
    action_path=(ROOT/cfg["action_export"]).resolve()
    source=json.loads(action_path.read_text())
    return cfg,source,action_path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config",type=Path,default=ROOT/"workspace_analysis/config/r3b_replay.json")
    p.add_argument("--output-dir",type=Path,required=True)
    args=p.parse_args()
    if args.output_dir.exists():p.error("use a fresh output directory")
    cfg,source,action_path=load_inputs(args.config)
    model=load_model(ROOT/"workspace_analysis/config/workspace.yaml")
    ik=ReferencePoseIK(model,fk=ForwardKinematics(model),T_ee_tcp=validate_transform(cfg["T_ee_tcp"]))
    cases=[];rows=[]
    for sample_name,sample in source["runs"].items():
        for initial in cfg["initial_states"]:
            q0=model.validate_q(initial["q0_rad"])
            source_T0=ik.tcp(q0)
            for coordinate in cfg["coordinate_modes"]:
                fixed=build_fixed_references(sample["action"],ik,q0,source_T0,
                    validate_transform(cfg["T_target_base_source_base"]),mode=coordinate)
                # Preserve the genuine native [10,7] and independent gripper intent.
                np.testing.assert_array_equal(fixed["native_action"],sample["action"]["values"])
                goals=[np.array(t) for t in fixed["target_goals"]]
                case=dict(name=f"vla_{sample_name}_{initial['name']}_{coordinate}",stage="B2A",
                    input_source="REAL_VLA_ACTION_REPLAY",q0=q0,goals=goals,port=goals[-1],
                    q0_provenance=initial["provenance"],matches_action_observation=False,
                    original_observation_q0_available=False,action=sample["action"],references=fixed,
                    task_geometry_note="SYNTHETIC final-reference port, no RJ45 scene inferred")
                for mode in MODES:
                    row=evaluate(ik,case,mode);row["input_source"]="REAL_VLA_ACTION_REPLAY"
                    for step in row["steps"]:step["phase"]="VLA_action_step"
                    rows.append(row)
                    print(json.dumps({k:row[k] for k in ["case","mode","strict_steps","task_steps","elapsed_s"]}),flush=True)
                cases.append({k:(v.tolist() if isinstance(v,np.ndarray) else [t.tolist() for t in v] if k=="goals" else v)
                              for k,v in case.items()})
    meta=dict(source="REAL_VLA_ACTION_REPLAY",model=model.metadata(),offline_only=True,hardware_validated=False,
        export_relative_path=cfg["action_export"],export_sha256=sha256(action_path.read_bytes()).hexdigest(),
        historical_full_run_sha256=source["source_sha256"],full_run_available=False,
        source_image_note=source["source_image_note"],original_q0_available=False,
        q0_note="All selected initial states are explicitly counterfactual for these chunks",
        r2e_41_replay="DEFERRED_DATA_UNAVAILABLE",config=cfg,
        config_sha256=sha256(args.config.read_bytes()).hexdigest(),script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
        metric_script_sha256=sha256((ROOT/"workspace_analysis/experiments/run_r3b_vendor.py").read_bytes()).hexdigest(),
        git_head=subprocess.check_output(["git","rev-parse","HEAD"],cwd=ROOT,text=True).strip(),
        reference_policy="same frozen perfect-tracking targets for all solvers; R2 diagnostic continuation after failure",
        scene_note="Saved outputs are real GPU inference; the external second image was a synthetic inverted fixture",
        vla_rj45_understanding="NOT_ESTABLISHED",physical_motion="PHYSICAL_MOTION_NOT_RUN")
    args.output_dir.mkdir(parents=True)
    (args.output_dir/"experiment.json").write_text(json.dumps(dict(metadata=meta,cases=cases,rows=rows),allow_nan=False)+"\n")
    summary={mode:dict(cases=sum(r["mode"]==mode for r in rows),
              strict_complete=sum(r["strict_complete"] for r in rows if r["mode"]==mode),
              task_complete=sum(r["task_complete"] for r in rows if r["mode"]==mode),
              strict_steps=sum(r["strict_steps"] for r in rows if r["mode"]==mode),
              mean_s=float(np.mean([r["elapsed_s"] for r in rows if r["mode"]==mode]))) for mode in MODES}
    (args.output_dir/"summary.json").write_text(json.dumps(summary,indent=2)+"\n")
    print(json.dumps(summary),flush=True)


if __name__=="__main__":main()
