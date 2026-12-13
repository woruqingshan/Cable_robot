"""Independently materialize and validate realized TCP paths from saved candidates."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"))
from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.geometry.se3 import validate_transform


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--experiment",type=Path,required=True)
    p.add_argument("--output",type=Path,required=True)
    args=p.parse_args()
    if args.output.exists():p.error("use a fresh output file")
    data=json.loads(args.experiment.read_text())
    model=load_model(ROOT/"workspace_analysis/config/workspace.yaml")
    if model.metadata()["expanded_urdf_sha256"]!=data["metadata"]["model"]["expanded_urdf_sha256"]:
        raise ValueError("model identity mismatch")
    fk=ForwardKinematics(model)
    meta=data["metadata"]
    tool=validate_transform(meta.get("T_ee_tcp",meta.get("config",{}).get("T_ee_tcp",np.eye(4))))
    cases={c["name"]:c for c in data["cases"]}
    rows=[];maximum=0.
    for row in data["rows"]:
        paths=[]
        for q,target,step in zip(row["q_candidate_rad"],cases[row["case"]]["goals"],row["steps"]):
            actual=fk(model.validate_q(q))@tool
            goal=validate_transform(target)
            position=float(np.linalg.norm(actual[:3,3]-goal[:3,3]))
            orientation=float(Rotation.from_matrix(goal[:3,:3]@actual[:3,:3].T).magnitude())
            discrepancy=max(abs(position-step["position_m"]),abs(orientation-step["orientation_rad"]))
            if discrepancy>1e-9:raise ValueError("saved residual/FK mismatch")
            maximum=max(maximum,discrepancy);paths.append(actual.tolist())
        if len(paths)!=10:raise ValueError("incomplete trajectory")
        rows.append(dict(case=row["case"],mode=row["mode"],T_base_tcp=paths))
    result=dict(input_source="REAL_VLA_ACTION_REPLAY" if meta["source"]=="REAL_VLA_ACTION_REPLAY" else "SYNTHETIC_TASK_REFERENCE",
        experiment_sha256=sha256(args.experiment.read_bytes()).hexdigest(),
        model_sha256=model.metadata()["expanded_urdf_sha256"],script_sha256=sha256(Path(__file__).read_bytes()).hexdigest(),
        reference_paths={name:c["goals"] for name,c in cases.items()},realized_paths=rows,
        maximum_residual_recheck_difference=maximum,physical_motion="PHYSICAL_MOTION_NOT_RUN",units=dict(length="m",angle="rad"))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,allow_nan=False)+"\n")
    print(json.dumps(dict(paths=len(rows),poses=10*len(rows),maximum_discrepancy=maximum)))


if __name__=="__main__":main()
