"""R3-C1 real vendor contact audit, preserving raw and reviewed matrices separately."""
import argparse
from collections import Counter,defaultdict
from hashlib import sha256
import csv,json,sys
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"workspace_analysis/src"));sys.path.insert(0,str(Path(__file__).parent))
from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.collision.client import CollisionClient
from workspace_analysis.collision.geometry_audit import topology
from workspace_analysis.collision.fixed_assembly_review import fixed_assembly_semantic
from inspect_r3b_simulation import make_scene


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir",type=Path,required=True)
    p.add_argument("--backend",type=Path,required=True)
    p.add_argument("--samples",type=int,default=256)
    args=p.parse_args()
    if args.output_dir.exists():p.error("fresh directory required")
    out=args.output_dir;out.mkdir(parents=True)
    model=load_model(ROOT/"workspace_analysis/config/workspace.yaml");fk=ForwardKinematics(model)
    semantic=fixed_assembly_semantic(model)
    port=fk([0.,-.4,1.2,np.pi/2-.8,0.]);scene=make_scene(port,out/"scene.yaml")
    rng=np.random.default_rng(20261213)
    states=[dict(kind="uniform",q=q.tolist(),gripper=float(rng.uniform(-.6,.6))) for q in rng.uniform(model.limits[:,0]+1e-4,model.limits[:,1]-1e-4,(args.samples,5))]
    for anchor in [[0.]*5,[0.,-.4,1.2,np.pi/2-.8,0.]]:
        for joint in range(5):
            for value in np.linspace(-2.08,2.08,5):
                q=list(anchor);q[joint]=float(value);states.append(dict(kind=f"joint{joint+1}_sweep",q=q,gripper=0.))
        for value in [-.6,-.3,0.,.3,.6]:states.append(dict(kind="gripper_sweep",q=anchor,gripper=value))
    stats=defaultdict(list);examples={};rows=[];fixed=semantic.wire()["semantic"]["disabled_pairs"]
    references={};invariance={tuple(pair):0. for pair in fixed}
    with CollisionClient(args.backend,timeout=30) as client:
        ready=client.initialize(model,scene,semantic=semantic)
        for index,state in enumerate(states):
            r=client.query(model,state["q"],auxiliary_positions={"r_joint":state["gripper"]})
            if r["pairs_may_be_truncated"] or r["semantic_pair_list_may_be_truncated"]:raise RuntimeError("Truncated pair audit")
            for pair in fixed:
                a,b=pair;T=np.linalg.inv(np.array(r["link_transforms_base"][a]))@np.array(r["link_transforms_base"][b]);key=tuple(pair)
                if key not in references:references[key]=T
                invariance[key]=max(invariance[key],float(abs(T-references[key]).max()))
            for pair in r["colliding_pairs"]:
                a,b=sorted([pair["first"],pair["second"]]);key=(pair["kind"],a,b);stats[key].append(index)
                if key not in examples:
                    contacts=[c for c in r["contacts_base"] if c["kind"]==pair["kind"] and {c["first"],c["second"]}=={a,b}]
                    examples[key]=dict(q=state["q"],gripper=state["gripper"],contacts=contacts)
            rows.append(dict(index=index,**state,raw_self=r["raw_self_collision"],reviewed_self=r["semantic_self_collision"],
                environment=r["environment_collision"],raw_pairs=r["colliding_pairs"],reviewed_pairs=r["semantic_blocking_pairs"]))
        cleanup=client.close()
    table=[]
    fixed_set={tuple(p) for p in fixed}
    for (kind,a,b),indices in sorted(stats.items()):
        path=topology(model,a,b) if kind=="self" else None
        allowed=kind=="self" and (a,b) in fixed_set
        table.append(dict(kind=kind,first=a,second=b,observed_count=len(indices),sample_count=len(states),
            observed_in_all_sampled=len(indices)==len(states),universal_collision_proven=False,
            adjacent=bool(path and len(path["joint_path"])==1),topology=path,
            decision="FIXED_ASSEMBLY_MODEL_ONLY" if allowed else "UNRESOLVED_COLLISION_PAIR" if kind=="self" else "BLOCKING_ENVIRONMENT_INTERSECTION",
            allowed=allowed,relative_transform_max_difference=invariance.get((a,b)),
            state_indices=indices,representative=examples[(kind,a,b)]))
    assert max(invariance.values())<1e-10
    # Native resource identities must match the saved official collision resource hashes.
    historical=json.loads((ROOT/"workspace_analysis/repro/environment/model_assets.json").read_text())
    expected={(x["link"],x["index"]):x["sha256"] for x in historical["resources"] if x["kind"]=="collision"}
    count=Counter();actual={}
    for g in ready["audit"]["geometry"]:
        i=count[g["link"]];count[g["link"]]+=1;actual[(g["link"],i)]=g["resource_sha256"]
    assert actual==expected,"Mesh resource hashes differ from previous official audit"
    audit=dict(source="REAL_VENDOR_MODEL",seed=20261213,model_sha256=model.metadata()["expanded_urdf_sha256"],
        source_config_sha256=sha256((ROOT/"workspace_analysis/config/collision/r3c_fixed_assembly.json").read_bytes()).hexdigest(),
        native_identity=ready["identity"],mesh_hashes_match_historical=True,samples=len(rows),
        raw_self=sum(r["raw_self"] for r in rows),reviewed_self=sum(r["reviewed_self"] for r in rows),environment=sum(r["environment"] for r in rows),
        fixed_pairs=fixed,fixed_relative_invariance=[dict(pair=list(k),maximum=v) for k,v in invariance.items()],
        pairs=table,states=rows,cleanup=cleanup,physical_motion="PHYSICAL_MOTION_NOT_RUN",
        collision_model_status="COLLISION_MODEL_REVIEWED_FIXED_SUBSET_ONLY",collision_safety="BLOCKED_UNRESOLVED_COLLISION_PAIR",
        finite_sampling_is_safety_proof=False)
    (out/"pair_audit.json").write_text(json.dumps(audit,allow_nan=False)+"\n")
    (out/"semantic_payload.json").write_text(json.dumps(semantic.wire(),indent=2)+"\n")
    fields=["kind","first","second","observed_count","sample_count","observed_in_all_sampled","adjacent","allowed","decision","relative_transform_max_difference"]
    with (out/"pair_table.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields,extrasaction="ignore",lineterminator="\n");w.writeheader();w.writerows(table)
    print(json.dumps({k:audit[k] for k in ["samples","raw_self","reviewed_self","environment","mesh_hashes_match_historical","collision_safety"]}),flush=True)


if __name__=="__main__":main()
