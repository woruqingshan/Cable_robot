"""Read-only live E6 paired analysis. No controller or publisher."""
from hashlib import sha256
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from .inputs import noise, inverse_step, state
from .run import REV, STATS
from deployment.local.phase20 import goals, plan
from deployment.local.phase1_adapter import NAMES, URDF
from deployment.local.phase1_trajectory import strict, pose_error, review_path
from deployment.local.phase16i7_batch import REGION
from workspace_analysis.retargeting.source_action import interpret_step

norm=np.linalg.norm
SEEDS=(7,19,41)
PAIRS=[("G0","G1"),("G1","G1r"),("G2","G3"),("G3","G3r"),
       ("G3","G4"),("G3","G5"),("G3","G6")]


def paired(b,r):
    a=np.array(r["a"])
    d=a-b["a"]
    start=np.eye(4)
    p,q=goals(start,a),goals(start,b["a"])
    return dict(pair=b["key"]+"-"+r["key"],seed=r["seed"],
        bins=int(np.count_nonzero(np.subtract(b["bins"],r["bins"]))),
        tokens=int(np.count_nonzero(np.subtract(b["tokens"],r["tokens"]))),
        mask=int(np.count_nonzero(np.not_equal(b["mask"],r["mask"]))),
        raw=norm(np.subtract(b["raw"],r["raw"])),decoded=norm(d),
        first_mm=1000*pose_error(p[0],q[0])[0],first_deg=np.degrees(pose_error(p[0],q[0])[1]),
        grip=norm(d[:,6]),channels=norm(d,axis=0).tolist(),
        path_mm=[pose_error(x,y)[0]*1000 for x,y in zip(p,q)],
        path_deg=[np.degrees(pose_error(x,y)[1]) for x,y in zip(p,q)])


def review(tr,p,row,mode):
    start=tr.fk(p)
    bounds=np.array(row["bounds"])
    scale=(bounds[1,:3]-bounds[0,:3])/.2 if mode=="E" else np.ones(3)
    targets=goals(start,row["a"])
    mapped=[]
    prev=start
    q=tr.q(p)
    details=[]
    last=p.copy()
    prefix=0
    for i,a in enumerate(row["a"]):
        delta=interpret_step(a,i)
        dp,dR=inverse_step(prev,np.array(delta.translation_source_base_m),
            Rotation.from_rotvec(delta.axis_angle_source_base_rad).as_matrix(),np.eye(4),np.eye(4),scale)
        target=prev.copy()
        target[:3,3]+=dp
        target[:3,:3]=dR@prev[:3,:3]
        mapped.append(target)
        sol=tr.ik.solve(target,q)
        item=dict(i=i+1,native=a,clipped=delta.clipped_arm_input,grip=delta.gripper.intent,
                  mm=dp*1000,rotation_deg=np.degrees(Rotation.from_matrix(dR).as_rotvec()),
                  angle_deg=np.degrees(Rotation.from_matrix(dR).magnitude()),
                  goal_mm=target[:3,3]*1000,source_mm=targets[i][:3,3]*1000,
                  ik_error_mm=sol.position_residual_m*1000,ik_error_deg=np.degrees(sol.orientation_residual_rad),
                  ik=sol.accepted,reason=sol.failure_reason,pulse=None)
        if sol.accepted:
            q=np.array(sol.q_rad)
            try:
                t=tr.a.encode([q],names=NAMES,units="absolute_rad",model_sha=URDF)[0]
                actual=tr.fk(t)
                item.update(pulse=t.tolist(),fk_mm=actual[:3,3]*1000)
                if not strict(pose_error(target,actual)):
                    raise ValueError("quantized_fk")
                if prefix==i:
                    review_path(tr,last,t,REGION)
                    last[:5]=t
                    prefix+=1
            except ValueError as exc:
                item["reason"]=str(exc)
        item["in_prefix"]=prefix==i+1
        details.append(item)
        prev=target
    result=plan(tr,p,mapped)
    return dict(mode=mode,seed=row["seed"],input=row["key"],state=row["state"],
                bins=row["bins"],outside=int(sum(row["outside"])),norm=row["normalized"],
                length=sum(norm(s["mm"]) for s in details),offset=(prev[:3,3]-start[:3,3])*1000,
                rotation=np.degrees(pose_error(start,prev)[1]),H=result["H"],prefix=prefix,
                reason=details[prefix]["reason"] if prefix<10 else None,steps=details)


def dump(path,obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False,default=lambda x:x.tolist())+"\n")


def run(tr,w,out):
    out.mkdir(parents=True,exist_ok=True)
    body=(w/"request.json").read_bytes()
    obs=json.loads(body)
    p=np.array(obs["conversion_evidence"]["raw_pulses"])
    start=tr.fk(p)
    np.testing.assert_allclose(tr.q(p),obs["joints"]["positions"])
    groups={}
    for flag in ("false","true"):
        for line in (w/(flag+".jsonl")).read_text().splitlines():
            r=json.loads(line)
            key=r["key"],r["seed"]
            assert key not in groups and r["sha"]==sha256(body).hexdigest() and r["id"]==obs["request_id"]
            assert r["pulse"]==p.tolist() and r["prompt"]==obs["instruction"] and not r["execution_allowed"]
            assert r["openpi"]==REV and r["stats"]==STATS and r["enabled"]==(flag=="true")
            assert r["noise_sha"]==sha256(noise(r["seed"])).hexdigest()
            np.testing.assert_allclose(r["original"],state(start),atol=1e-7)
            for k,shape in [("a",(10,7)),("raw",(10,32))]:
                assert np.shape(r[k])==shape and np.isfinite(r[k]).all()
            groups[key]=r
    assert len({(v["git"],v["vocab"]) for v in groups.values()})==1
    diffs=[paired(groups[b,s],groups[r,s]) for b,r in PAIRS for s in SEEDS]
    actions=[]
    for k,mode in [("G0","False"),("G1","FalseMapped"),("G2","TrueZero"),("G3","A"),("B","B"),("C","C"),("D","D"),("C","E")]:
        if (k,7) not in groups:
            continue
        for seed in SEEDS:
            actions.append(review(tr,p,groups[k,seed],mode))
    summary=dict(pulse=p.tolist(),joint_rad=tr.q(p),start_fk=start,gripper=obs["gripper"]["position"],
                 instruction=obs["instruction"],observation_id=obs["request_id"],pairs=diffs,
                 inputs={k:{name:r[name] for name in ("state","normalized","bins","length","changes")}
                         for (k,s),r in groups.items() if s==7},
                 runtime=[dict(group=k,seed=s,ms=r["ms"]) for (k,s),r in groups.items()],
                 noise_variation={k:[norm(np.subtract(groups[k,s]["a"],groups[k,u]["a"]))
                    for s,u in [(7,19),(7,41),(19,41)]] for k in ("G0","G1","G2","G3","G4","G5","G6")})
    dump(out/"comparison.json",summary)
    dump(out/"review.json",actions)
    with (out/"steps.csv").open("w",newline="") as f:
        writer=csv.writer(f,lineterminator="\n")
        writer.writerow(["mode","seed","step","x","y","z","rx","ry","rz","g","dx_mm","dy_mm","dz_mm",
            "rx_deg","ry_deg","rz_deg","ik","residual_mm","residual_deg","pulse","prefix","failure"])
        for a in actions:
            for s in a["steps"]:
                writer.writerow([a["mode"],a["seed"],s["i"],*s["native"],*s["mm"],*s["rotation_deg"],
                     s["ik"],s["ik_error_mm"],s["ik_error_deg"],s["pulse"],s["in_prefix"],s["reason"]])


if __name__=="__main__":
    import sys
    from deployment.local.analyze_phase12_drift import rig
    run(rig(),*map(Path,sys.argv[1:]))
