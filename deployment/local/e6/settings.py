"""Shared experiment schema. Hardware limits are never supplied by the experiment."""
from pathlib import Path
import json
import hashlib
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from .inputs import state, relative, mapping, workspace

DEFAULT=Path(__file__).resolve().parents[2]/"config/vla_experiment.yaml"


def load(path=DEFAULT):
    return yaml.safe_load(Path(path).read_text())


def canonical(obj):
    return json.dumps(obj,sort_keys=True,allow_nan=False,separators=(",",":")).encode()


def digest(obj):
    return hashlib.sha256(canonical(obj)).hexdigest()


def check(ok,msg):
    if not ok:
        raise ValueError(msg)


def validate(c):
    schema=load()
    check(set(c)==set(schema) and all(set(c[k])==set(v) for k,v in schema.items()),"configuration fields")
    m,s,a,g=c["model"],c["state"],c["action"],c["gripper"]
    check(m["name"]=="pi05_libero" and type(m["state_enabled"]) is bool and
          type(m["seed"]) is int and m["seed"]>=0,"model")
    check(c["hardware"]==dict(driver="1208",limits="device_and_urdf"),"hardware")
    check(all(c["observation"][k] is True for k in ("environment_camera","wrist_camera","real_joint_feedback"))
          and all(v is True for v in c["logging"].values()),"dual views, real feedback and full audit required")
    check(s["adapter"] in list("ABCDE") and a["adapter"] in list("ABCDE") and
          a["prediction_horizon"]==10 and type(a["execution_horizon"]) is int and 1<=a["execution_horizon"]<=a["prediction_horizon"],"adapter or horizon")
    check(c["experiment"]["candidate_policy"] in ("reobserve","stop") and
          c["experiment"]["geometry_policy"] in ("observe_only","stop"),"termination policy")
    check(s["reference_mode"] in ("session_initial","fixed_reference","task_reference"),"reference mode")
    check(a["gripper_mode"] in ("hold","binary") and type(g["calibrated"]) is bool,"gripper")
    if g["calibrated"]:
        check(all(type(g[k]) is int and 0<=g[k]<=1000 for k in ("closed_pulse","open_pulse"))
              and g["closed_pulse"]!=g["open_pulse"] and 0<=g["closed_gap_mm"]<g["open_gap_mm"],"gripper measurements")
    check(g["calibrated"] or a["gripper_mode"]=="hold","binary requires measured endpoints")
    w=c["workspace"]
    check(w["mode"] in ("precision","exploration","rj45_task") and w["center_mode"]=="run_initial_fk","workspace mode")
    check(c["observation"]["collector_lifetime"]=="session","collector lifetime")
    if w["xyz_mm"] is not None:
        box=np.asarray(w["xyz_mm"],float)
        check(box.shape==(3,2) and np.all(box[:,0]<box[:,1]),"resolved box")
    h=np.asarray(s["workspace_half_extent_m"],float)
    R=np.asarray(c["calibration"]["source_from_base_rotation"],float)
    check(h.shape==(3,) and np.all(h>0),"workspace")
    check(R.shape==(3,3) and np.allclose(R.T@R,np.eye(3)) and np.isclose(np.linalg.det(R),1),"proper rotation")
    check(c["network"]["transport"]=="ssh" and c["network"]["endpoint"]=="http://127.0.0.1:19854","loopback endpoint")
    for k in ("cycles","preview_cycles"):
        check(type(c["experiment"][k]) is int and c["experiment"][k]>0,k)
    check(c["experiment"]["prompt"].strip(),"prompt")
    for group in ("experiment","observation","motion","network"):
        for k,v in c[group].items():
            if k.endswith("_s") or group=="motion":
                check(type(v) in (float,int) and v>=0 and (v>0 or k=="max_start_delta_pulse"),k)
    canonical(c)
    return c


def fingers(g,p):
    if not g["calibrated"]:
        return [0.,0.]
    u=np.clip((p-g["closed_pulse"])/(g["open_pulse"]-g["closed_pulse"]),0,1)
    return [.04*u,-.04*u]


def grip_target(c,value):
    if c["action"]["gripper_mode"]=="hold" or value==0:
        return None
    g=c["gripper"]
    check(g["calibrated"],"unverified gripper")
    return g["closed_pulse" if value>0 else "open_pulse"]


def convert(c,fk,ref,bounds,pulse):
    j=np.asarray(ref["reference_pose"],float)
    check(j.shape==(4,4) and ref["reference_frame"]=="base_link" and ref["reference_timestamp"] and
          ref["reference_source"] and np.allclose(j[3],[0,0,0,1]) and
          np.allclose(j[:3,:3].T@j[:3,:3],np.eye(3)) and np.isclose(np.linalg.det(j[:3,:3]),1),"reference pose")
    mid=bounds.mean(0)
    l=np.eye(4)
    l[:3,3]=mid[:3]
    l[:3,:3]=Rotation.from_rotvec(mid[3:6]).as_matrix()
    R=np.array(c["calibration"]["source_from_base_rotation"])
    base,tool=relative(j,l,R)
    h=np.asarray(c["state"]["workspace_half_extent_m"])
    scale=(bounds[1,:3]-bounds[0,:3])/(2*h)
    def frame(k):
        b=np.eye(4)
        if k in ("B","D"):
            b=base
        elif k in ("C","E"):
            b[:3,:3]=R
            b[:3,3]=j[:3,3]-R@j[:3,3]
        return b,tool if k=="D" else np.eye(4)
    k=c["state"]["adapter"]
    pose=mapping(fk,*frame(k))
    if k in ("C","E"):
        pose=workspace(pose,j[:3,3]+np.array([-h,h]),bounds[:,:3])
    ak=c["action"]["adapter"]
    b,t=frame(ak)
    return state(pose,fingers(c["gripper"],pulse)),dict(base=b.tolist(),tool=t.tolist(),
        scale=(scale if ak=="E" else np.ones(3)).tolist(),workspace_scale=scale.tolist())

def site_override(c, mode, full, bounds):
    w=c["workspace"]
    if full or bounds is not None:
        check(w["mode"]=="exploration","site override requires exploration")
    if full:
        check(mode=="preview" and bounds is None,"full cube is preview-only")
        print("Read-only cube preview. Ignoring site_mm for this preview:",w["site_mm"])
        w["site_mm"]=None
    elif bounds is not None:
        check(mode in ("config","preview","run","recover-b"),"unexpected site override")
        site=np.asarray(bounds,float).reshape(3,2)
        check(np.isfinite(site).all() and np.all(site[:,0]<site[:,1]),"site min/max in base_link mm")
        w["site_mm"]=site.tolist()


def resolve(c,center,live):
    w=c["workspace"]
    mode=w["mode"]
    center=np.asarray(center,float)
    if mode=="exploration":
        half=np.asarray(w["half_extent_mm"],float)
        check(half.shape==(3,) and np.all((half>0)&(half<=300)),"exploration half extent")
        requested=np.column_stack([center-half,center+half])
        check(not live or w["site_mm"] is not None,"set site_mm after reviewing full-arm clearance")
        box=requested.copy()
        if w["site_mm"] is not None:
            site=np.asarray(w["site_mm"],float)
            check(site.shape==(3,2) and np.isfinite(site).all(),"site bounds")
            box[:,0]=np.maximum(box[:,0],site[:,0])
            box[:,1]=np.minimum(box[:,1],site[:,1])
        if live:
            check(type(w["chassis_margin_mm"]) in (int,float) and w["chassis_margin_mm"]>=0,"chassis clearance")
    else:
        requested=box=np.asarray(w[mode],float)
    check(box.shape==(3,2) and np.isfinite(box).all() and np.all(box[:,0]<box[:,1]),"invalid or unset workspace")
    if live:
        check(np.all((center>=box[:,0])&(center<=box[:,1])),"initial FK outside site")
    w.update(center_mm=center.tolist(),requested_mm=requested.tolist(),xyz_mm=box.tolist())
    return dict(requested_mm=requested.tolist(),site_mm=w.get("site_mm") if mode=="exploration" else None,
                effective_mm=box.tolist(),trimmed_mm=np.abs(box-requested).tolist(),
                travel_from_start_mm=np.column_stack((center-box[:,0],box[:,1]-center)).tolist())
