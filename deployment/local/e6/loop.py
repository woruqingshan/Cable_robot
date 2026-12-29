"""Supervised E6 loop, one new real request per decision. No replay interface."""
import json
from hashlib import sha256
from pathlib import Path
import sys
import time
from http.client import HTTPConnection
import zlib
from . import settings as cfg

import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import review_path

from workspace_analysis.retargeting.source_action import interpret_step
from .inputs import inverse_step, noise
from .run import REV, STATS


def region_for(tr,c=None):
    """Use actual device/config limits, with the resolved session workspace."""
    limits = np.column_stack((np.ceil(tr.a.low), np.floor(tr.a.high))).astype(int)
    w=(c or cfg.load())["workspace"]
    require(w["xyz_mm"] is not None,"resolve workspace first")
    return dict(arm_pulse=limits.tolist(), xyz_mm=w["xyz_mm"])


def save(path,data):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data,allow_nan=False,default=lambda x:x.tolist()))
    tmp.replace(path)


def infer(folder,c,reference):
    from deployment.local.phase18_live import compact
    start=time.monotonic()
    body=compact((folder/"request.json").read_bytes())
    pre=time.monotonic()
    obs=json.loads(body)
    fk=json.loads((folder/"fk.json").read_bytes())
    run=folder.parent.name
    packet=zlib.compress(cfg.canonical(dict(run=run,config=c,reference=reference,fk=fk))+b"\n"+body,1)
    digest=sha256(packet).hexdigest()
    conn=HTTPConnection(c["network"]["endpoint"].split("//")[1],timeout=c["network"]["timeout_s"])
    before=time.monotonic()
    try:
        conn.request("POST","/v12",packet,{"X-Digest":digest})
        sent=time.monotonic()
        reply=conn.getresponse()
        first=time.monotonic()
        r=json.load(reply)
        require(reply.status==200,r.get("error","cloud error"))
    finally:
        conn.close()
    end=time.monotonic()
    r["rtt"]=end-before
    r["timing"].update(preprocess=pre-start,serialize=before-pre,send=sent-before,
        response_read=end-first,transport_residual=end-before-r["timing"]["server"],bytes=len(packet))
    seed=c["model"]["seed"]
    require(r["digest"]==digest and r["id"]==obs["request_id"] and r["pulse"]==obs["conversion_evidence"]["raw_pulses"]
            and r["fk"]==fk and r["images"]=={a["camera_id"]:[a["width"],a["height"],a["sha256"]] for a in obs["images"]}
            and r["model"]==c["model"]["name"] and r["enabled"] is c["model"]["state_enabled"]
            and r["adapter"]==c["state"]["adapter"] and r["action_adapter"]==c["action"]["adapter"]
            and r["seed"]==seed and r["prompt"]==c["experiment"]["prompt"] and r["run"]==run
            and r["id_digest"]==cfg.digest([c,reference]) and r["reference"]==reference
            and r["noise_sha"]==sha256(noise(seed)).hexdigest() and r["openpi"]==REV and r["stats"]==STATS
            and np.shape(r["a"])==(10,7) and np.isfinite(r["a"]).all(),"inference identity")
    (folder/"wire.json").write_bytes(body)
    save(folder/"reply.json",r)
    return r


def adapt(r):
    pose=np.array(r["fk"])
    result=[]
    for i,a in enumerate(r["a"]):
        delta=interpret_step(a,i)
        dp,R=inverse_step(pose,np.array(delta.translation_source_base_m),
            Rotation.from_rotvec(delta.axis_angle_source_base_rad).as_matrix(),np.array(r.get("base",np.eye(4))),np.array(r.get("tool",np.eye(4))),r["scale"])
        pose[:3,3]+=dp
        pose[:3,:3]=R@pose[:3,:3]
        result.append(dict(mm=(1000*dp).tolist(),deg=np.degrees(Rotation.from_matrix(R).as_rotvec()).tolist(),
                           xyz=(1000*pose[:3,3]).tolist(),grip="hold",intent=delta.gripper.intent))
    return result


def candidate(tr,r, *, record=None,c=None,step=None):
    step=step or adapt(r)[0]
    p=np.array(r["pulse"])
    goal=tr.fk(p).copy()
    goal[:3,3]+=np.array(step["mm"])/1000
    goal[:3,:3]=Rotation.from_rotvec(np.radians(step["deg"])).as_matrix()@goal[:3,:3]
    row=tr.solve(p,goal)
    if record is not None:
        save(record,row)
    review_path(tr,p,np.array(row["pulse"]),region_for(tr,c))
    return row
