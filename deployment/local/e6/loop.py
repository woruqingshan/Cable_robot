"""Supervised E6 loop, one new real request per decision. No replay interface."""
import json
from hashlib import sha256
from pathlib import Path
import sys
import time
from urllib.request import Request, urlopen

import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import review_path

from workspace_analysis.retargeting.source_action import interpret_step
from .inputs import inverse_step, noise
from .run import REV, STATS


def region_for(tr):
    """Use actual device/config limits, keeping the existing XYZ envelope."""
    limits = np.column_stack((np.ceil(tr.a.low), np.floor(tr.a.high))).astype(int)
    return dict(arm_pulse=limits.tolist(), xyz_mm=[[110,172],[-14,16],[296,364]])


def save(path,data):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data,allow_nan=False,default=lambda x:x.tolist()))
    tmp.replace(path)


def infer(folder):
    from deployment.local.phase18_live import compact
    body=compact((folder/"request.json").read_bytes())
    (folder/"wire.json").write_bytes(body)
    obs=json.loads(body)
    fk=(folder/"fk.json").read_text()
    digest=sha256(body+fk.encode()).hexdigest()
    req=Request("http://127.0.0.1:19854/v1/inspect",data=body,headers={
        "Content-Type":"application/json","X-Digest":digest,"X-FK":fk})
    before=time.monotonic()
    with urlopen(req,timeout=130) as resp:
        r=json.load(resp)
    r["rtt"]=time.monotonic()-before
    require(r["digest"]==digest and r["id"]==obs["request_id"] and r["pulse"]==obs["conversion_evidence"]["raw_pulses"]
            and r["fk"]==json.loads(fk) and r["images"]=={a["camera_id"]:[a["width"],a["height"],a["sha256"]] for a in obs["images"]}
            and r["model"]=="pi05_libero" and r["enabled"] and r["adapter"]=="E" and r["seed"]==7
            and r["noise_sha"]==sha256(noise(7)).hexdigest() and r["openpi"]==REV and r["stats"]==STATS
            and np.shape(r["a"])==(10,7) and np.isfinite(r["a"]).all(),"inference identity")
    save(folder/"reply.json",r)
    return r


def adapt(r):
    pose=np.array(r["fk"])
    result=[]
    for i,a in enumerate(r["a"]):
        delta=interpret_step(a,i)
        dp,R=inverse_step(pose,np.array(delta.translation_source_base_m),
            Rotation.from_rotvec(delta.axis_angle_source_base_rad).as_matrix(),np.eye(4),np.eye(4),r["scale"])
        pose[:3,3]+=dp
        pose[:3,:3]=R@pose[:3,:3]
        result.append(dict(mm=(1000*dp).tolist(),deg=np.degrees(Rotation.from_matrix(R).as_rotvec()).tolist(),
                           xyz=(1000*pose[:3,3]).tolist(),grip="hold"))
    return result


def candidate(tr,r, *, record=None):
    step=adapt(r)[0]
    p=np.array(r["pulse"])
    goal=tr.fk(p).copy()
    goal[:3,3]+=np.array(step["mm"])/1000
    goal[:3,:3]=Rotation.from_rotvec(np.radians(step["deg"])).as_matrix()@goal[:3,:3]
    row=tr.solve(p,goal)
    if record is not None:
        save(record,row)
    review_path(tr,p,np.array(row["pulse"]),region_for(tr))
    return row


def preview(root):
    from .observe import main
    from deployment.local.analyze_phase12_drift import rig
    main(root)
    r=infer(root)
    print("CANDIDATE",r["id"],r["pulse"],r["state"],r["a"][0],adapt(r)[0],r["ms"],r["rtt"])
    row=candidate(rig(),r)
    save(root/"plan.json",row)
    print("IK",row["pulse"],row["rounded_error"])


if __name__=="__main__":
    preview(Path(sys.argv[1]))
