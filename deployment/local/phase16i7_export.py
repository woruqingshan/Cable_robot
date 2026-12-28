"""Export numeric I7 observations. Images and timing provenance stay private."""
import hashlib
import json
from pathlib import Path

import numpy as np
from deployment.local.phase16i6_analysis import encode, summarize
from deployment.local.phase16i7_batch import matrix
from deployment.local.phase16i7_data import analyze_stroke, records
from deployment.local.phase1_supervised import require


def dump(path, data):
    path.write_text(json.dumps(data,default=encode,indent=2,allow_nan=False)+"\n")


def export(tr, root, public, private):
    public.mkdir(exist_ok=True,parents=True)
    private.mkdir(exist_ok=True,parents=True)
    probe=np.array(records(root/"probe",0))
    tags=records(root/"tag.jsonl",0)
    states=[]
    rows=[]
    for spec in matrix():
        n=spec["label"]
        folder=root/n
        status=root/(n+"-status.json")
        if not status.exists():
            continue
        row=json.loads(status.read_text())
        rows.append(row)
        ev=records(folder/"events.jsonl",0)
        get=lambda name: next(e for e in ev if e["event"]==name)
        row.update(git=get("identity")["git"],driver="1208 enhanced")
        require(sum(e["event"]=="published" for e in ev)==row["published"],"publish count")
        if not row["published"]:
            continue
        m=analyze_stroke(tr,root,n,private/"metrics")
        t=get("published")["sent_ns"]
        s=get("settled")["mono_ns"]
        plan=get("validated")["plan"]
        require(np.array_equal(m["start"],plan["start"]),"start")
        data=probe[(probe[:,3]>=t-2e9)&(probe[:,3]<=s+3e9)]
        late=data[(data[:,3]>s+5e8)&(data[:,3]<=s+1.8e9)]
        end=np.rint(np.median(late[:,4:],axis=0)).astype(int)
        require(np.array_equal(end,m["end"]),"endpoint")
        p,q,g=map(np.array,(plan["start"],plan["pulse"],plan["goal"]))
        a=summarize(tr,p,q,g,end)
        norm=np.linalg.norm
        axis=a["cmd"]/norm(a["cmd"])
        v=a["fb"]
        d=norm(v)
        frames=[r for r in tags if t-2e9<=r["t"]<=s+2e9]
        images=[r for r in frames if (root/(str(r["t"])+".png")).is_file()]
        optical=[r["tag"][0] for r in frames if len(r["tag"])==1]
        valid=lambda x:x["front"] and x["id"]==0 and not x["ambiguous"] and x["rms_px"]<.5 and min(x["edges_px"])>20
        dynamic=[r for r in frames if t<=r["t"]<=s]
        fk=tr.ik.tcp(np.array(plan["target_rad"]))
        row.update(a,end=end,goal=q,command=norm(a["cmd"]),quantized=norm(a["ik"]),fk=d,
                   off_axis=norm(v-axis*(axis@v)),angle=float(np.degrees(np.arccos(np.clip(axis@v/d,-1,1)))) if d else None,
                   ik_mm=1000*plan["ik_error"][0],ik_deg=np.degrees(plan["ik_error"][1]),
                   quantization_mm=norm((fk-plan["rounded_fk"])[:3,3])*1000,
                   tracking_mm=norm((tr.fk(end)-plan["rounded_fk"])[:3,3])*1000,
                   settled_s=(s-t)/1e9,online=get("settled")["actual"],verdict=get("settled")["state"],
                   frames=len(frames),png=len(images),detected=len(optical),
                   dynamic_valid=sum(len(r["tag"])==1 and valid(r["tag"][0]) for r in dynamic),
                   dynamic_total=len(dynamic),dynamic_ok=m["quality"]=="dynamic_and_endpoints",
                   rms_px=np.median([x["rms_px"] for x in optical]) if optical else None,
                   endpoint_ok=m["quality"]!="insufficient",gap_count=int(sum(np.diff(data[:,1])!=1)),
                   path=[(tr.fk(x[4:])[:3,3]-tr.fk(p)[:3,3])*1000 for x in data if t<=x[3]<=s],
                   settled_window=late[:,4:].tolist(),start_xyz=tr.fk(p)[:3,3]*1000,
                   end_xyz=tr.fk(end)[:3,3]*1000,end_R=tr.fk(end)[:3,:3],target_xyz=g[:3,3]*1000,
                   time_utc=__import__("datetime").datetime.fromtimestamp(get("published")["wall_ns"]/1e9,
                        __import__("datetime").timezone.utc).isoformat())
        if "lengths" in m:
            row.update(tag=m["lengths"][3],tag_deg=m["tag_deg"],noise=m["noise95"],
                       tag0=m["tag0"],tag1=m["tag1"],tag_R=m["R1"],kept=m["frames"])
        else:
            row.update(measurement_error=m["measurement_error"])
        # Locate an actual recorded image in the late endpoint, never synthesize one.
        candidates=[r for r in images if s+5e8<r["t"]<=s+1.8e9]
        if not candidates:
            continue
        frame=min(candidates,key=lambda r:abs(r["t"]-s-1e9))
        sample=min(late,key=lambda x:abs(x[3]-frame["t"]))
        pair={"environment":dict(received_ns=frame["t"],camera_ns=frame["stamp"],path=str(frame["t"])+".png")}
        snap=folder/"snapshot.json"
        if snap.exists():
            rec=json.loads(snap.read_text())
            pair={k:dict(r,path=n+"/"+k+".png") for k,r in rec["images"].items()}
            sample=min(probe,key=lambda x:abs(x[3]-np.mean([r["received_ns"] for r in pair.values()])))
        for r in pair.values():
            r.update(delta_ms=(r["received_ns"]-sample[3])/1e6,
                     sha256=hashlib.sha256((root/r["path"]).read_bytes()).hexdigest())
        u=sample[4:]
        span=(max([sample[3]]+[r["received_ns"] for r in pair.values()])-
              min([sample[2]]+[r["received_ns"] for r in pair.values()]))/1e6
        age=(sample[3]-s)/1e9
        states.append(dict(id=n,configuration="-".join(map(str,u)),pulse=u,angle=tr.q(u),
                           gripper=int(u[5]),fk=tr.fk(u),images=pair,feedback_ns=sample[2:4],
                           last_action=v,age_s=age,span_ms=span,dual=len(pair)==2,
                           synchronized=len(pair)==2 and span<=50 and 0<=age<=2))
        row.update(state_span_ms=span,state_age_s=age,state_dual=len(pair)==2,
                   state_sync=states[-1]["synchronized"],state_pulses=u)
    dump(public/"observations.json",rows)
    dump(private/"states.json",states)
    print(len(rows),len(states),len(set(r["configuration"] for r in states)),
          len(set(im["sha256"] for r in states for im in r["images"].values())))


if __name__=="__main__":
    import sys
    from deployment.local.analyze_phase12_drift import rig
    export(rig(),*map(Path,sys.argv[1:]))
