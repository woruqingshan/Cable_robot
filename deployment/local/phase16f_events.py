"""Read immutable matched rows, optical observations and diagnostic bus JSONL."""
import csv
import hashlib
import json
from pathlib import Path
import numpy as np


def save(path, data):
    path.write_text(json.dumps(data,ensure_ascii=False,allow_nan=False,indent=2)+"\n")


def table(path, rows):
    with path.open("w",newline="") as f:
        if rows:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)


def history(path):
    meta={"volt":[], "frames":[], "errors":[], "status":[], "failures":[],
          "sha256":hashlib.sha256(path.read_bytes()).hexdigest()}
    rows=[]
    if path.suffix==".json":
        d=json.loads(path.read_text())
        meta.update(original=d.get("error"), windows=[len(w["rows"]) for w in d["windows"]],
                    optical=d.get("optical"))
        rows=[r for w in d["windows"] for r in w["rows"]]
    else:
        with path.open() as f:
            for line in f:
                x=json.loads(line)
                if isinstance(x,list):
                    t,k,v=x
                    if k=="pulse":
                        rows.append(v)
                    if k=="status":
                        meta["status"].append(v["collector"])
                        for event in v.get("recent_communication_events",[]):
                            fault=[event.get("read_started_at_ns"),event.get("error")]
                            if fault not in meta["errors"]:
                                meta["errors"].append(fault)
                    if k=="servo" and v.get("voltage"):
                        meta["volt"].append([(t+v["sent"]*1e9)/2,v["id"],v["voltage"][0]])
                elif x.get("kind")=="pulse":
                    rows.append(x["row"])
                elif x.get("kind")=="frame" and (x.get("point") or {}).get("xyz"):
                    meta["frames"].append([x["t"],*x["point"]["uv"],*x["point"]["xyz"]])
                elif x.get("kind")=="error":
                    meta["errors"].append([x["t"],x["error"]])
                elif x.get("event")=="matched_feedback":
                    rows.append(x["raw"])
                elif x.get("event")=="failure":
                    meta["failures"].append(x["detail"])
    return np.array(rows,dtype=np.int64),meta


def events(name,r,meta,frames):
    """Retrospective labels describe waveform, not independently proven causes."""
    p=r[:,3:]
    b=np.median(p[:11],axis=0)
    d=abs(p-b)
    bad=d>3
    gaps=np.r_[False,(np.diff(r[:,0])!=1)|(np.diff(r[:,2])>500_000_000)|
                (r[1:,1]<=r[:-1,2])] | (r[:,2]-r[:,1]>500_000_000)
    out=[]
    for j in (0,2,3):
        adjacent=np.r_[0,np.diff(p[:,j])]
        marks=bad[:,j] | gaps
        marks |= (abs(adjacent)>3) & ~np.r_[False,bad[:-1,j]]
        for i in np.flatnonzero(marks):
            if i and marks[i-1] and not gaps[i]:
                continue
            end=i
            while end+1<len(r) and marks[end+1] and not gaps[end+1]:
                end+=1
            peak=i+int(np.argmax(d[i:end+1,j]))
            t=int(r[peak,2])
            before=p[max(0,peak-6):peak+1,j]
            med=np.median(before)
            a=max(0,i-2)
            c=min(len(r),end+3)
            recovery=next((k for k in range(end+1,min(len(p),end+11)) if d[k,j]<=2),None)
            label="Insufficient Evidence"
            if gaps[a:c].any():
                label="Communication/Timing Fault"
            elif end-i>=2 and np.all(bad[i:end+1,j]):
                label="Sustained Position Deviation"
            elif i>0 and recovery is not None:
                if marks[a:c].sum()>1 or (bad[i,j] and bad[a:c].sum()>1):
                    label="Short Clustered Anomaly"
                elif recovery==i+1 and d[i-1,j]<=2 and bad[i,j]:
                    label="Isolated Readout Spike"
            vision={}
            if len(frames):
                u,v=np.searchsorted(frames[:,0],[t-450e6,t+450e6])
                f=frames[u:v]
                if len(f)>=2:
                    vision=dict(n=len(f),gap_ms=round(float(max(np.diff(f[:,0]))/1e6),2),
                                px=round(float(np.linalg.norm(np.ptp(f[:,1:3],axis=0))),3),
                                depth_mm=float(np.ptp(f[:,5])),nearest_ms=round(float(min(abs(f[:,0]-t))/1e6),2))
                    if vision["px"]>.3 and not gaps[a:c].any():
                        label="Possible Physical Motion"
            volt=min((x for x in meta["volt"] if x[1]==j+1),key=lambda x:abs(x[0]-t),default=None)
            if volt and abs(volt[0]-t)>150e6:
                volt=None
            out.append(dict(run=name,seq=int(r[peak,0]),stamp_ns=t,joint=j+1,
                baseline=b[j],pulse=p[peak,j],delta=adjacent[peak],offset=p[peak,j]-b[j],
                length=end-i+1,nearby_channels="|".join(str(x+1) for x in np.flatnonzero(bad[a:c].any(0))),over3_samples=int(bad[i:end+1,j].sum()),
                recovery_ms=None if recovery is None else (r[recovery,2]-r[i,2])/1e6,
                med5=np.median(before[-5:]),med7=med,mad7=np.median(abs(before-med)),
                drift31=np.median(p[max(0,peak-30):peak+1,j])-b[j],
                recent_hits=int(bad[max(0,peak-599):peak+1].any(1).sum()),
                recent_n=min(600,peak+1),dt_ms=None if not peak else (t-r[peak-1,2])/1e6,
                category=label,truth="UNCONFIRMED",voltage=None if not volt else volt[2],
                voltage_offset_ms=None if not volt else round((volt[0]-t)/1e6,2),
                optical_n=vision.get("n",0),max_gap_ms=vision.get("gap_ms"),
                nearest_ms=vision.get("nearest_ms"),uv_span_px=vision.get("px"),
                depth_span_mm=vision.get("depth_mm")))
    return sorted(out,key=lambda e:e["stamp_ns"])


def catalog(source):
    root=Path(source)
    spec=json.loads((root/"sources.json").read_text())
    frame_cache={}
    for name,(file,optical) in spec.items():
        rows,meta=history(root/file)
        frames=meta["frames"]
        if optical:
            if optical not in frame_cache:
                _,o=history(root/optical)
                frame_cache[optical]=(np.asarray(o["frames"]),o["sha256"])
            frames,meta["vision_sha256"]=frame_cache[optical]
        yield name,rows,meta,np.asarray(frames)


if __name__=="__main__":
    import sys
    reports={}
    all_events=[]
    for name,r,m,f in catalog(sys.argv[1]):
        assert len(r)>11
        labels=events(name,r,m,f)
        print(name,len(r),len(labels),m["errors"][:1])
        all_events.extend(labels)
        reports[name]=dict(groups=len(r),events=len(labels),sha=m["sha256"],
                           gaps=int((np.diff(r[:,0])!=1).sum()),errors=m["errors"],
                           failures=m["failures"],original=m.get("original"))
    table(Path(sys.argv[2])/"events.csv",all_events)
    save(Path(sys.argv[2])/"sources.json",reports)
