"""Summarize resting telemetry and diagnose window rejections without authorizing motion."""
import json
from pathlib import Path
import sys

import numpy as np


def density(p,baseline):
    err=abs(p-baseline)
    hits=(err>3).any(1)
    counts=np.convolve(hits,np.ones(600,dtype=int),"valid")
    i=int(np.argmax(counts))
    return dict(first=i,last=i+599,count=int(counts[i]),
                by_joint=(err[i:i+600]>3).sum(axis=0).tolist())


def voltage_summary(data):
    rows=np.asarray([v for _,k,v in data if k=="pulse"])
    result={}
    for sid in range(1,5):
        samples=[(v["sent"]*1e9,t,v["voltage"][0]) for t,k,v in data
                 if k=="servo" and v["id"]==sid and v.get("voltage")]
        if not samples:
            continue
        start,end,vin=np.array(samples).T
        t=(start+end)/2
        p=rows[:,2+sid]
        jumps=np.flatnonzero(abs(p-np.median(p))>3)
        matches=[]
        for i in jumps:
            ts=rows[i,2]
            j=int(np.argmin(abs(t-ts)))
            if abs(t[j]-ts)<=150e6:
                matches.append(dict(sequence=int(rows[i,0]),pulse=int(p[i]),
                                    voltage_raw=int(vin[j]),offset_ms=round((t[j]-ts)/1e6,2)))
        result[sid]=dict(n=len(t),raw_range=[int(min(vin)),int(max(vin))],
                         median=float(np.median(vin)),max_request_ms=max(end-start)/1e6,
                         median_interval_s=float(np.median(np.diff(t))/1e9) if len(t)>1 else None,
                         excursions=len(jumps),within_150ms=matches)
    return result
def summarize(data):
    def take(key):
        return [v for t,k,v in data if k==key]
    rows=np.asarray(take("pulse"))
    p=rows[:,3:]
    status=take("status")
    assert data[-1][1]=="complete" and len(rows)>=1200 and status
    temperatures={}
    for j in range(1,5):
        obs=[v for v in take("servo") if v["id"]==j]
        temp=[x["temp"][0] for x in obs]
        temperatures[j]=dict(samples=len(temp),first=temp[0],last=temp[-1],
                             range=[min(temp),max(temp)],configured_max=obs[0]["max_temp"],
                             voltage_limits=obs[0]["limit"])
    bat=take("battery")
    return dict(groups=len(p),duration_s=(rows[-1,2]-rows[0,2])/1e9,
                gaps=int(np.count_nonzero(np.diff(rows[:,0])!=1)),
                max_interval_ms=np.diff(rows[:,2]).max()/1e6,
                transaction_p95_ms=float(np.percentile(rows[:,2]-rows[:,1],95))/1e6,
                first=status[0]["collector"],last=status[-1]["collector"],
                battery_raw=[min(bat),float(np.median(bat)),max(bat)],battery_samples=len(bat),
                temperatures=temperatures,pulse_median=np.median(p,axis=0).tolist(),
                pulse_min=p.min(0).tolist(),pulse_max=p.max(0).tolist(),
                adjacent_gt3=(abs(np.diff(p,axis=0))>3).sum(axis=0).tolist(),
                peak_window=density(p,np.median(p[:11],axis=0)))


def resting_fk(data):
    from deployment.local.analyze_phase12_drift import rig
    tr=rig()
    x=np.array([r for t,k,r in data if k=="pulse"])[:,3:]
    b=np.median(x,0).astype(int)
    table={}
    for n in (1,5,11):
        m=np.median(np.lib.stride_tricks.sliding_window_view(x,n,axis=0),axis=-1).astype(int)
        uniq,i=np.unique(m[:,:5],axis=0,return_inverse=True)
        dist=np.array([np.linalg.norm(tr.fk(r)[:3,3]-tr.fk(b)[:3,3])*1000 for r in uniq])[i.ravel()]
        table[n]=dict(p95_mm=float(np.percentile(dist,95)),max_mm=float(max(dist)),
                      max_pulse=np.max(abs(m-b),0).tolist(),
                      over3=int(np.sum(np.max(abs(m-b),axis=1)>3)))
    return table


def explain(windows):
    a,b=[np.array(w["rows"])[:,3:] for w in windows]
    s,t=[np.median(x[:11],0) for x in (a,b)]
    p=np.vstack((a,b))
    local=np.repeat([s,t],[len(a),len(b)],axis=0)
    joint=density(p,s)
    where=joint["first"]
    flags=(abs(p-s)>3).any(1)
    return dict(baselines=[s.tolist(),t.tolist()],first=density(a,s),second=density(b,t),
                combined=joint,local_bases=density(p,local),split=[
                    int(sum(flags[where:len(a)])),int(sum(flags[len(a):where+600]))])


if __name__=="__main__":
    log,health,out=map(Path,sys.argv[1:])
    data=[json.loads(l) for l in log.read_text().splitlines()]
    result=dict(diagnostic=summarize(data),
                prior_run=explain(json.loads(health.read_text())["windows"]))
    result["resting_fk_deviation_from_full_median_by_window"]=resting_fk(data)
    voltage=voltage_summary(data)
    if voltage:
        result["voltage"]=voltage
    out.write_text(json.dumps(result,indent=2)+"\n")
    print(result["diagnostic"])
