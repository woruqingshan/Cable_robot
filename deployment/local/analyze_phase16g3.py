"""Compare a dispatched stroke with verified Pulse groups and RGB-D endpoints."""
import json
from pathlib import Path
import numpy as np
from deployment.local.phase16g4_supervision import POLICY, outcomes
from deployment.local.phase16g2_geometry import visibility


def stats(t, x, start, target, duration, endpoint):
    d = target-start
    y = (x-start)*np.sign(d)
    active = (t>=0)&(t<=duration+1.6)
    def first(mask, n):
        idx = np.flatnonzero(np.convolve((mask & active).astype(int),np.ones(n),"valid")==n)
        return float(t[idx[0]]) if len(idx) else None
    changed = endpoint-start
    settle = next((float(t[i]) for i in np.flatnonzero(active)
                   if t[i]>=duration and t[active][-1]-t[i]>=.4
                   and np.all(abs(x[active & (t>=t[i])]-endpoint)<=2)),None)
    return dict(start_pulse=start,target_pulse=target,actual_end_pulse=endpoint,
                command_delta=d,actual_delta=changed,absolute_error=abs(target-endpoint),
                relative_error=abs(target-endpoint)/abs(d),completion_ratio=changed/d,
                wrong_direction=changed*d<0,first_change_s=first(x!=start,1),
                motion_onset_latency_s=first(y>=2,3),settling_time_s=settle,
                max_raw=int(x[active].max()),min_raw=int(x[active].min()),
                overshoot=max(0,int(y[active].max())-abs(d)))


def analyze(tr, events, sync, calibration, k):
    out=[]
    for i,x in enumerate(events):
        if x["event"]!="published":
            continue
        plan=next(a for a in reversed(events[:i]) if a["event"]=="validated")
        intent=next(a for a in reversed(events[:i]) if a["event"]=="dispatch_intent")
        start=x["sent_ns"]
        duration=intent["duration"]
        tail=[]
        for a in events[i+1:]:
            if a["event"] in ("published","case_begin"):
                break
            tail.append(a)
        done=next((a for a in tail if a["event"]=="settled"),None)
        stop=next((a for a in tail if a["event"]=="stop_requested"),None)
        if not done and not stop:
            out.append(dict(stage=plan["stage"],sent_ns=start,measurement_validity="INTERRUPTED"))
            continue
        end=(stop or done)["mono_ns"]
        window=[a for a in sync if start-1.6e9<=a.get("t",0)<=end+1.6e9]
        p=[a for a in window if a['kind']=='pulse']
        rows=np.array([a['row'] for a in p])
        if len(rows)<10:
            out.append(dict(stage=plan["stage"],sent_ns=start,measurement_validity=["MISSING_PULSE"]))
            continue
        frames=[a for a in window if a["kind"]=="frame"]
        valid=[a for a in frames if (a.get("point") or {}).get("xyz")
               and a["point"]["inliers"]>=9 and abs(a["stamp"]-a["depth_stamp"])<=50e6]
        issues=["INTERRUPTED_AT_STOP"] if stop else []
        if (any(a["kind"]=="error" for a in window) or len(rows)<10 or
                np.any(np.diff(rows[:,0])!=1) or np.any(np.diff(rows[:,1:3].ravel())<=0)
                or max(np.diff(rows[:,2]))>500e6):
            issues.append("feedback gap")
        def endpoint(lo,hi):
            part=rows[(rows[:,1]>=lo)&(rows[:,2]<=hi)][-5:]
            if len(part)!=5 or hi-part[-1,2]>200e6:
                raise ValueError("incomplete endpoint")
            center=np.median(part[:,3:],0).astype(int)
            if np.max(abs(part[:,3:]-center))>3:
                issues.append("endpoint scatter")
            xyz=[a["point"]["xyz"] for a in valid if part[0,1]<=a["t"]<=part[-1,2]]
            if len(xyz)<4:
                issues.append("optical endpoint")
                return center,None,None
            return center,np.median(xyz,0),np.ptp(xyz,0).tolist()
        try:
            before,a,pre=endpoint(start-1.6e9,start-20e6)
            after,b,post=endpoint(end,end+1.6e9)
        except ValueError as exc:
            out.append(dict(stage=plan["stage"],sent_ns=start,measurement_validity=issues+[str(exc)]))
            continue
        gap=max(np.diff([a0["t"] for a0 in valid]),default=1e10)/1e6
        if gap>POLICY.optical_gap_ms or gap<=0 or any(dt<=0 for dt in np.diff([f["stamp"] for f in valid])):
            issues.append("optical gap")
        delta=None if a is None or b is None else b-a
        fk=(tr.fk(after)-tr.fk(before))[:3,3]*1000
        for key,value in intent["command"].items():
            j=int(key)
            times=np.array([(g["responses"][j-1][2] if "responses" in g else g["row"][2])
                            for g in p],dtype=np.int64)
            t=(times-start)/1e9
            base=int(intent["measured_start"][j-1])
            r=stats(t,rows[:,j+2],base,int(value),duration,int(after[j-1]))
            other=np.delete((after-before),j-1)
            if stop:
                r["settling_time_s"]=None
                r["progress_at_stop"]=r["completion_ratio"]
                r["interrupted_at_s"]=(end-start)/1e9
                r["post_stop_range"]=np.ptp(rows[rows[:,1]>end,3:],axis=0).tolist()
                r["stop_sample"]=next((x["pulse"] for x in reversed(tail)
                                       if x["event"]=="tracking"),None)
                r["residual_is_post_stop"]=True
            r.update(stage=plan["stage"],joint_id=j,sent_ns=start,duration=duration,
                     start_median=before.tolist(),end_median=after.tolist(),
                     measured_start=intent["measured_start"],simultaneous=len(intent["command"]),
                     measurement_validity=issues or ["VALID"],controller_state="STOP" if stop else done["state"],
                     visual_displacement=None if delta is None else delta.tolist(),
                     housing_mm=None if delta is None else float(np.linalg.norm(delta)),
                     nominal_fk_displacement=fk.tolist(),nominal_mm=float(np.linalg.norm(fk)),
                     other_joint_drift=other.tolist(),scatter_mm=[pre,post],
                     valid_frames=len(valid),frames=len(frames),max_valid_gap_ms=float(gap),
                     echo=[e for e in tail if e["event"] in ("echo","forwarded")],
                     settled_s=None if stop else (end-start)/1e9,
                     curve=dict(t=t.tolist(),raw=rows[:,j+2].tolist()))
            if a is not None:
                r["camera_model"]=visibility(tr,before,after,calibration,k,a,50)
            r["outcomes"]=outcomes(stop is None, reached=done.get("joint_reached") if done else None,
                                   optical=not any("optical" in v for v in issues),
                                   stop=bool(stop),feedback_fault="feedback gap" in issues)
            out.append(r)
    return out


def figures(records, folder):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    r=[x for x in records if x.get('curve')]
    if not r:
        return
    fig,axes=plt.subplots(len(r),1,squeeze=False,figsize=(9,2*len(r)+.8),layout='constrained')
    for ax,x in zip(axes[:,0],r):
        t=np.array(x['curve']['t'])
        ax.plot(t,x['curve']['raw'],color='#126959',label='Actual Pulse')
        if 'interrupted_at_s' in x:
            at=x['interrupted_at_s']
            ax.axvline(at,color='#b02e20',label='STOP')
            ax.set_xlim(t[0],max(t[-1],x['duration']+.2))
            t=np.linspace(0,x['duration'],101)
        ax.plot(t,x['start_pulse']+np.clip(t/x['duration'],0,1)*x['command_delta'],
                '--',color='#bb541f',label='Linear command guide')
        ax.set_ylabel(x['stage']+' / J'+str(x['joint_id']))
        ax.grid(alpha=.2)
    axes[0,0].legend(ncol=2,fontsize=8)
    axes[-1,0].set_xlabel('Seconds since publication')
    fig.savefig(folder/'tracking.png',dpi=140)
    plt.close(fig)
    fig,axes=plt.subplots(2,2,figsize=(10,6),layout='constrained')
    for i,(keys,label) in enumerate([(('command_delta','actual_delta'),'Signed change (Pulse)'),
                            (('absolute_error',),'Absolute residual (Pulse)'),
                            (('completion_ratio',),'Signed completion ratio'),
                            (('housing_mm','nominal_mm'),'Housing and TCP distances (mm)')]):
        ax=axes.flat[i]
        if i==1:
            for x in r:
                ax.scatter(abs(x['command_delta']),x['absolute_error'],label=x["stage"]+' J'+str(x["joint_id"]))
            ax.set_xlabel('Absolute command (Pulse)')
        else:
            xx=np.arange(len(r))
            for n,key in enumerate(keys):
                ax.bar(xx+(n-(len(keys)-1)/2)*.36,[x[key] if x[key] is not None else np.nan for x in r],
                       width=.35,label=key,color=['#126959','#bb541f'][n])
            ax.set_xticks(xx,[x["stage"]+' J'+str(x["joint_id"]) for x in r],rotation=30)
        ax.set_title(label)
        ax.legend(fontsize=7,ncol=2)
    if any("interrupted_at_s" in x for x in r):
        fig.suptitle("Interrupted stroke | observed progress at STOP, not final tracking accuracy")
    fig.savefig(folder/'comparisons.png',dpi=140)
    plt.close(fig)


def main():
    import argparse
    from deployment.local.analyze_phase12_drift import rig
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("events","vision","calibration","output"):
        parser.add_argument(name,type=Path)
    args=parser.parse_args()
    args.output.mkdir(exist_ok=True,parents=True)
    def load(path):
        with path.open() as source:
            for line in source:
                if line.endswith("\n"):
                    yield json.loads(line)
    events=list(load(args.events))
    a,b=events[0]["mono_ns"]-2e9,events[-1]["mono_ns"]+2e9
    k=next(x["k"] for x in load(args.vision) if x["kind"]=="info")
    vision=[x for x in load(args.vision) if a<=x.get("t",0)<=b]
    cal=json.loads(args.calibration.read_text())["T_parent_child"]
    results=analyze(rig(),events,vision,cal,k)
    (args.output/"metrics.json").write_text(json.dumps(results,indent=1,allow_nan=False)+"\n")
    figures(results,args.output)


if __name__=="__main__":
    main()
