"""Offline replay of matched RRC samples. Does not import any executor entry point."""
import argparse
import json
from collections import Counter
from pathlib import Path

import numpy as np
from deployment.local.phase15_stationary import stationary_report
from deployment.local.feedback_estimator import Shadow
from deployment.local.phase16f_events import catalog,events,history,save,table
from deployment.local.phase16f_injections import run


def compare(name,r,meta,frames,out):
    shadow=Shadow()
    trace=[shadow.step(row,row[2]) for row in r.tolist()]
    if "live" in meta:
        assert trace==meta["live"],"live/replay divergence"
    p=r[:,3:]
    b=np.median(p[:11],axis=0)
    candidates=events(name,r,meta,frames)
    initial=np.array([o["estimated"] is not None for o in trace])
    if not initial.any():
        raise ValueError("insufficient valid history")
    x=p[initial]
    samples=[o for o in trace if o["estimated"] is not None]
    med=np.asarray([o["estimated"] for o in samples])
    flags=np.asarray([o["hampel"] for o in samples])
    delay=np.array([o["delay_ms"] for o in samples])
    unconfirmed=np.array([o["state"]!="STABLE" or o["latched"] for o in samples])
    raw_alarm=(abs(x-b)>3).any(1)
    methods={}
    # Hampel is a detector only. Keep raw estimate and score its flags.
    for label,z,alarm in [
        ("raw",x,raw_alarm),("median5",med,(abs(med-b)>3).any(1)),
        ("hampel",x,flags.any(1)),("temporal",med,unconfirmed)]:
        deviations=abs(z-b)
        peak=deviations.max(1)
        marked=np.r_[False,alarm,False].astype(int)
        edges=np.diff(marked)
        begin=np.where(edges==1)[0]
        end=np.where(edges==-1)[0]
        pulse_times=r[initial,2]
        lag=[]
        for i in np.where(raw_alarm & ~np.r_[False,raw_alarm[:-1]])[0]:
            hits=np.flatnonzero(alarm[i:i+3])
            if len(hits):
                lag.append((pulse_times[i+hits[0]]-pulse_times[i])/1e6)
        methods[label]=dict(alarms=int(sum(alarm)),unresolved_runs=len(begin),
            singleton_candidates=int(sum(end-begin==1)),max_abs=float(peak.max()),
            p95_abs=float(np.percentile(peak,95)),bias=np.mean(z-b,axis=0).round(4).tolist(),
            max_difference=float(abs(z-x).max()),
            drift31=float(abs(np.median(np.lib.stride_tricks.sliding_window_view(z,31,axis=0),
                                        axis=-1)-b).max()) if len(z)>=31 else None,
            delay_ms=float(np.median(delay)) if z is med else 0,
            raw_onsets_detected=len(lag),onset_ms=float(np.median(lag)) if lag else None)
    try:
        stationary_report(p,r[:,2],meta.get("optical"))
        outcome="PASS"
    except ValueError as exc:
        outcome=str(exc)
    result=dict(run=name,sha=meta["sha256"],vision_sha=meta.get("vision_sha256"),groups=len(r),
                baseline=b.tolist(),matched=len(x),states=dict(Counter(o["state"] for o in trace)),
                original=meta.get("original"),combined_stationary=outcome,methods=methods,
                communication=meta["errors"],status=meta["status"][-1:] or None,
                gaps=int((np.diff(r[:,0])!=1).sum()),max_gap_ms=max(np.diff(r[:,2]))/1e6,
                event_counts=dict(Counter(e["category"] for e in candidates)))
    result["shadow_pass"]=all(methods["median5"][k]<=methods["raw"][k] for k in ("p95_abs","max_abs"))
    return result,candidates,trace


def motion(path):
    log=[json.loads(l) for l in path.read_text().splitlines()]
    s=Shadow()
    args={}
    counts=Counter()
    outcomes=[]
    for event in log:
        k=event["event"]
        if k=="dispatch_intent":
            a=event["measured_start"]
            goal=a.copy()
            for j,v in event["command"].items():
                goal[int(j)-1]=int(v)
            args=dict(phase="motion",start=a,target=goal)
        if k=="matched_feedback":
            item=s.step(event["raw"],event["mono_ns"],**args)
            counts[item["state"]]+=1
            if item["state"]=="FEEDBACK_FAULT":
                outcomes.append(item["reasons"])
        if k=="accepted_segment":
            args=dict(phase="stopped",start=event["actual"])
        if k=="failure":
            outcomes.append(event["detail"])
    return dict(file=path.parent.name,states=dict(counts),observations=outcomes,
                sha=history(path)[1]["sha256"])

def plot(name,r,trace,items,file):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(4,1,figsize=(12,6),sharex=True,constrained_layout=True)
    t=(r[:,2]-r[0,2])/1e9
    est=np.asarray([v["estimated"] or [np.nan]*6 for v in trace])
    for ax,j in zip(axes,(0,2,3)):
        ax.plot(t,r[:,3+j],color="#8da4b5",lw=.8,label="Raw")
        ax.plot(t,est[:,j],color="#00776c",lw=1.3,label="Trailing median (5)")
        ax.set_ylabel(f"J{j+1} Pulse")
    axes[0].legend(ncol=2)
    axes[0].set_title(name+" | static observations, shadow only")
    for label in sorted({e["category"] for e in items}):
        group=[e for e in items if e["category"]==label]
        axes[3].scatter([(e["stamp_ns"]-r[0,2])/1e9 for e in group],
                        [e["joint"] for e in group],s=22,label=label)
    axes[3].set_yticks([1,3,4])
    axes[3].set_ylabel("Joint")
    axes[3].set_xlabel("Elapsed (s)")
    if items:
        axes[3].legend(loc="upper center",bbox_to_anchor=(.5,-.36),ncol=3,fontsize=8)
    fig.savefig(file,dpi=120)
    plt.close(fig)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("source",type=Path)
    ap.add_argument("out",type=Path)
    ap.add_argument("--chain",type=Path)
    args=ap.parse_args()
    out=args.out
    out.mkdir(parents=True,exist_ok=True)
    if args.source.is_file():
        rows,meta=history(args.source)
        runs=[("single",rows,meta,np.asarray(meta["frames"]))]
    else:
        runs=catalog(args.source)
    results=[]
    records=[]
    for name,r,m,f in runs:
        stats,ev,tr=compare(name,r,m,f,out)
        print(name,stats["shadow_pass"],stats["combined_stationary"],stats["states"],flush=True)
        results.append(stats)
        records.extend(ev)
        if name in ("Restored","single"):
            plot(name,r,tr,ev,out/(name+".png"))
    save(out/"comparison.json",results)
    table(out/"events.csv",records)
    table(out/"methods.csv",[dict(run=s["run"],method=k,**v) for s in results
                              for k,v in s["methods"].items()])
    save(out/"injections.json",run())
    if args.chain:
        save(out/"motion.json",[motion(args.chain/n/"events.jsonl") for n in ("live","live2")])


if __name__=="__main__":
    main()
