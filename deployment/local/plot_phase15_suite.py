"""Phase 1.5 evidence plots. Never impute missing physical measurements."""
import json
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt

from deployment.local.phase15_suite import DIRECTIONS, ROTATIONS


def load(p):
    return json.loads(p.read_text())


def plot(dest):
    out = dest/"figures"
    out.mkdir(exist_ok=True)
    live = {s["stage"]:s for r in load(dest/"runs.json") for s in r["strokes"]
            if s["PHYSICAL_EXECUTION_COMPLETE"]}
    pilot = load(dest.parent/"pilot"/"live.json")["strokes"][0]
    live["P1"] = pilot
    summary = load(dest/"summary.json")["cases"]
    steps = load(dest/"step_size"/"candidates.json")
    teal, gold, muted = "#157368","#c36531","#6b7890"

    def finish(fig, name):
        fig.savefig(out/(name+".png"),dpi=135,bbox_inches="tight")
        plt.close(fig)

    def pairplot(keys, labels, predicted, measured, title, unit, name):
        fig, ax = plt.subplots(figsize=(9,3.9),layout="constrained")
        x = np.arange(len(keys))
        ax.scatter(x,predicted,marker="D",s=50,color=muted,label="Reference / quantized plan")
        for i,k in enumerate(keys):
            if k not in live:
                ax.annotate("not run" if not summary[k]["attempted"] else "stopped",
                            (i,0),xytext=(0,6),textcoords="offset points",ha="center",fontsize=8)
                continue
            v = measured(live[k])
            ax.bar(i,v,.4,color=gold if k=="P1" else teal)
            ax.annotate(f"{v:.2f}",(i,v),xytext=(0,6),textcoords="offset points",ha="center")
        ax.bar([],[],color=teal,label="Completed / feedback FK")
        if "P1" in keys:
            ax.bar([],[],color=gold,label="Historical pilot")
        ax.axhline(0,lw=.8,color=muted)
        ax.set(xticks=x,xticklabels=labels,ylabel=unit,title=title)
        ax.margins(y=.28,x=.07)
        ax.legend(frameon=False,fontsize=8,loc="upper center",ncol=3)
        finish(fig,name)

    ks = ["P1","P2","P3","S2","S3","S1"]
    labels = ["1 × 5","1 × 10","1 × 20","4 × 5","2 × 10","10 × 2"]
    for name,field,unit,fn in [
        ("fraction","Along-axis completion","Percent",lambda m:m["fraction"]*100),
        ("error","Absolute endpoint error","mm",lambda m:m["error_m_rad"][0]*1000)]:
        pairplot(ks,labels,[fn(pilot["steps"][0]["commanded"])]+[
            fn(steps[k]["planned"]) for k in ks[1:]],
            lambda s:fn(s["endpoint_vs_final"]),field+"   /   +Y nominal FK, segments × mm",unit,name)

    fig,ax=plt.subplots(figsize=(10,3),layout="constrained")
    keys=["A/position_only/"+d for d in DIRECTIONS]
    for i,k in enumerate(keys):
        for j,label in enumerate(("position_only","full_pose")):
            c=summary[k.replace("position_only",label)]
            passed=c["QUANTIZED_PATH_PASS"]
            ax.text(i,2-j,"pass" if passed else "reject",ha="center",
                    color=teal if passed else gold)
        ax.text(i,0,"complete" if k in live else "stopped" if summary[k]["attempted"] else "not run",
                color=teal if k in live else muted,ha="center")
    ax.set(xticks=range(10),xticklabels=DIRECTIONS,yticks=[0,1,2],
           yticklabels=["Physical (position)","Offline full pose","Offline position"],
           xlim=(-.6,9.6),ylim=(-.4,2.5),title="20 mm directions   /   nominal FK")
    finish(fig,"directions")
    ks=[f"C/{d}/{n}" for d in ROTATIONS for n in ((2,4) if d.startswith("tool") else (4,))]
    pairplot(ks,[k[2:] for k in ks],[abs(int(k.split("/")[2])) for k in ks],
             lambda s:s["steps"][-1]["rotation"]["actual_deg"],
             "Rotation magnitude   /   nominal FK, axis / target / segments","degrees","rotation")
    if "P2" in live:
        subset = [s for r in load(dest/"runs.json") for s in r["strokes"]
                  if s["stage"] in ("P2","return/P2") and s["steps"] and s["steps"][0]["samples"]]
        fig, axes = plt.subplots(1,len(subset),figsize=(10,3.8),squeeze=False,layout="constrained")
        for ax, case in zip(axes[0],subset):
            step = case["steps"][0]
            a = np.array(step["samples"])
            t = (a[:,0]-step["sent_monotonic_ns"])*1e-9
            ax.plot(np.r_[0,t],np.r_[step["start"][0],a[:,1]],"o-",ms=3,color=teal,label="Raw J1")
            ax.axhline(step["pulse"][0],color=muted,ls="--",label="Target")
            if not step["accepted"]:
                ax.scatter(t[-1],a[-1,1],s=60,color=gold,label="Stop trigger")
            ax.set(title=case["stage"]+"   /   J1",xlabel="Seconds after dispatch",ylabel="Pulse")
            ax.legend(fontsize=8,frameon=False)
        finish(fig,"tracking")
    cs = load(dest/"coupled"/"candidates.json")
    fig,ax=plt.subplots(figsize=(8,3.5),layout="constrained")
    for i,n in enumerate((10,4,2)):
        vals=[cs[f"D{j}/{n}"]["prefix"]/n*100 for j in range(1,6)]
        ax.bar(np.arange(5)+.24*(i-1),vals,.22,label=f"{n} segments",color=[teal,muted,gold][i])
    for j in range(1,6):
        done=sum(f"D{j}/{n}" in live for n in (10,4,2))
        ax.text(j-1,105,f"{done} complete",ha="center",fontsize=8)
    ax.set(xticks=range(5),xticklabels=["−10°","0°","+5°","+10°","Position only"],
           ylabel="Offline prefix (%)",ylim=(0,142),title="+Y 20 mm and base Z   /   nominal FK")
    ax.legend(ncol=3,frameon=False,fontsize=8)
    finish(fig,"coupled")
    cases=load(dest/"vla_replay"/"native.json")["cases"]
    fig,ax=plt.subplots(figsize=(10,3.5),layout="constrained")
    ax.bar(range(len(cases)),[c["prefix"] for c in cases],color=teal)
    ax.set(xticks=range(0,41,2),ylim=(0,12),xlabel="Archived observation sequence",
           ylabel="Native prefix / 10",title="Fixed-reference nominal FK   /   real VLA")
    ax.text(0,10.7,"Resampled: no eligible reference. All chunks contain gripper commands.",color=gold)
    finish(fig,"vla")


if __name__=="__main__":
    plot(Path(sys.argv[1]))
