"""Render Phase 1.2 evidence with Matplotlib on a headless host."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from deployment.local.analyze_phase12_drift import OLD

NAVY, TEAL, GOLD, BERRY = "#193859", "#008578", "#cd6a14", "#9d3669"
plt.rcParams.update({"font.size":10,"axes.titleweight":"bold","axes.labelcolor":NAVY,
                     "axes.titlecolor":NAVY,"text.color":NAVY,"axes.edgecolor":"#c7d5dc",
                     "axes.spines.top":False,"axes.spines.right":False,
                     "grid.color":"#dfe8ec","axes.grid":True,"axes.axisbelow":True})


def read(p):
    return json.loads(p.read_text())


def xyz(T):
    return np.array(T)[:3,3]*1000


def chart(title, subtitle, size):
    fig=plt.figure(figsize=size)
    fig.text(.055,.946,title,fontsize=18,weight="bold",va="top")
    fig.text(.055,.892,subtitle,fontsize=10,va="top",color="#415970")
    return fig


def finish(fig,path):
    fig.savefig(path,dpi=155,facecolor="white",bbox_inches="tight",pad_inches=.2)
    plt.close(fig)


def axes3(fig,spec):
    ax=fig.add_subplot(spec,projection="3d")
    ax.view_init(elev=24,azim=-57)
    for axis in ("x","y","z"):
        getattr(ax,"set_"+axis+"label")(axis.upper()+" (mm)",labelpad=6)
        getattr(ax,axis+"axis").pane.set_facecolor("#f0f6f9")
    ax.tick_params(labelsize=8)
    return ax


def main(d):
    a=read(d/"A/steps.json")
    af=list(map(json.loads,(d/"A/feedback.jsonl").read_text().splitlines()))
    start=xyz(a[0]["start_fk"])
    fig=chart("A   |   Six-point coordinated reach",
        "JetRover  /  22 pulse/s planning limit  /  TCP from nominal FK, no external metrology",(12,6.8))
    grid=fig.add_gridspec(2,2,left=.04,right=.96,top=.80,bottom=.12,width_ratios=[1.2,1],hspace=.55)
    ax=axes3(fig,grid[:,0])
    for key,label,color in (("goal","FK reference",GOLD),("fk","Settled feedback",TEAL)):
        pts=np.array([start]+[xyz(r[key]) for r in a])
        ax.plot(*pts.T,"o--" if key=="goal" else "o-",color=color,label=label,ms=5)
    ax.plot(*np.array([r["tcp_mm"] for r in af]).T,lw=1,color=NAVY,alpha=.7,label="Readback path")
    ax.text(*start,"  Start",weight="bold")
    ax.text(*pts[-1],"  End",weight="bold")
    ax.legend(loc="upper left",fontsize=8)
    ax.set_box_aspect((1.4,1,.6))
    ax.set_title("94.3 mm net   /   97.3 mm along waypoints",fontsize=11)
    ax=fig.add_subplot(grid[0,1])
    for j,color in [(0,NAVY),(1,TEAL),(3,GOLD)]:
        ax.plot([r["t_s"] for r in af],[r["pulse"][j] for r in af],color=color,label=f"J{j+1}")
    for s in a:
        ax.axvspan(s["publish_s"],s["publish_s"]+s["actual_s"],color=TEAL,alpha=.04)
        ax.axvline(s["publish_s"],color="#a6bbc3",ls=":",lw=1)
    ax.set(title="Measured joints  /  dotted lines mark sends",ylabel="Pulse",xlabel="Time (s)")
    ax.legend(ncol=3,loc="center right",fontsize=8)
    ax=fig.add_subplot(grid[1,1])
    vals=[s["error_m_rad"][0]*1000 for s in a]
    ax.bar(range(1,7),vals,color=[TEAL if v<=5 else GOLD for v in vals],width=.58)
    ax.axhline(5,color=NAVY,ls="--")
    ax.set(title="Settled position error  /  5 mm criterion",ylabel="mm",xlabel="Point",ylim=(0,6.5))
    finish(fig,d/"reach.png")

    drift=read(d/"drift.json")
    old=[r for r in read(OLD/"steps.json") if r["stage"]=="T3"]
    frames=[r for r in map(json.loads,(OLD/"feedback.jsonl").read_text().splitlines()) if r["stage"]=="T3"]
    fig=chart("C   |   Where the 39.56 mm endpoint gap appears",
        "Sample 40  /  nominal FK in base_link  /  Global candidates are offline solves seeded by recorded Local states",(13,7.5))
    grid=fig.add_gridspec(2,2,left=.04,right=.96,top=.81,bottom=.10,width_ratios=[1.15,1],hspace=.52)
    ax=axes3(fig,grid[:,0])
    for key,label,c,style in [("global_reference","R2 fixed goals",NAVY,"o-"),
        ("global_offline_fk","Global candidate (offline)",BERRY,"x:"),
        ("local","Local goals",GOLD,"s--"),("measured_fk","Local measured FK",TEAL,"o-")]:
        pts=np.array([xyz(old[0]["fk0"])]+[xyz(r[key]) for r in drift])
        ax.plot(*pts.T,style,label=label,color=c,ms=4,lw=1.8)
    ax.legend(loc="upper center",bbox_to_anchor=(.5,-.025),ncol=2,fontsize=8)
    ax.set_title("TCP paths  /  nominal estimates",fontsize=11)
    ax.set_box_aspect((1,.48,1))
    for i,title,threshold in [(0,"Position error (mm)",5),(1,"Orientation error (rad)",.1)]:
        ax=fig.add_subplot(grid[i,1])
        for key,label,c in [("global_error","Global error",NAVY),("reference_shift","Goal shift",GOLD),
                            ("local_error","Local error",TEAL)]:
            ax.plot(range(1,11),[s[key][i] for s in drift],"o-",color=c,label=label,ms=4)
        ax.axhline(threshold,color="#8093a1",ls="--")
        ax.set(title=title,xlabel="Action step",xticks=range(1,11))
        if i==0:
            ax.legend(loc="upper left",fontsize=8)
    finish(fig,d/"drift.png")

    fig=chart("Joint 3   |   Historical Local feedback only",
        "Phase 1.1 sample 40  /  136 recorded frames  /  observational data, no controlled B trials",(12,8))
    grid=fig.add_gridspec(2,2,left=.08,right=.96,top=.80,bottom=.10,hspace=.48,wspace=.24)
    idx=np.arange(1,11)
    target=np.array([s["j3_target"] for s in drift])
    actual=np.array([s["j3_actual"] for s in drift])
    ax=fig.add_subplot(grid[0,0])
    ax.plot(idx,target,"o--",color=GOLD,label="Command")
    ax.plot(idx,actual,"o-",color=TEAL,label="Settled")
    ax.set(title="Target and endpoint",xlabel="Action step",ylabel="J3 pulse",xticks=idx)
    ax.legend()
    t0=old[0]["publish_ms"]
    for i in (0,1):
        ax=fig.add_subplot(grid[i,1])
        times=[(f["t_ms"]-t0)/1000 for f in frames]
        values=[f["pulse"][2] for f in frames]
        if i==0:
            ax.step([(s["publish_ms"]-t0)/1000 for s in old]+[times[-1]],
                    list(target)+[target[-1]],where="post",color=GOLD,label="Command")
            ax.plot(times,values,color=TEAL,label="Readback")
            ax.set(title="Joint 3 over time",ylabel="Pulse")
            ax.legend()
        else:
            ax.axhline(0,color=NAVY,lw=.8)
            for k in idx:
                group=[f for f in frames if f["step"]==k]
                ax.plot([(f["t_ms"]-t0)/1000 for f in group],
                        [target[k-1]-f["pulse"][2] for f in group],color=BERRY,marker=".",ms=3)
            ax.set(title="Target minus readback",ylabel="Pulse")
        ax.set_xlabel("Time from first T3 command (s)")
    ax=fig.add_subplot(grid[1,0])
    delta=target-[s["measured_start"][2] for s in old]
    for k,s in enumerate(old):
        ax.scatter(s["duration_s"],target[k]-actual[k],color=TEAL if delta[k]>0 else GOLD,s=42)
        ax.annotate(str(k+1),(s["duration_s"],target[k]-actual[k]),xytext=(5,4),textcoords="offset points",fontsize=8)
    ax.set(title="Settled residual by duration  /  labels = step",xlabel="Command duration (s)",
           ylabel="J3 pulse error",ylim=(-2,8.3))
    fig.text(.08,.025,"Teal = increasing pulse, orange = decreasing. Overlapping points at 0.8 s: steps 1, 5 and 6.",fontsize=9)
    finish(fig,d/"joint3_history.png")


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("directory",type=Path)
    main(ap.parse_args().directory)
