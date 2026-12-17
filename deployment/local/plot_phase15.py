"""Plot passive observations and offline outputs, never physical success rates."""
import json
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np


def plot(directory):
    info = json.loads((directory/"diagnostics.json").read_text())
    rows = [json.loads(s) for s in (directory/"comparison.jsonl").read_text().splitlines()]
    data = {(r["sampling"],r["name"],r["n"]):r for r in rows}
    assert len(data)==432
    fig, axes = plt.subplots(2,2,figsize=(11,7.4),layout="constrained")
    colors = ["#257f83","#275796","#ac522a"]
    ax = axes[0,0]
    for i,window in enumerate(info["windows"]):
        for ev in window["events"]:
            x = (ev["seq"]-window["events"][0]["seq"])/10
            ax.scatter(x,ev["values"][1]-ev["values"][0],c=colors[i],
                       marker="o" if ev["servo_id"]==4 else "x",s=35)
    ax.axhspan(-3,3,color="#dce7e9")
    ax.set(title="A    Static jumps | teal W1, blue W2",xlabel="Seconds from first jump in each window",
           ylabel="Pulse change   (o J4, x J1)",ylim=(-8,8))
    ax = axes[0,1]
    specs = [("A/position_only/+Y","Y relaxed"),("D/10","Y + yaw"),("C/toolZ/10","Tool Z")]
    for j,(key,label) in enumerate(specs):
        vals = [data["shared20",key,n]["swing"] for n in (10,4,2)]
        ax.bar(np.arange(3)+.24*(j-1),np.mean(vals,axis=1),.22,label=label,color=colors[j])
    ax.set(xticks=[0,1,2],xticklabels=["10","4","2"],xlabel="Number of command segments",
           ylabel="Midpoint of min/max (Pulse)",title="B    Largest joint change per segment")
    ax.legend(frameon=False,fontsize=8)
    ax = axes[1,0]
    angles = [-10,0,5,10]
    vals = [data["resolve","D/"+str(k),10]["reference_prefix"] for k in angles]
    ax.bar(list(map(str,angles)),vals,color=[colors[2]]*3+[colors[0]])
    ax.set(xlabel="Base Z rotation (degrees)",ylabel="Accepted reference prefix",ylim=(0,11),
           title="C    +Y 20 mm | fixed ten-step reference")
    ax = axes[1,1]
    vla = json.loads((directory/"fixed_vla.json").read_text())["cases"]
    a = np.bincount([v["prefix"] for v in vla],minlength=11)
    bars = ax.bar(range(11),a,color=[colors[1]]*10+[colors[0]])
    ax.bar_label(bars,labels=[str(v) if v else "" for v in a])
    ax.set(xticks=range(11),xlabel="Accepted steps out of ten",ylabel="Archived chunks",
           title="D    Strict fixed reference | 41 VLA chunks",ylim=(0,38))
    for ax in axes.ravel():
        ax.spines[["top","right"]].set_visible(False)
    fig.suptitle("Phase 1.5   /   A: live read-only     B–D: offline only",fontsize=15)
    fig.savefig(directory/"overview.png",dpi=150)
    plt.close(fig)


if __name__=="__main__":
    plot(Path(sys.argv[1]))
