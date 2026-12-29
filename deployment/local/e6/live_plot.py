"""Render measured-start, predicted trajectories. No controller input."""
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root=Path("docs/model_adaptation/results/e6/live_v10")
rows=json.loads((root/"review.json").read_text())
start=np.array(json.loads((root/"comparison.json").read_text())["start_fk"])[:3,3]*1000
fig=plt.figure(figsize=(13,6.5),facecolor="#f3f6fa")
fig.text(.04,.91,"JetRover   /   State-conditioned action review",weight="bold",size=19,color="#15334a")
fig.text(.04,.855,"Measured FK start   •   seed 7   •   base_link millimetres   •   prediction only, no VLA motion",size=11,color="#365367")
for i,(mode,title) in enumerate([("A","A   Direct Cartesian"),("E","E   Workspace inverse scaling")]):
    r=next(v for v in rows if v["mode"]==mode and v["seed"]==7)
    ax=fig.add_axes([.005+i*.49,.13,.49,.65],projection="3d",facecolor="#f3f6fa")
    ax.set_title(title+"     |     local prefix "+str(r["prefix"])+"/10",weight="bold",size=12)
    ax.view_init(elev=22,azim=-59)
    for key,color,style in [("source_mm","#3452a3","--"),("goal_mm","#c84e32","-")]:
        pts=np.array([start]+[s[key] for s in r["steps"]])
        ax.plot(*pts.T,color=color,ls=style,lw=3 if style=="--" else 1.4,marker="." if style=="-" else None,alpha=.9)
    good=np.array([start]+[s["fk_mm"] for s in r["steps"] if s["in_prefix"]])
    ax.plot(*good.T,color="#00775d",lw=4,marker="o",ms=4)
    ax.scatter(*start,color="#18232e",s=50)
    ax.scatter(*pts[r["prefix"]+1],color="#bd2031",marker="x",s=80,lw=2)
    ax.set(xlabel="X forward",ylabel="Y left",zlabel="Z up")
    ax.set_box_aspect((1,.62,1))
    ax.locator_params(nbins=5)
fig.text(.04,.085,"Blue dashed: source intent     Red: mapped goals     Green: quantized local prefix     ×: first rejected goal (joint envelope)",fontsize=10,color="#233e59")
fig.text(.04,.04,"A: intent and mapped goals coincide. E uses C's output with inverse scale. Axis scales vary. TCP and connector position are uncalibrated.",fontsize=9,color="#4d6377")
fig.savefig(root/"trajectories.png",dpi=145)
