"""Render command windows and host observations, not a motor-side clock."""
import json
import sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def plot(folder):
    fig, axes=plt.subplots(1,2,figsize=(12.8,6.0),sharex=True)
    fig.subplots_adjust(top=.76,bottom=.20,left=.08,right=.97,wspace=.22)
    fig.text(.055,.93,"When does each segment actually settle?",fontsize=19,weight="bold",color="#183453")
    fig.text(.055,.86,"JetRover   /   Host readback timing   /   Final band = within 2 pulses of the last dominant-axis measurement",fontsize=10,color="#455b73")
    for ax,key,title in zip(axes,["reach","local"],["Six-point reach   |   11.09 s","Sample 40 Local   |   15.61 s"]):
        s=json.loads((folder/(key+".json")).read_text())["steps"]
        y=np.arange(1,len(s)+1)
        def values(k):
            return np.array([r[k] for r in s])/1000
        left=0
        for k,c,label in [("command_ms","#326286","Command duration"),
                          ("after_duration_ms","#efab5c","After command duration"),
                          ("gap_ms","#b2bfc8","Gap before next step")]:
            widths=values(k)
            if k=="gap_ms":
                widths=np.r_[widths[1:],0]
            ax.barh(y,widths,left=left,height=.60,color=c,label=label)
            left=left+widths
        ax.scatter(values("enters_final_band_ms"),y,marker="D",s=31,
                   color="#14342c",edgecolors="white",zorder=4,label="Enters final band")
        ax.set(title=title,xlabel="Seconds from publish",yticks=y,ylabel="Step",xlim=(0,2.5))
        ax.invert_yaxis()
        ax.spines[:].set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(axis="x",color="#e3eaed")
    fig.legend(*axes[0].get_legend_handles_labels(),loc="lower center",ncol=4,frameon=False,bbox_to_anchor=(.5,.025))
    fig.savefig(folder/"timing.png",dpi=145)
    plt.close(fig)


if __name__=="__main__":
    plot(Path(sys.argv[1]))
