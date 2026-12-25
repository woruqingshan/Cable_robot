"""No photographs. Compare observed strokes, pulse tracking and fixed action feasibility."""
import json,sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

def draw(folder):
    m=json.loads((folder/"metrics.json").read_text())
    c=json.loads((folder/"comparison.json").read_text())
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout="constrained")
    labels=["J1 +30 / 3s","J3 +30 / 6s","J3 -30 / 3s","J3 +30 / 3s"]
    x=np.arange(4)
    a,b,d,e=axes.flat
    for ax in axes.flat:
        ax.spines[['top','right']].set_visible(False)
        ax.grid(axis='y',alpha=.2)
        ax.set_axisbelow(True)
    for i,(name,v) in enumerate([('Command',[r['target']-r['start'] for r in m]),('Measured',[r['actual'] for r in m])]):
        a.bar(x+(i-.5)*.35,v,.35,label=name)
    a.set_xticks(x,labels,rotation=13);a.set_title('Signed travel (Pulse)');a.legend()
    for i,(name,key) in enumerate([('Nominal goal EE','fk_goal'),('Feedback EE','fk_end'),('Tag center','norm_mm')]):
        b.bar(x+(i-1)*.25,[r[key] for r in m],.25,label=name)
    b.set_xticks(x,labels,rotation=13);b.set_title('Distance (mm), different anchors');b.legend(fontsize=8)
    d.bar(['Low +30 / 6s','New +30 / 6s','New +30 / 3s'],[8,6,6],color=['#64748b','#137f78','#137f78'])
    d.set_title('J3 residual (Pulse) · one stroke each')
    for key in ['old_round','new_round','old_candidate','new_candidate']:
        e.plot([1,3,5,6,10],np.array(c[key]['prefix'])/2.7,'o-',label=key)
    e.set_title('D1 strict prefix (%) · 270 historical chunks')
    e.set_xlabel('Steps');e.legend(fontsize=8)
    fig.savefig(folder/'comparison.png',dpi=150)

if __name__=='__main__':draw(Path(sys.argv[1]))
