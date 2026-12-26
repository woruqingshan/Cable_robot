"""Compact aggregates for publication, from phase20_pilot JSON files."""
from pathlib import Path
import json
import numpy as np


def aggregate(root):
    pilot = json.loads((root/'pilot.json').read_text())
    strategies = json.loads((root/'prefix_comparison.json').read_text())
    rows = pilot.pop("configurations")
    pairs = pilot.pop("matched")
    pilot["matched_pairs"] = len(pairs)
    if pairs:
        pilot["paired_abs_difference_H"] = float(np.mean([
            abs(rows[i]["holdout"]-rows[j]["holdout"]) for i,j in pairs]))
    pilot["strata"] = {}
    for k in ("M1","M2","M3","probe"):
        x = np.array([r[k] for r in rows])
        y = np.array([r["holdout"] for r in rows])
        pilot["strata"][k] = [float(y[x<=np.median(x)].mean()),
                              float(y[x>np.median(x)].mean()) if any(x>np.median(x)) else None]
    pilot["by_action_mean_H"] = np.mean([r["H"] for r in rows],axis=0).tolist()
    pilot["strategies"] = {}
    for k,v in strategies.items():
        steps = [s for r in v["runs"] for s in r["steps"]]
        pilot["strategies"][k] = dict(H=[r["H"] for r in v["runs"]],
            mean_mm=float(np.mean([s["error"][0] for s in steps])*1000),
            mean_rad=float(np.mean([s["error"][1] for s in steps])),
            mean_quant_mm=float(np.mean([s["quant"][0] for s in steps])*1000),
            joint_path=float(np.mean([r["joint_path"] for r in v["runs"]])),
            examined=sum(r["valid_examined"] for r in v["runs"]),
            seconds=v["summary"]["seconds"])
    return pilot


def plot(root):
    data = json.loads((root/'pilot.json').read_text())
    rows = data["configurations"]
    svg = ['<svg xmlns="http://www.w3.org/2000/svg" width="920" height="620">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="sans-serif" font-size="14" fill="#183449">']
    def label(x,y,t):
        svg.append(f'<text x="{x}" y="{y}">{t}</text>')
    def bar(x,y,w,h,fill="#148478"):
        svg.append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{fill}"/>')
    label(34,32,"Probe H vs held-out H (50 starts)")
    label(495,32,"Prefix H by action and start | dark = 10")
    for n in range(0,11,2):
        label(44+35*n,273,n)
        label(20,255-20*n,n)
        bar(45,250-20*n,350,1,"#d7e2e5")
    for i,r in enumerate(rows):
        svg.append(f'<circle cx="{45+35*r["probe"]}" cy="{250-20*r["holdout"]}" r="4" fill="#c44f21" opacity=".45"/>')
        for j,h in enumerate(r["H"]):
            bar(500+j*41,50+4*i,40,4,f"rgb({240-22*h},{247-12*h},{250-11*h})")
    for j in range(9):
        label(515+41*j,273,j+1)
    label(34,333,f"Strict prefix length | {len(rows)*len(rows[0]['H'])} cases")
    for i,n in enumerate(data["relative"]["histogram"]):
        bar(40+i*35,550-n*1.4,26,n*1.4)
        label(40+i*35,544-n*1.4,n)
        label(44+i*35,575,i)
    label(495,333,"First failure | stopped sequences")
    for i,(key,n) in enumerate(data["relative"]["failures"].items()):
        label(495,370+i*57,key.replace("_RESIDUAL_EXCEEDED","")+"  "+str(n))
        bar(495,380+i*57,n,14,"#c44f21")
    (root/"pilot.svg").write_text("".join(svg)+"</g></svg>")


if __name__=="__main__":
    import sys
    root = Path(sys.argv[1])
    print(json.dumps(aggregate(root),indent=2,allow_nan=False))
    if "--plot" in sys.argv:
        plot(root)
