"""V4 offline only. All distances in metres, angles in radians."""
import csv
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from deployment.local.tests import phase20_replay as replay
from deployment.local.phase20 import goals

ROOT = Path("docs/research")
OUT = ROOT/"v4"
PRIVATE = Path("../v4")
PRIVATE.mkdir(exist_ok=True)
IDS = [(0,1,7),(0,2,7),(1,3,19),(2,4,41),(2,7,19),(1,8,41),(1,5,7),(2,6,7),(1,9,19)]


def actions():
    records = {(x["i"],int(x["key"][1:]),x["seed"]):x["a"] for x in replay.records()}
    return [records[k] for k in IDS]


def pilot():
    if (ROOT/"pilot.json").exists():
        return json.loads((ROOT/"pilot.json").read_text())["configurations"]
    with (OUT/"splits/matrix.csv").open() as f:
        return [dict(pulse=list(map(int,r["pulse"].split())),
                     H=[int(r[f"H{i}"]) for i in range(1,10)],
                     **{k:float(r[k]) for k in ("M1","M2","M3")})
                for r in csv.DictReader(f)]


def save(name,rows,summary,start,params):
    path = OUT/name
    path.mkdir(exist_ok=True)
    summary["wall_s"] = perf_counter()-start
    for file,obj in (("summary.json",summary),("config.yaml",params)):
        (path/file).write_text(json.dumps(obj,allow_nan=False,indent=1,default=lambda x:x.tolist())+"\n")
    with (path/"metrics.csv").open("w",newline="") as f:
        writer = csv.DictWriter(f,fieldnames=rows[0],lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)
    (path/"README.md").write_text(f"2026-12-27 · 7067b745 + V4 · Mac CPU · python -m deployment.local.v4.{name}\n\nSee [protocol](../README.md). JSON is valid YAML. Empty correlations are undefined.\n")
    print(name,str(summary)[:1500],flush=True)

