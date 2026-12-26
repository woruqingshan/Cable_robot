"""Offline paired analysis. No execution. Run in the D1/Phase20 host environment."""
import argparse
from collections import defaultdict, Counter
import csv
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase20 import goals,plan
from deployment.local.phase18e import encode_state
from deployment.local.tests.phase20_fixture import reference_rig
from .inputs import read_pair,noise,conditions
from hashlib import sha256


def norm(x):
    return float(np.linalg.norm(x))


def compare(r,b,tr,p):
    if any(r[k]!=b[k] for k in ("stage","vocab","git","openpi","stats","checkpoint","prompt","image_sha","id","noise_sha","seed")):
        raise ValueError("unpaired inputs")
    a = np.asarray(r["a"])
    diff = a-b["a"]
    start = tr.fk(p)
    targets = goals(start,a)
    reference = goals(start,b["a"])[-1]
    result = plan(tr,p,targets)
    steps = result["steps"]
    xyz = np.array([start[:3,3]]+[tr.fk(np.array(s["pulse"]))[:3,3] for s in steps])
    disp = targets[-1][:3,3]-start[:3,3]
    rotation = Rotation.from_matrix(targets[-1][:3,:3]@reference[:3,:3].T)
    errors = [s["error"] for s in steps]
    h = result["H"]
    return dict(i=r["i"],task=r["task"],seed=r["seed"],key=r["key"],base=b["key"],
                tokens_changed=int(np.count_nonzero(np.not_equal(r["tokens"],b["tokens"]))),
                bins_changed=int(np.count_nonzero(np.not_equal(r["bins"],b["bins"]))),
                state_delta=norm(np.subtract(r["state"],b["state"])),
                normalized_delta=norm(np.subtract(r["normalized"],b["normalized"])),
                outside=sum(r["outside"]),length=r["length"],
                raw_l2=norm(np.subtract(r["raw"],b["raw"])),l1=float(abs(diff).sum()),
                l2=norm(diff),first=norm(diff[0]),channels=np.linalg.norm(diff,axis=0).tolist(),
                delta_mm=1000*norm(targets[-1][:3,3]-reference[:3,3]),
                delta_rad=float(rotation.magnitude()),grip=norm(diff[:,6]),
                magnitude=norm(a),arm=norm(a[:,:6]),displacement_mm=(1000*disp).tolist(),
                source_mm=float(50*np.linalg.norm(np.clip(a[:,:3],-1,1),axis=1).sum()),
                ik1=int(tr.ik.solve(targets[0],tr.q(p)).accepted),H=h,
                **{f"pass{k}":int(h>=k) for k in (1,3,5,10)},
                mean_mm=float(np.mean(errors,axis=0)[0]*1000) if h else None,
                mean_rad=float(np.mean(errors,axis=0)[1]) if h else None,
                margin=result["min_margin"],joint_path=result["joint_path"],
                path_mm=float(1000*np.linalg.norm(np.diff(xyz,axis=0),axis=1).sum()),
                trajectory_mm=((xyz-xyz[0])*1000).tolist(),failure=result["failure"],
                target_angle=None,ms=r["ms"],cold=r["cold"],peak_bytes=r["peak_bytes"])


def analyze(rows,tr,records):
    pairs = defaultdict(dict)
    for r in rows:
        pair = pairs[r["i"],r["task"],r["seed"]]
        if r["key"] in pair or r["noise_sha"]!=sha256(noise(r["seed"])).hexdigest():
            raise ValueError("duplicate or wrong noise")
        if r["truncated"] or r["id"]!=records[r["i"]]["observation_id"]:
            raise ValueError("truncated or wrong start")
        pair[r["key"]] = r
    if len({r["stage"] for r in rows})!=1:
        raise ValueError("one stage at a time")
    values = []
    poses = [np.array(m["nominal_fk"]) for m in records]
    for (i,task,seed),group in pairs.items():
        row = next(iter(group.values()))
        expected = conditions(row["stage"],poses,i,np.array(row["bounds"]))
        expected = list(expected)
        if set(group)!={k for k,_,_ in expected}:
            raise ValueError("incomplete pair")
        for k,flag,state in expected:
            np.testing.assert_allclose(group[k]["state"],state,atol=1e-6)
        for key,r in group.items():
            base = "E6-0" if key.startswith("E6-") else "A0" if key.startswith("A") else "B0" if key=="B0" else "B1"
            x = compare(r,group[base],tr,np.array(records[i]["joint_pulse"][:5]))
            x["repeat_raw_l2"] = norm(np.subtract(r["raw"],group[key[:-1]]["raw"])) if key in ("A1r","B1r") else None
            x["repeat_l2"] = norm(np.subtract(r["a"],group[key[:-1]]["a"])) if key in ("A1r","B1r") else None
            x["vs_zero"] = norm(np.subtract(r["a"],group.get("B0",group.get("E6-1",group[base]))["a"]))
            if (key=="B1" and "B0" in group) or key in ("E6-2","E6-3","E6-4","E6-5","E6-6","E6-7","E6-8"):
                z = group["B0" if key=="B1" else "E6-1"]
                x["within_true_tokens"] = int(np.count_nonzero(np.not_equal(r["tokens"],z["tokens"])))
                x["within_true_raw"] = norm(np.subtract(r["raw"],z["raw"]))
            if key=="B0":
                x["format_l2"] = norm(np.subtract(r["a"],group["A0"]["a"]))
            if key=="E6-7":
                x["shuffle_changed"] = r["state"]!=group["E6-2"]["state"]
            values.append(x)
    return values


def summarize(values):
    groups = defaultdict(list)
    for v in values:
        groups[v["task"],v["key"]].append(v)
    summary = {}
    for (task,key),group in groups.items():
        fields = ("ik1","H","pass1","pass3","pass5","pass10","l2","vs_zero","magnitude","arm","source_mm","path_mm")
        means = {k:float(np.mean([v[k] for v in group])) for k in fields}
        by_i = defaultdict(list)
        for v in group:
            by_i[v["i"]].append(v["displacement_mm"])
        stability = [norm(np.std(d,axis=0)) for d in by_i.values() if len(d)>1]
        summary[task+"/"+key] = dict(n=len(group),observations=len(by_i),**means,
            seed_sd_mm=float(np.mean(stability)) if stability else None,
            failures=Counter(v["failure"] or "complete" for v in group))
    return summary


def save(root,rows,values):
    root.mkdir(parents=True,exist_ok=False)
    with (root/"metrics.csv").open("w") as f:
        w = csv.DictWriter(f,sorted(set().union(*(v.keys() for v in values))))
        w.writeheader()
        w.writerows(values)
    summary = summarize(values)
    (root/"summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False))
    from .plot import draw
    draw(root,rows,values,summary)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    for name in ("data","urdf","servo","output"):
        parser.add_argument(name,type=Path)
    parser.add_argument("files",nargs="+",type=Path)
    args = parser.parse_args()
    tr = reference_rig(args.urdf,args.servo)
    records = [read_pair(args.data,i)[0] for i in range(3)]
    for m in records:
        fk = encode_state(m,tr,mode="diagnostic")["task_state"]["nominal_T"]
        np.testing.assert_allclose(fk,m["nominal_fk"],atol=1e-6)
    rows = [json.loads(line) for f in args.files for line in f.read_text().splitlines()]
    tasks = {r["task"] for r in rows}
    count = 3 if rows[0]["stage"]=="mapping" else 1
    if {(r["i"],r["task"],r["seed"]) for r in rows} != {
            (i,t,s) for i in range(count) for t in tasks for s in (7,19,41)}:
        raise ValueError("missing observation or seed")
    for r in rows:
        m = records[r["i"]]
        if r["image_sha"]!=[m["environment_rgb"],m["wrist_rgb"]]:
            raise ValueError("different images")
        for field,shape in [("a",(10,7)),("raw",(10,32))]:
            if np.shape(r[field])!=shape or not np.isfinite(r[field]).all():
                raise ValueError(field)
    save(args.output,rows,analyze(rows,tr,records))
