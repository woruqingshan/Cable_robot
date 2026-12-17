"""Export compact Phase 1.4 evidence. No ROS calls or command publishers."""
import argparse
import json
from pathlib import Path
from hashlib import sha256

import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
import numpy as np

from deployment.local.phase14_taskspace import metrics
from deployment.local.phase1_trajectory import strict


def save(directory,name,value):
    (directory/name).write_text(json.dumps(value,ensure_ascii=False,allow_nan=False,
                                           separators=(",",":"))+"\n")


def figure(out,name):
    plt.savefig(out/name,dpi=145,bbox_inches="tight")
    plt.close()


def offline(out, cases):
    fig = plt.figure(figsize=(10,5))
    for i,mode in enumerate(("position_only","full_pose")):
        ax = fig.add_subplot(1,2,i+1,projection="3d")
        subset = [c for k,c in cases.items() if k.startswith("A/20/"+mode+"/")]
        for c in subset:
            v = np.array(c["commanded"]["desired_mm"])
            color = "#087f75" if c["OFFLINE_IK_PASS"] else "#c14e34"
            ax.plot(*np.array([v*0,v]).T,color=color,alpha=.55)
            ax.scatter(*v,color=color,s=27)
        ax.set(xlabel="X mm",ylabel="Y mm",zlabel="Z mm",title=mode+"    "+
               str(sum(c["OFFLINE_IK_PASS"] for c in subset))+"/26")
        ax.set_box_aspect((1,1,1))
    fig.suptitle("20 mm directions in base_link   |   teal = 10/10, red = rejected")
    figure(out,"directions.png")
    fig,ax = plt.subplots(figsize=(7,3))
    angles = [-10,-5,5,10]
    axes = ["X","Y","Z","toolZ"]
    mat = [[cases[f"C/{a}/{d}"]["prefix"] for d in angles] for a in axes]
    ax.imshow(mat,vmin=0,vmax=10,cmap="Blues",aspect="auto")
    for i,row in enumerate(mat):
        for j,v in enumerate(row):
            ax.text(j,i,str(v),ha="center",va="center",color="white" if v>6 else "black")
    ax.set(xticks=range(4),xticklabels=angles,yticks=range(4),yticklabels=["base X","base Y","base Z","tool Z"],
           xlabel="Rotation (deg)",title="Fixed position  |  consecutive IK steps out of 10")
    figure(out,"rotation.png")
    fig,ax = plt.subplots(figsize=(6,3))
    values = [cases["D/"+str(d)]["prefix"]*10 for d in (-10,0,5,10)]
    bars = ax.bar(["-10","0","+5","+10"], values,
                  color=["#087f75" if v==100 else "#c14e34" for v in values])
    ax.bar_label(bars,fmt="%d%%")
    ax.set(xlabel="Base Z rotation (deg)",ylabel="Prefix / 10 (%)",ylim=(0,116),
           title="+Y 20 mm  |  offline prefix, one trajectory per condition")
    figure(out,"coupling.png")


def read_run(folder, tr):
    path = folder/"events.jsonl"
    data = [json.loads(line) for line in path.read_text().splitlines()]
    result = dict(events_sha256=sha256(path.read_bytes()).hexdigest(),
                  source=data[0]["source"],owner=data[0]["owner"],strokes=[],
                  model={k:data[0][k] for k in ("urdf","config","limits","git","health") if k in data[0]},
                  reads=[[e["sample"]["host_request_start_monotonic_ns"],
                          e["sample"]["host_response_end_monotonic_ns"],*e["sample"]["pulses"].values()]
                         for e in data if e["event"]=="read"],
                  completed=False,PHYSICAL_TCP_UNMEASURED=True)
    active = None
    step = None
    for e in data:
        kind = e["event"]
        if kind=="approved":
            result["approved_sha"] = e["plan_sha"]
            result["request"] = e["request"]
        if kind=="replanned":
            case = e["trial"]
            active = dict(stage=e["stage"],initial=case["initial"],spec=case["spec"],
                          planned_pulse=[v["pulse"] for v in case["rows"]],
                          planned_xyz_mm=case["xyz_mm"],
                          constraint=case["constraint"],source=case["source"],
                          fk0=case["fk0"],desired=case["desired"],steps=[],
                          OFFLINE_IK_PASS=case["OFFLINE_IK_PASS"],PHYSICAL_EXECUTION_COMPLETE=False)
            result["strokes"].append(active)
            step = None
        if kind=="validated":
            plan = e["plan"]
            step = {k:plan[k] for k in ("start","goal","target_rad","pulse","duration_s",
                                        "rounded_fk","ik_error","rounded_error","margins")}
            step.update(samples=[],accepted=False)
            active["steps"].append(step)
        if kind=="published":
            step["published_ns"] = e["wall_ns"]
            step["sent_monotonic_ns"] = e["sent_ns"]
        if kind=="dispatch_intent":
            step["command"] = e["command"]
        if kind=="forwarded" and step:
            step["forwarded"] = e["positions"]
            step["forwarded_ns"] = e["wall_ns"]
        if kind=="tracking":
            step["last_feedback_ns"] = e["wall_ns"]
            step["samples"].append([e["received_ns"],*e["pulse"]])
        if kind in ("accepted_segment","settled","stationary"):
            step["state"] = e["state"]
            step["accepted"] = kind=="accepted_segment"
        if kind=="stroke_end":
            active["PHYSICAL_EXECUTION_COMPLETE"] = True
        if kind=="stop_requested":
            result["stop_requested"] = True
        if kind=="complete":
            result["completed"] = True
        if kind=="failure":
            result["error"] = e["detail"]
    result["duration_s"] = (data[-1]["mono_ns"]-next((e["mono_ns"] for e in data
                            if e["event"]=="approved"),data[0]["mono_ns"]))/1e9
    for stroke in result["strokes"]:
        x = np.array(stroke["fk0"])
        for s in stroke["steps"]:
            if not s["samples"] and not s["accepted"]:
                continue
            p = np.array(s["samples"][-1][1:] if s["samples"] else s["start"])
            f = tr.fk(p)
            g = np.array(s["goal"])
            s.update(actual=p.tolist(), measured_fk=f.tolist(), measured_rad=tr.q(p).tolist(),
                     target_minus_actual=(np.array(s["pulse"])-p[:5]).tolist(),
                     error_rad=(np.array(s["target_rad"])-tr.q(p)).tolist(),
                     commanded=metrics(x,g,np.array(s["rounded_fk"])), measured=metrics(x,g,f))
            stroke["endpoint_vs_final"] = metrics(x,np.array(stroke["desired"]),f)
        stroke["accepted_steps"] = sum(s["accepted"] for s in stroke["steps"])
        done = stroke["PHYSICAL_EXECUTION_COMPLETE"]
        stroke["JOINT_TRACKING_PASS"] = done and all(max(map(abs,s["target_minus_actual"]))<=4
                                                     for s in stroke["steps"])
        stroke["NOMINAL_TASKSPACE_PASS"] = done and all(strict(s["measured"]["error_m_rad"])
                                                        for s in stroke["steps"])
        stroke["position_pass"] = done and all(s["measured"]["error_m_rad"][0]<=.005
                                               for s in stroke["steps"])
    return result



def trajectories(out,runs):
    strokes = [(name,s) for name,r in runs.items() for s in r["strokes"]
               if any("actual" in v for v in s["steps"])]
    if not strokes:
        return
    fig,axs = plt.subplots(len(strokes),2,figsize=(10,2.9*len(strokes)),squeeze=False)
    for axes,(name,s) in zip(axs,strokes):
        x = np.array(s["fk0"])
        for i,key in enumerate(("goal","rounded_fk","measured_fk")):
            data = [np.array(v[key]) for v in s["steps"] if key in v]
            for j,f in enumerate((lambda p:(p[:3,3]-x[:3,3])*1000,
                                  lambda p:np.array(metrics(x,p,p)["rotation_base_deg"]))):
                a = np.array([f(x)]+[f(p) for p in data])
                for k in range(3):
                    axes[j].plot(a[:,k],["--",":","-o"][i],color=["#196397","#097e70","#c45930"][k],
                                 markersize=3,linewidth=1.6)
        for ax,unit in zip(axes,("translation mm","rotation vector deg")):
            ax.set(title=f"{name}  {s['stage']}    {unit}",xlabel="Attempted step",
                   xticks=range(s["spec"]["steps"]+1))
            ax.grid(alpha=.2)
    fig.suptitle("Base X blue / Y green / Z orange     |     desired --    quantized :    readback ●\n"
                 "Nominal FK only. Aborted steps use last available sample before STOP.",fontsize=10)
    fig.tight_layout()
    figure(out,"tracking.png")


def main():
    from deployment.local.analyze_phase12_drift import rig
    from deployment.local.phase14_taskspace import margins, suite
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raw",type=Path)
    parser.add_argument("out",type=Path)
    args = parser.parse_args()
    raw,out = args.raw,args.out
    out.mkdir(parents=True,exist_ok=True)
    tr = rig()
    for f in raw.glob("health*.json"):
        data = json.loads(f.read_text())
        if len(data["rows"])<2:
            save(out,f.name,data)
            continue
        a = np.array(data["rows"])[:,2:]
        jumps = abs(np.diff(a,axis=0))
        data.update(max_jump=jumps.max(axis=0).tolist(),jumps_gt3=(jumps>3).sum(axis=0).tolist(),
                    margins=margins(tr,a[-1]),ranges=np.array([a.min(0),a.max(0)]).T.tolist())
        save(out,f.name,data)
    runs = {}
    for folder in sorted(raw.glob("*_live")):
        r = read_run(folder,tr)
        runs[folder.stem] = r
        for s in r["strokes"]:
            print(folder.name,s["stage"],s["accepted_steps"],s.get("endpoint_vs_final"))
    save(out,"runs.json",runs)
    trajectories(out,runs)
    for label in ("static","historical","afterA"):
        f = raw/(label+".json")
        if label=="afterA" and not f.exists():
            if not (raw/"health3.json").exists():
                continue
            seed = np.array(json.loads((raw/"health3.json").read_text())["last"])
            save(raw,f.name,{k:v for k,v in suite(tr,seed).items() if not k.startswith("A/30/")})
        if not f.exists():
            seed = (json.loads((raw/"health.json").read_text())["last"] if label=="static"
                    else [580,683,82,236,502,505])
            save(raw,f.name,suite(tr,np.array(seed)))
        cases = json.loads(f.read_text())
        if label=="static":
            offline(out,cases)
        for group in ("C","D"):
            save(out, f"{label}_{group}_detail.json",
                 {name:t for name,t in cases.items() if name.startswith(group+"/")})
        summary = {}
        for k,c in cases.items():
            rows = c["rows"]
            margin = np.array([r["margins"]["pulse_minus_plus"] for r in rows])
            summary[k] = dict(min_minus_plus=margin.min(axis=0).tolist() if rows else None,
                              spec=c["spec"],desired=c["desired"],rejection=c["rejection"],
                              OFFLINE_IK_PASS=c["OFFLINE_IK_PASS"],prefix=c["prefix"],error=(c["rejection"] or {}).get("error"),
                              commanded=c["commanded"],xyz_mm=c["xyz_mm"],
                              path=[r["pulse"] for r in rows],
                              ik_error=[r["ik_error"] for r in rows],
                              rounded_error=[r["rounded_error"] for r in rows])
        save(out,label+".json",dict(sha256=sha256(f.read_bytes()).hexdigest(),
                                   initial=cases["D/0"]["initial"],cases=summary))


if __name__=="__main__":
    main()
