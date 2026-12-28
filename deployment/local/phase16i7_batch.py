"""One supervised, finite I7 matrix. No automatic recovery or repositioning."""
import argparse
import json
import os
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
from deployment.local import phase1_batch
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase1_supervised import digest, require
from deployment.local.phase1_trajectory import pose_error
from deployment.local.phase16i7 import request
from deployment.local.phase16i7_data import analyze_stroke

REGION = dict(arm_pulse=[[488,516],[620,685],[195,270],[200,265],[493,504]],
              xyz_mm=[[110,172],[-14,16],[296,364]])
GROUPS = dict(A=("X",10,10), B=("Z",10,5), C=("X",5,5), D=("X",20,5), E=("X",10,5))


def matrix():
    return [dict(label=f"{g}{i:02}{suffix}", group=g, cycle=i, direction=sign+axis,
                 distance=d, seconds=4 if d==20 else 2)
            for g,(axis,d,count) in GROUPS.items() for i in range(1,count+1)
            for suffix,sign in (("p","+"),("m","-"))]


def make_request(item, reference):
    label = item["label"]
    req = request(label,item["direction"],REGION)
    stroke = req["strokes"][label]
    stroke["seconds"] = item["seconds"]
    stroke["mm"] = [v*item["distance"]//10 for v in stroke["mm"]]
    if item["group"]=="E":
        req["kind"]="i7_fixed"
        stroke.update(reference=reference, mm=[10 if label.endswith("p") else 0,0,0])
    return req


def difference(tr, p, ref):
    a,b = np.array(p),np.array(ref)
    m,rad = pose_error(tr.fk(a),tr.fk(b))
    return dict(pulse=int(max(abs(a-b))), mm=m*1000, deg=float(np.degrees(rad)))


def matches(d):
    return d["pulse"]<=2 and d["mm"]<=2 and d["deg"]<=1


def save(path, data):
    tmp=path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data,allow_nan=False,indent=2))
    tmp.replace(path)


def previous_endpoint(root, history):
    # Publication order matters. Alphabetic filenames put minus before plus.
    published = [v for v in history if v["published"]]
    if not published:
        return None
    prev = max(published, key=lambda v: (root/v["label"]/"events.jsonl").stat().st_mtime_ns)
    require(prev["settled"], "previous stroke did not settle")
    if "end" in prev:
        return np.array(prev["end"])
    # Missing vision must not replace the most recent stroke with an older one.
    events = (root/prev["label"]/"events.jsonl").read_text().splitlines()
    t = next(e["mono_ns"] for e in map(json.loads,events) if e["event"]=="settled")
    with (root/"probe").open() as f:
        rows = [json.loads(line) for line in f if line.endswith("\n")]
    late = [r for r in rows if t+5e8 < r[3] <= t+1.8e9]
    require(len(late)>=10 and np.all(np.diff([r[1] for r in late])==1),"missing endpoint feedback")
    return np.rint(np.median([r[4:] for r in late],axis=0)).astype(int)


class PauseGroup(ValueError):
    pass


class Batch:
    def __init__(self, root, tr, history):
        self.root,self.tr,self.history=root,tr,history

    def review(self, plan, tr):
        require(plan["request"]==self.request and plan["request"]["region"]==REGION,"scope")
        self.check_target(np.array(plan["initial"]), plan["paths"][self.item["label"]][0], tr)

    def check_target(self, p, row, tr):
        require(not (self.root/"STOP").exists(), "STOP")
        require(abs(p[5]-489)<=4, "gripper changed")
        require(np.linalg.norm(tr.fk(p)[:3,3]-np.array(row["goal"])[:3,3])<=.0200001, "scope")
        if self.previous is not None:
            require(max(abs(p-self.previous))<=3, "changed between strokes")
        peers=[v for v in self.history if v["group"]==self.item["group"] and
               v["direction"]==self.item["direction"] and "start" in v]
        if peers and self.item["group"]!="E":
            diff=difference(tr,p,peers[0]["start"])
            if not matches(diff) and not peers[-1]["matched"] and diff["mm"]>peers[-1]["delta"]["mm"]:
                raise PauseGroup("progressive start drift")
        # This is the independent feedback observer, not a cached servo target.
        with (self.root/"probe").open("rb") as f:
            f.seek(max(0,f.seek(0,2)-2048))
            t=json.loads(f.readlines()[-1])[3]
        require(0<=time.monotonic_ns()-t<500000000,"observer stale")

    def run(self,item):
        self.item=item
        root=self.root
        self.previous=previous_endpoint(root,self.history)
        n=item["label"]
        folder=root/n
        req_path=root/(n+".json")
        require(not req_path.exists() and not folder.exists(),"attempt already consumed")
        ref=None
        if item["group"]=="E":
            path=root/"P0.json"
            if not path.exists():
                require(n=="E01p","missing fixed origin")
                with (root/"probe").open("rb") as f:
                    f.seek(max(0,f.seek(0,2)-2048))
                    rows=np.array([json.loads(x) for x in f.readlines()[-5:]])
                require(0<=time.monotonic_ns()-rows[-1,3]<300000000,"stale fixed origin")
                save(path,np.rint(np.median(rows[:,4:],axis=0)).astype(int).tolist())
            ref=json.loads(path.read_text())
        self.request=make_request(item,ref)
        self.args=SimpleNamespace(data=root,out=folder,request=req_path,review=None)
        save(req_path,self.request)
        result=dict(item, published=0,complete=False,settled=False,quality="insufficient")
        offsets={k:max(0,(root/k).stat().st_size-524288) for k in ("probe","tag.jsonl")}
        started=time.monotonic()
        status="halt"
        try:
            phase1_batch.main(self)
            status="next"
        except PauseGroup as exc:
            status="pause"
            result["error"]=str(exc)
        except Exception as exc:
            result["error"]=repr(exc)
            if str(exc) in ("outside reviewed joints","outside reviewed workspace","rate","wrist change or empty command"):
                status="pause"
        finally:
            path=folder/"events.jsonl"
            ev=list(map(json.loads,path.read_text().splitlines())) if path.exists() else []
            kinds=[e["event"] for e in ev]
            sent="published" in kinds
            if "dispatch_intent" in kinds and status=="pause":
                status="halt"
            result.update(published=kinds.count("published"),complete="complete" in kinds,
                          settled="settled" in kinds,protection=sent and "complete" not in kinds,
                          elapsed=time.monotonic()-started)
            if "validated" in kinds:
                result["start"]=next(e["plan"]["start"] for e in ev if e["event"]=="validated")
                peers=[r for r in self.history if r["group"]==item["group"] and
                       r["direction"]==item["direction"] and "start" in r]
                result["delta"]=difference(self.tr,result["start"],(peers or [result])[0]["start"])
                result["matched"]=matches(result["delta"])
            save(root/(n+"-status.json"),result)
            if sent:
                last=next(e["mono_ns"] for e in reversed(ev) if e["event"] in ("settled","failure","complete"))
                if "settled" in kinds:
                    last=next(e["mono_ns"] for e in ev if e["event"]=="settled")
                save(root/"snapshot",n)
                time.sleep(max(0,(last+3100000000-time.monotonic_ns())/1e9))
                metrics=analyze_stroke(self.tr,root,n,root/"metrics",offsets)
                for key in ("end","quality","lengths","base_error_mm","fk_deg","tag_deg"):
                    if key in metrics:
                        result[key]=metrics[key]
                if metrics["quality"]=="insufficient" and status=="next":
                    status="pause"
                if "end" in result:
                    result["end"]=list(map(int,result["end"]))
                    if "lengths" in result:
                        result["lengths"]=result["lengths"].tolist()
            result["formal"]=bool(result["complete"] and result["quality"]!="insufficient" and
                                  (item["group"]=="E" or result.get("matched")))
            result["decision"]=status
            save(root/(n+"-status.json"),result)
            print("RESULT",json.dumps(result),flush=True)
            self.history.append(result)
        return status


def main():
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    parser=argparse.ArgumentParser()
    parser.add_argument("root",type=Path)
    parser.add_argument("--groups",default="ABCDE")
    parser.add_argument("--only", nargs="+", help="restrict to listed unused matrix IDs")
    parser.add_argument("--resume",action="store_true")
    args=parser.parse_args()
    root=args.root.resolve()
    require(root==Path(os.environ["TAG_RUN"]).resolve(),"observer directory")
    require(args.groups and set(args.groups)<=set(GROUPS),"groups")
    history=[json.loads(p.read_text()) for p in sorted(root.glob("*-status.json"))]
    require(bool(history)==args.resume,"fresh or explicit resume")
    items=[i for i in matrix() if i["group"] in args.groups and not (root/(i["label"]+".json")).exists()]
    if args.only:
        items = [i for i in items if i["label"] in args.only]
    scope=digest(dict(region=REGION,items=items,root=str(root)))
    print("SCOPE",scope,len(items),flush=True)
    require(items and input().strip()=="APPROVE "+scope,"batch not approved")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        batch=Batch(root,rig(),history)
        paused=set()
        for index,item in enumerate(items,1):
            require(not (root/"STOP").exists(),"STOP")
            if item["group"] in paused:
                continue
            print("PROGRESS",index,len(items),item["label"],flush=True)
            status=batch.run(item)
            if status=="halt":
                break
            if status=="pause":
                paused.add(item["group"])
    finally:
        rclpy.try_shutdown()


if __name__=="__main__":
    main()
