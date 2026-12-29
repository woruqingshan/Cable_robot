"""One supervised batch; no playback, resume after failure, or gripper command."""
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from deployment.local import jet_manual as jm
from .loop import REGION, adapt, candidate, infer, require, review_path, save


def run(root, *, monitor=False):
    require(sys.stdin.isatty(), "supervision terminal required")
    root.mkdir(mode=0o700)
    view=dict(done=0,sent=0,total=12 if monitor else 5,monitor=monitor)

    def update(phase,**data):
        view.update(data,phase=phase)
        save(root/"status.json",view)
        print(phase,view["done"],flush=True)

    def check():
        jm.interrupt()
        require(not (root/"STOP").exists(),"operator STOP")

    def collect(i,tr):
        folder=root/("obs"+str(i).zfill(2))
        folder.mkdir()
        trigger=root/"capture"
        start=time.monotonic()
        trigger.with_suffix(".tmp").write_text(f"{folder.name} {start}")
        trigger.with_suffix(".tmp").replace(trigger)
        while not (folder/"request.json").exists():
            check()
            require(child.poll() is None and time.monotonic()-start<20,"capture unavailable")
            time.sleep(.02)
        obs=json.loads((folder/"request.json").read_bytes())
        p=np.array(obs["conversion_evidence"]["raw_pulses"])
        np.testing.assert_allclose(tr.q(p),obs["joints"]["positions"],atol=1e-7)
        fk=tr.fk(p)
        save(folder/"fk.json",fk)
        t=obs["timing_evidence"]
        age_origin=min(t["environment_receive_monotonic_s"],t["wrist_receive_monotonic_s"],
                       obs["feedback_report"]["channels"][0]["read_started_at_ns"]/1e9)
        update("observed",pulse=p,xyz=fk[:3,3]*1000,observation=obs["request_id"])
        return folder,p,age_origin

    def batch(node,tr,arm,seen):
        folder,p0,stamp=collect(0,tr)
        for i in range(view["total"]):
            check()
            if (root/"PAUSE").exists():
                update("paused")
                deadline=time.monotonic()+120
                while (root/"PAUSE").exists():
                    check()
                    require(time.monotonic()<deadline,"pause timeout")
                    time.sleep(.1)
                folder,p0,stamp=collect(f"{i:02}fresh",tr)
            update("inferring")
            r=infer(folder)
            steps=adapt(r)
            update("review",prediction=r,steps=steps,target=None)
            save(folder/"steps.json",steps)
            if monitor:
                try:
                    ik=candidate(tr,r,record=folder/"ik.json")
                    reason="within joint and XYZ region only"
                except ValueError as exc:
                    reason=str(exc)
                path=folder/"ik.json"
                target=json.loads(path.read_text())["pulse"] if path.exists() else None
                save(folder/"review.json",dict(reason=reason,target=target,sent=False))
                update("inference only",done=i+1,target=target,reason=reason)
                print(r["id"],steps[0]["mm"],target,reason,flush=True)
                if i+1<view["total"]:
                    folder,p0,stamp=collect(i+1,tr)
                continue
            ik=candidate(tr,r,record=folder/"ik.json")
            q=np.array(ik["pulse"])
            update("IK",target=q)
            require(np.linalg.norm(steps[0]["mm"])<=10 and np.linalg.norm(steps[0]["deg"])<=5,
                    "first step outside agreed magnitude")
            require(jm.owner()[3].startswith("idc-vendor-feedback-full-"),"1208 required")
            servo=jm.controller()
            stream=jm.Stream(node)
            try:
                rows=[stream.next(timeout=5),stream.next(),stream.next()]
                p=jm.anchor(rows,time.monotonic_ns())
                jm.check_paths(node,arm)
                require(not any(seen),"external command")
                require(max(abs(p-p0))<=3,"observation changed")
                review_path(tr,p,q,REGION)
                a,b=tr.fk(p),tr.fk(q)
                require(np.linalg.norm(a[:3,3]-b[:3,3])<=.010 and
                        np.degrees(Rotation.from_matrix(b[:3,:3]@a[:3,:3].T).magnitude())<=5,
                        "quantized step outside agreed magnitude")
                plan=jm.plan(tr,p,q,2.)
                plan.update(id=r["id"],age=time.monotonic()-stamp)
                save(folder/"plan.json",plan)
                check()
                require(not (root/"PAUSE").exists(),"paused before dispatch")
                require(plan["age"]<15,"stale observation")
                with (folder/"motion.jsonl").open("x") as f:
                    def audit(event,t,x):
                        print(json.dumps([event,t,x.tolist()]),file=f,flush=True)
                        if event=="sent":
                            plan["sent_ns"]=t
                            update("moving",sent=i+1)
                        else:
                            review_path(tr,x,x[:5],REGION)
                    x=jm.move(node,arm,stream,tr,p,q,plan,servo,seen,root,audit=audit)
                plan.update(actual=x,execution_s=(time.monotonic_ns()-plan["sent_ns"])/1e9)
                save(folder/"result.json",plan)
                for group in seen:
                    group.clear()
            finally:
                stream.close()
            previous=folder
            folder,p0,stamp=collect(i+1,tr)
            plan.update(next_id=view["observation"])
            save(previous/"result.json",plan)
            update("cycle complete",done=i+1,last=plan)
        update("finished")

    update("starting")
    with (root/"capture.log").open("w") as log:
        child=subprocess.Popen([sys.executable,"-m","deployment.local.e6.capture_loop",str(root)],
                               stdin=subprocess.DEVNULL,stdout=log,stderr=log)
        try:
            if monitor:
                batch(None,jm.rig(),None,None)
            else:
                jm.run(supervised=batch)
            if view["phase"]!="finished":
                update("interrupted")
        except BaseException as exc:
            update("halted",reason=str(exc))
            raise
        finally:
            (root/"finish").touch()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.terminate()


if __name__=="__main__":
    if sys.argv[2:] not in (["--supervised-five"],["--observe-twelve"]):
        raise SystemExit("Requires live site approval and --supervised-five")
    run(Path(sys.argv[1]),monitor=sys.argv[2]=="--observe-twelve")
