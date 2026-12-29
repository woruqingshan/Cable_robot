"""One supervised batch; no playback, retries or automatic return."""
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from deployment.local import jet_manual as jm
from . import settings as cfg
from .loop import region_for, adapt, candidate, infer, require, review_path, save


def run(root,c,live):
    total=c["experiment"]["cycles" if live else "preview_cycles"]
    motion=c["motion"]
    reference=c["state"].get(c["state"]["reference_mode"])
    if c["state"]["reference_mode"]!="session_initial":
        require(reference is not None,"reference required")
    require(not live or sys.stdin.isatty(), "supervision terminal required")
    trajectory=[]
    view=dict(done=0,sent=0,total=total,live=live,config=c,trajectory=trajectory)

    def update(phase,**data):
        view.update(data,phase=phase)
        save(root/"status.json",view)
        print(phase,view["done"],flush=True)

    def check():
        if live or sys.stdin.isatty():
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
            require(child.poll() is None and time.monotonic()-start<c["observation"]["capture_timeout_s"],"capture unavailable")
            time.sleep(.02)
        obs=json.loads((folder/"request.json").read_bytes())
        p=np.array(obs["conversion_evidence"]["raw_pulses"])
        np.testing.assert_allclose(tr.q(p),obs["joints"]["positions"],atol=1e-7)
        fk=tr.fk(p)
        save(folder/"fk.json",fk)
        t=obs["timing_evidence"]
        age_origin=min(t["environment_receive_monotonic_s"],t["wrist_receive_monotonic_s"],
                       obs["feedback_report"]["channels"][0]["read_started_at_ns"]/1e9)
        update("observed",capture_s=time.monotonic()-start,joints=tr.q(p),pulse=p,xyz=fk[:3,3]*1000,observation=obs["request_id"])
        return folder,p,age_origin

    def batch(node,tr,arm,seen):
        nonlocal reference
        region = region_for(tr,c)
        print("Effective device/config Pulse limits and XYZ mm:", region, flush=True)
        save(root/"limits.json", region)
        view["limits"]=region
        folder,p0,stamp=collect(0,tr)
        fresh=0
        i=0
        while i<view["total"]:
            check()
            if (root/"PAUSE").exists():
                update("paused")
                deadline=time.monotonic()+c["experiment"]["pause_timeout_s"]
                while (root/"PAUSE").exists():
                    check()
                    require(time.monotonic()<deadline,"pause timeout")
                    time.sleep(.1)
                fresh+=1
                folder,p0,stamp=collect(f"{i:02}fresh{fresh}",tr)
            update("inferring",target=None,prediction=None)
            if reference is None:
                reference=dict(reference_pose=tr.fk(p0).tolist(),reference_frame="base_link",
                               reference_source=view["observation"],reference_timestamp=time.time())
            r=infer(folder,c,reference)
            check()
            save(root/"reference.json",dict(reference,workspace_scale=r["workspace_scale"]))
            t=time.monotonic()
            steps=adapt(r)
            grip=cfg.grip_target(c,r["a"][0][6])
            if grip is not None:
                steps[0]["grip"]=grip
            times=dict(r["timing"],adapt=time.monotonic()-t,capture=view["capture_s"])
            print("GPU ms / RTT s / first step",r["ms"],r["rtt"],steps[0],flush=True)
            update("review",reason=None,prediction=r,steps=steps,target=None)
            save(folder/"steps.json",steps)
            t=time.monotonic()
            try:
                ik=candidate(tr,r,record=folder/"ik.json",c=c,step=steps[0])
            except ValueError as exc:
                path=folder/"ik.json"
                update("rejected",reason=str(exc),target=json.loads(path.read_text())["pulse"] if path.exists() else None)
                if live:
                    raise
                update("preview rejected",done=i+1)
                i+=1
                if i<total:
                    folder,p0,stamp=collect(i,tr)
                continue
            finally:
                times["ik"]=time.monotonic()-t
                save(folder/"timing.json",times)
            q=np.array(ik["pulse"])
            update("IK",target=q)
            print("IK",q,flush=True)
            if not live:
                update("preview",done=i+1)
                i+=1
                if i<total:
                    folder,p0,stamp=collect(i,tr)
                continue
            require(np.linalg.norm(steps[0]["mm"])<=motion["max_mm"] and np.linalg.norm(steps[0]["deg"])<=motion["max_deg"],
                    "first step outside agreed magnitude")
            if (root/"PAUSE").exists():
                continue
            require(jm.owner()[3].startswith("idc-vendor-feedback-full-"),"1208 required")
            servo=jm.controller()
            stream=jm.Stream(node)
            try:
                rows=[stream.next(timeout=5),stream.next(),stream.next()]
                p=jm.anchor(rows,time.monotonic_ns())
                jm.check_paths(node,arm)
                require(not any(seen),"external command")
                require(max(abs(p-p0))<=motion["max_start_delta_pulse"],"observation changed")
                review_path(tr,p,q,region)
                a,b=tr.fk(p),tr.fk(q)
                require(np.linalg.norm(a[:3,3]-b[:3,3])<=motion["max_mm"]/1000 and
                        np.degrees(Rotation.from_matrix(b[:3,:3]@a[:3,:3].T).magnitude())<=motion["max_deg"],
                        "quantized step outside agreed magnitude")
                plan=jm.plan(tr,p,q,motion["minimum_s"])
                plan.update(id=r["id"],age=time.monotonic()-stamp)
                save(folder/"plan.json",plan)
                check()
                if (root/"PAUSE").exists():
                    continue
                require(plan["age"]<motion["max_age_s"],"stale observation")
                with (folder/"motion.jsonl").open("x") as f:
                    def audit(event,t,x):
                        print(json.dumps([event,t,x.tolist()]),file=f,flush=True)
                        if event=="sent":
                            plan["sent_ns"]=t
                            update("moving",sent=i+1)
                        else:
                            review_path(tr,x,x[:5],region)
                            trajectory.append((tr.fk(x)[:3,3]*1000).tolist())
                            if len(trajectory)%3==0:
                                update("moving",pulse=x,xyz=trajectory[-1],joints=tr.q(x))
                    x=jm.move(node,arm,stream,tr,p,q,plan,servo,seen,root,audit=audit)
                plan.update(actual=x,execution_s=(time.monotonic_ns()-plan["sent_ns"])/1e9)
                times["motion"]=plan["execution_s"]
                save(folder/"timing.json",times)
                save(folder/"result.json",plan)
                for group in seen:
                    group.clear()
            finally:
                stream.close()
            if grip is not None and grip!=x[5]:
                check()
                require(not (root/"PAUSE").exists(),"paused before gripper")
                stream=jm.Stream(node)
                try:
                    rows=[stream.next(timeout=5),stream.next(),stream.next()]
                    now=jm.anchor(rows,time.monotonic_ns())
                    require(max(abs(now-x))<=motion["max_start_delta_pulse"] and not any(seen),"gripper start changed")
                    target=jm.goal("SET 10 "+str(grip),now,0,root)
                    cmd=jm.plan(tr,now,target,motion["minimum_s"])
                    with (folder/"gripper.jsonl").open("x") as log:
                        def note(event,t,v):
                            print(json.dumps([event,t,v.tolist()]),file=log,flush=True)
                            if event=="sent":
                                view["gripper_sent"]=view.get("gripper_sent",0)+1
                            review_path(tr,v,v[:5],region)
                        plan["gripper_actual"]=jm.move(node,arm,stream,tr,now,target,cmd,servo,seen,root,audit=note)
                    for group in seen:
                        group.clear()
                finally:
                    stream.close()
            previous=folder
            folder,p0,stamp=collect(i+1,tr)
            plan.update(next_id=view["observation"])
            save(previous/"result.json",plan)
            i+=1
            update("cycle complete",done=i,last=plan)
        update("finished")

    update("starting")
    with (root/"capture.log").open("w") as log:
        child=subprocess.Popen([sys.executable,"-m","deployment.local.e6.capture_loop",str(root)],
                               stdin=subprocess.DEVNULL,stdout=log,stderr=log)
        try:
            if live:
                jm.run(supervised=batch)
            else:
                batch(None,jm.rig(),None,None)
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
