"""One supervised batch; no playback, retries or automatic return."""
from copy import deepcopy
import json
import yaml
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
from scipy.spatial.transform import Rotation

from deployment.local import jet_manual as jm
from . import settings as cfg
from .loop import region_for, adapt, candidate, infer, require, review_path, save


def run(root,c,live,*,strict_h3=False,chassis_profile="stock"):
    from . import strict_h3 as strict
    if strict_h3:
        strict.configure(c)
    total=c["experiment"]["cycles" if live else "preview_cycles"]
    motion=c["motion"]
    reference=c["state"].get(c["state"]["reference_mode"])
    if c["state"]["reference_mode"]!="session_initial":
        require(reference is not None,"reference required")
    require(not live or sys.stdin.isatty(), "supervision terminal required")
    horizon=c["action"]["execution_horizon"]
    trajectory=[]
    chassis=None
    started=time.monotonic()
    view=dict(strict_h3=strict_h3,chassis_profile=chassis_profile,done=0,sent=0,total=total,live=live,config=c,trajectory=trajectory)

    view.update(horizon=horizon,full_chunk=0,partial_chunk=0,rejected_chunk=0,inference_only=0,
                hardware_fault=0,operator_stop=0,geometry_stop=None,substep=0)
    def update(phase,**data):
        view.update(data,phase=phase)
        save(root/"status.json",view)
        if phase!="moving":
            print(phase,view["done"],flush=True)

    def check():
        if live or sys.stdin.isatty():
            jm.interrupt()
        require(not (root/"STOP").exists(),"operator STOP")

    def collect(i,tr):
        folder=root/("warmup" if i=="warmup" else "obs"+str(i).zfill(2))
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
        save(folder/"node.json",dict(run=root.name,id=obs["request_id"],cycle=str(i),unix=time.time(),
            monotonic=time.monotonic(),elapsed=time.monotonic()-started,age_s=time.monotonic()-age_origin,
            rss_kb=[int(next(x for x in Path(f"/proc/{pid}/status").read_text().splitlines() if x.startswith("VmRSS:")).split()[1])
                    for pid in (os.getpid(),child.pid)]))
        update("observed",capture_s=time.monotonic()-start,joints=tr.q(p),pulse=p,xyz=fk[:3,3]*1000,observation=obs["request_id"])
        return folder,p,age_origin

    def batch(node,tr,arm,seen):
        nonlocal reference
        nonlocal chassis
        if c["workspace"]["mode"]=="exploration" and c["workspace"]["chassis_margin_mm"] is not None:
            from .clearance import Chassis
            chassis=Chassis(tr,profile=chassis_profile)
            save(root/"chassis.json",chassis.evidence)
            print("Loaded chassis",chassis.evidence,flush=True)
        if live and strict_h3:
            # The resident service pins configuration and reference by run ID.
            # Never consume a warmup prediction or reuse its measured start.
            warm,wp,_=collect("warmup",tr)
            wc=deepcopy(c)
            cfg.resolve(wc,tr.fk(wp)[:3,3]*1000,True)
            wr=reference if reference is not None else dict(reference_pose=tr.fk(wp).tolist(),
                reference_frame="base_link",reference_source=view["observation"],reference_timestamp=time.time())
            check()
            update("warming")
            response=infer(warm,wc,wr,run_id=root.name+"-warmup")
            check()
            view["warmup"]=dict(id=response["id"],gpu_ms=response["ms"],rtt_s=response["rtt"])
            save(warm/"timing.json",view["warmup"])
            print("Read-only warmup complete",view["warmup"],flush=True)
            del response
        folder,p0,stamp=collect(0,tr)
        space=cfg.resolve(c,tr.fk(p0)[:3,3]*1000,live)
        save(root/"workspace.json",space)
        print("Workspace X/Y/Z [lower,upper] mm:",space,flush=True)
        (root/"effective_config.yaml").write_text(yaml.safe_dump(c,allow_unicode=True))
        meta=json.loads((root/"metadata.json").read_text())
        save(root/"metadata.json",dict(meta,config_sha256=cfg.digest(c),expert=False))
        region = region_for(tr,c)
        print("Effective device/config Pulse limits and XYZ mm:", region, flush=True)
        save(root/"limits.json", region)
        view["limits"]=region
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
            update("inferring",cycle=i+1,substep=0,target=None,prediction=None,executed=[],reason=view["geometry_stop"])
            if reference is None:
                reference=dict(reference_pose=tr.fk(p0).tolist(),reference_frame="base_link",
                               reference_source=view["observation"],reference_timestamp=time.time())
            save(folder/"attempt.json",dict(run=root.name,cycle=i+1,observation=view["observation"],unix=time.time(),monotonic=time.monotonic()))
            if "warmup" in view:
                require(view["observation"]!=view["warmup"]["id"],"warmup observation reused")
            r=infer(folder,c,reference)
            check()
            save(root/"reference.json",dict(reference,workspace_scale=r["workspace_scale"]))
            t=time.monotonic()
            steps=adapt(r)
            times=dict(r["timing"],adapt=time.monotonic()-t,capture=view["capture_s"])
            save(folder/"steps.json",steps)
            update("review",prediction=r,steps=steps)
            executed=[]
            prior=p0
            why=view["geometry_stop"]
            margin=c["workspace"]["chassis_margin_mm"]
            print("GPU ms",round(r["ms"],1),"RTT",round(r["rtt"],3),flush=True)
            for j,step in enumerate(steps[:horizon]):
                if why:
                    break
                check()
                sub=folder/f"step{j+1:02}"
                sub.mkdir()
                update("step",substep=j+1,target=None)
                stream=None
                try:
                    if live:
                        if (root/"PAUSE").exists():
                            why="paused"
                            break
                        require(jm.owner()[3].startswith("idc-vendor-feedback-full-"),"1208 required")
                        servo=jm.controller()
                        stream=jm.Stream(node)
                        rows=[stream.next(timeout=5),stream.next(),stream.next()]
                        jm.check_paths(node,arm)
                        require(not any(seen),"external command")
                        # Strict mode checks and logs the first window in prepare().
                        if not strict_h3:
                            p=jm.anchor(rows,time.monotonic_ns())
                            require(max(abs(p-prior))<=motion["max_start_delta_pulse"],"unexpected change from previous feedback")
                    else:
                        p=prior
                    def prepare_point(point,dest):
                        save(dest/"input.json",dict(index=j,id=r["id"],pulse=point,fk=tr.fk(point),raw=r["a"][j],step=step))
                        if strict_h3 and live and chassis:
                            current=chassis.review(point,point,margin)
                            save(dest/"start_clearance.json",current)
                            require(current["clear"],f"current chassis {current}")
                        require(np.linalg.norm(step["mm"])<=motion["max_mm"],"requested translation")
                        require(np.linalg.norm(step["deg"])<=motion["max_deg"],"requested rotation")

                        def build(rig,path):
                            ik=candidate(rig,point,step,path,region)
                            target=np.array(ik["pulse"])
                            a,b=tr.fk(point),tr.fk(target)
                            require(np.linalg.norm(a[:3,3]-b[:3,3])<=motion["max_mm"]/1000,"quantized translation")
                            require(np.degrees(Rotation.from_matrix(b[:3,:3]@a[:3,:3].T).magnitude())<=motion["max_deg"],"quantized rotation")
                            return target,jm.plan(tr,point,target,motion["minimum_s"])

                        if strict_h3:
                            return strict.select_plan(tr,point,step,dest,build,
                                lambda target:chassis.review(point,target,margin),save)
                        return build(tr,dest/"ik.json")

                    if not strict_h3 and live and chassis:
                        current=chassis.review(p,p,margin)
                        save(sub/"start_clearance.json",current)
                        if not current["clear"]:
                            why=f"current chassis {current}"
                            view["geometry_stop"]=why
                            break

                    def guard():
                        check()
                        require(not any(seen),"external command")
                        require(not (root/"PAUSE").exists(),"paused")
                        require(time.monotonic()-stamp<motion["max_age_s"],"expired chunk")

                    t=time.monotonic()
                    try:
                        if strict_h3 and live:
                            p,q,plan=strict.prepare(prepare_point,sub,rows,stream,jm.anchor,guard,
                                                    prior,motion["max_start_delta_pulse"],jm.POLICY.gap_ns,jm.POLICY.fresh_ns)
                        else:
                            q,plan=prepare_point(p,sub)
                    except ValueError as exc:
                        why=str(exc)
                        if "STOP" in why:
                            raise
                        if why=="expired chunk":
                            view["expired_chunk"]=1
                        if any(key in why for key in ("base plane","outside reviewed workspace","current chassis","chassis envelope")):
                            view["geometry_stop"]=why
                        break
                    finally:
                        times["ik"]=times.get("ik",0)+time.monotonic()-t
                    view["target"]=q.tolist()
                    if not strict_h3 and chassis:
                        clearance=chassis.review(p,q,margin)
                        save(sub/"clearance.json",clearance)
                        if not clearance["clear"]:
                            why=f"chassis envelope {clearance}"
                            view["geometry_stop"]=why
                            break
                    plan.update(index=j,id=r["id"],age=time.monotonic()-stamp)
                    if strict_h3 and live:
                        plan["expires_monotonic_s"]=stamp+motion["max_age_s"]
                    plan["remaining_age_s"]=motion["max_age_s"]-plan["age"]
                    if not live:
                        save(sub/"plan.json",plan)
                        prior=np.r_[q,p[5]]
                        print("preview",j+1,q,step["mm"],step["deg"],flush=True)
                        continue
                    check()
                    if (root/"PAUSE").exists():
                        why="paused"
                        break
                    if plan["age"]>=motion["max_age_s"]:
                        view["expired_chunk"]=1
                        why="expired chunk"
                        break
                    plan["age"]=time.monotonic()-stamp
                    plan["remaining_age_s"]=motion["max_age_s"]-plan["age"]
                    plan["anchor_age_ms"]=(time.monotonic_ns()-stream.last[1])/1e6
                    save(sub/"plan.json",plan)
                    if strict_h3:
                        guard()
                    with (sub/"motion.jsonl").open("x") as f:
                        def audit(event,t,x):
                            print(json.dumps([event,t,x.tolist()]),file=f,flush=True)
                            if event=="sent":
                                plan["sent_ns"]=t
                                update("moving",sent=view["sent"]+1)
                            else:
                                review_path(tr,x,x[:5],region)
                                if chassis:
                                    actual=chassis.review(x,x,margin)
                                    print(json.dumps([t,actual]),file=g,flush=True)
                                    require(actual["clear"],"feedback near chassis")
                                trajectory.append((tr.fk(x)[:3,3]*1000).tolist())
                                if len(trajectory)%3==0:
                                    update("moving",pulse=x,xyz=trajectory[-1],joints=tr.q(x))
                        with (sub/"distance.jsonl").open("x") as g:
                            x=jm.move(node,arm,stream,tr,p,q,plan,servo,seen,root,audit=audit)
                    plan.update(actual=x,actual_fk=tr.fk(x),execution_s=(time.monotonic_ns()-plan["sent_ns"])/1e9)
                    expected_fk=tr.fk(q)
                    plan["tracking_mm"]=float(1000*np.linalg.norm(plan["actual_fk"][:3,3]-expected_fk[:3,3]))
                    plan["tracking_deg"]=float(np.degrees(Rotation.from_matrix(
                        plan["actual_fk"][:3,:3]@expected_fk[:3,:3].T).magnitude()))
                    plan["remaining_at_send_s"]=motion["max_age_s"]-(plan["sent_ns"]/1e9-stamp)
                    times["motion"]=times.get("motion",0)+plan["execution_s"]
                    save(sub/"result.json",plan)
                    for group in seen:
                        group.clear()
                finally:
                    if stream is not None:
                        stream.close()
                if live:
                    grip=cfg.grip_target(c,r["a"][j][6])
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
                            with (sub/"gripper.jsonl").open("x") as log:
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
                    prior=plan.get("gripper_actual",x)
                    executed.append(plan)
                    update("step complete",executed=executed,last=plan,pulse=x,xyz=plan["actual_fk"][:3,3]*1000)
            n=len(executed)
            kind=("full_chunk" if n==horizon else "partial_chunk" if n else "rejected_chunk") if live else "preview"
            record=dict(cycle=i+1,run=root.name,id=r["id"],kind=kind,completed=n,reason=why,
                        rejection_step=view["substep"] if why else None,inference_only=not n)
            save(folder/"result.json",record)
            if why:
                print("Rejected",record,flush=True)
                update("blocked",reason=why)
            if strict_h3 and why:
                save(folder/"timing.json",times)
                if live:
                    view[kind]+=1
                    view["inference_only"]+=int(not n)
                update("stopped",done=i+1,reason=why)
                return
            if live or i+1<total:
                old=folder
                folder,p0,stamp=collect(i+1,tr)
                record["next_id"]=view["observation"]
                times["loop"]=json.loads((folder/"node.json").read_text())["monotonic"]-json.loads((old/"node.json").read_text())["monotonic"]
                save(old/"result.json",record)
            else:
                old=folder
            save(old/"timing.json",times)
            if live:
                view[kind]+=1
                view["inference_only"]+=int(not n)
            i+=1
            update("cycle complete",done=i)
            policy="geometry_policy" if view["geometry_stop"] else "candidate_policy"
            if why and why!="paused" and c["experiment"][policy]=="stop":
                update("stopped",reason=why)
                return
        update("finished",reason=view["geometry_stop"] or view.get("reason"))
        if live:
            print("Completed physical chunks",view["full_chunk"],"/",total,
                  "partial",view["partial_chunk"],"inference only",view["inference_only"],
                  "motion locked",bool(view["geometry_stop"]),flush=True)

    update("starting")
    with (root/"capture.log").open("w") as log:
        child=subprocess.Popen([sys.executable,"-m","deployment.local.e6.capture_loop",str(root)],
                               stdin=subprocess.DEVNULL,stdout=log,stderr=log)
        try:
            if live:
                jm.run(supervised=batch)
            else:
                batch(None,jm.rig(),None,None)
            if view["phase"] not in ("finished","stopped"):
                update("operator_stop",operator_stop=1)
        except BaseException as exc:
            msg=str(exc)
            kind="operator_stop" if "STOP" in msg or isinstance(exc,(KeyboardInterrupt,EOFError)) else (
                "service_fault" if view["phase"] in ("warming","inferring","starting","observed") or "capture unavailable" in msg else "hardware_fault")
            if msg=="stale start":
                kind="stale_start"
            elif msg=="expired chunk":
                kind="expired_chunk"
            update(kind,reason=msg,**{kind:1})
            raise
        finally:
            save(root/"elapsed.json",dict(seconds=time.monotonic()-started))
            (root/"finish").touch()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.terminate()
