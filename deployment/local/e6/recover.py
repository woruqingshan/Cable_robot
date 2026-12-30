"""Explicit, separately logged B transfer. Never called on loop termination."""
import json
import sys
import time
from deployment.local import jet_manual as jm
from . import settings, strict_h3
from .clearance import Chassis
from .loop import region_for, require, review_path, save


def run(root,c,*,chassis_profile="stock"):
    require(sys.stdin.isatty(),"supervision terminal required")
    w=c["workspace"]
    require(w["mode"]=="exploration" and w.get("site_mm") and w["chassis_margin_mm"] is not None,
            "reviewed recovery region required")
    def transfer(node,tr,arm,seen):
        ch=Chassis(tr,profile=chassis_profile)
        save(root/"chassis.json",ch.evidence)
        print("Loaded chassis",ch.evidence,flush=True)
        margin=w["chassis_margin_mm"]
        require(jm.owner()[3].startswith("idc-vendor-feedback-full-"),"1208 required")
        servo=jm.controller()
        stream=jm.Stream(node)
        try:
            rows=[stream.next(timeout=5),stream.next(),stream.next()]
            p=jm.anchor(rows,time.monotonic_ns())
            q=jm.goal("POSE GOTO B",p,0,jm.FOLDER)
            save(root/"workspace.json",settings.resolve(c,tr.fk(p)[:3,3]*1000,True))
            region=region_for(tr,c)
            deadline=time.monotonic()+c["motion"]["max_age_s"]

            def guard():
                jm.interrupt()
                require(not (root/"STOP").exists(),"STOP file")
                require(time.monotonic()<deadline,"recovery anchor expired")
                require(not any(seen),"external command")

            def build(point,dest):
                plan=jm.plan(tr,point,q,c["motion"]["minimum_s"])
                review_path(tr,point,q,region)
                check=ch.review(point,q,margin)
                save(dest/"clearance.json",check)
                require(check["clear"],f"recovery clearance {check}")
                return q,dict(plan,clearance=check)

            now,q,plan=strict_h3.prepare(build,root,rows,stream,jm.anchor,guard,p,
                c["motion"]["max_start_delta_pulse"],jm.POLICY.gap_ns,jm.POLICY.fresh_ns)
            save(root/"plan.json",dict(plan,dispatch_start=now))
            guard()
            with (root/"motion.jsonl").open("x") as log:
                def audit(event,t,x):
                    print(json.dumps([event,t,x.tolist()]),file=log,flush=True)
                    review_path(tr,x,x[:5],region)
                    require(ch.review(x,x,margin)["clear"],"recovery chassis")
                end=jm.move(node,arm,stream,tr,now,q,plan,servo,seen,root,audit=audit)
            save(root/"recovered.json",dict(pulse=end,fk=tr.fk(end)))
        finally:
            stream.close()
    jm.run(supervised=transfer)
    require((root/"recovered.json").exists(),"transfer interrupted")
