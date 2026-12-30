"""Explicit, separately logged B transfer. Never called on loop termination."""
import json
import sys
import time
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from deployment.local import jet_manual as jm
from . import settings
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
            plan=jm.plan(tr,p,q,c["motion"]["minimum_s"])
            review_path(tr,p,q,region)
            # Maintain sequence and fault checks during a long mesh sweep.
            with ThreadPoolExecutor(1) as pool:
                future=pool.submit(ch.review,p,q,margin)
                deadline=time.monotonic()+c["motion"]["max_age_s"]
                while True:
                    jm.interrupt()
                    require(not (root/"STOP").exists(),"STOP file")
                    require(time.monotonic()<deadline,"recovery anchor expired")
                    rows=rows[1:]+[stream.next()]
                    now=jm.anchor(rows,time.monotonic_ns())
                    require(not any(seen) and max(abs(now-p))<=c["motion"]["max_start_delta_pulse"],
                            "changed recovery start")
                    if future.done():
                        check=future.result()
                        require(check["clear"],f"recovery clearance {check}")
                        if np.array_equal(now[:5],p[:5]):
                            break
            save(root/"plan.json",dict(plan,clearance=check,dispatch_start=now))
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
