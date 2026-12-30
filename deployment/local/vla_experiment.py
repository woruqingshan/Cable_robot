"""Operator-owned VLA sessions. History commands never import an actuator."""
import argparse
import fcntl
import html
import json
import os
import shutil
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import urlopen
from uuid import uuid4
import yaml
from .e6 import settings as cfg, strict_h3

HOME=Path.home()/".local/share/jet/vla"
USER=Path.home()/".config/jet/vla.yaml"


def selected(name):
    name=name or (HOME/"latest").read_text().strip()
    if not name.startswith("run-") or Path(name).name!=name:
        raise ValueError("invalid run id")
    return HOME/name


def report(root):
    status=root/"status.json"
    s=json.loads(status.read_text()) if status.exists() else dict(phase="startup failed")
    summary={k:s.get(k) for k in ("phase","done","total","sent","gripper_sent","reason","live","horizon","full_chunk","partial_chunk","rejected_chunk","inference_only","hardware_fault","operator_stop","geometry_stop",
                "service_fault","stale_start","expired_chunk","strict_h3","cycle","substep","warmup")}
    if (root/"chassis.json").exists():
        summary.update(json.loads((root/"chassis.json").read_bytes()))
    summary["gripper_sent"]=summary.get("gripper_sent") or 0
    summary.update(run=root.name,decisions=len(list(root.glob("obs*/reply.json"))))
    results=list(root.glob("obs*/step[0-9][0-9]/result.json"))
    summary["completed_steps"]=len(results)
    plans=[json.loads(f.read_bytes()) for f in results]
    summary["warmup_decisions"]=int((root/"warmup"/"reply.json").is_file())
    summary["bounded_j2_steps"]=sum(p.get("ik_variant")=="bounded_j2" for p in plans)
    summary["replanned_steps"]=sum(p.get("replans",0)>0 for p in plans)
    summary["expected_steps"]=(s.get("total") or 0)*(s.get("horizon") or 0)
    for key in ("tracking_mm","tracking_deg","remaining_at_send_s","planning_ms"):
        values=[p[key] for p in plans if key in p]
        if values:
            summary[key]=dict(count=len(values),mean=sum(values)/len(values),maximum=max(values),minimum=min(values))
    summary["strict_h3_pass"]=strict_h3.passed(summary)
    summary["strict_h3_30_pass"]=summary["strict_h3_pass"] and s.get("total")==30
    summary.update(finished=time.time(),last_pulse=s.get("pulse"),last_xyz_mm=s.get("xyz"))
    (root/"summary.json").write_text(json.dumps(summary,indent=2))
    rows=[]
    for folder in sorted(root.glob("obs*")):
        row={}
        for key in ("reply","ik","steps","timing","result"):
            path=folder/(key+".json")
            if path.exists():
                row[key]=json.loads(path.read_bytes())
        if (folder/"request.json").exists():
            obs=json.loads((folder/"request.json").read_bytes())
            row.update(id=obs["request_id"],pulse=obs["conversion_evidence"]["raw_pulses"])
        if (folder/"motion.jsonl").exists():
            row["feedback"]=[json.loads(line) for line in (folder/"motion.jsonl").read_text().splitlines()]
        row["substeps"]=[{path.stem:json.loads(path.read_bytes()) for path in sub.glob("*.json")} for sub in sorted(folder.glob("step[0-9][0-9]"))]
        rows.append(row)
    def pretty(x):
        return "<pre>"+html.escape(json.dumps(x,indent=2,ensure_ascii=False))+"</pre>"
    (root/"report.html").write_text("<meta charset=utf-8><title>VLA</title><h1>"+root.name+"</h1>"+pretty(summary)+
        "".join("<details><summary>"+str(i)+" · "+html.escape(row.get("id",""))+"</summary>"+pretty(row)+"</details>" for i,row in enumerate(rows)))
    print(summary,root/"report.html",flush=True)


def main():
    os.umask(0o077)
    HOME.mkdir(parents=True,exist_ok=True)
    p=argparse.ArgumentParser()
    p.add_argument("mode",choices="status config preview run recover-b pause resume stop report replay export dashboard list pin init".split())
    p.add_argument("--run-id")
    p.add_argument("--config",type=Path,default=USER if USER.exists() else cfg.DEFAULT)
    p.add_argument("--chassis-profile",choices=("stock","no-screen"),
                   help="local geometry only: stock or verified chassis without the rear display")
    p.add_argument("--strict-h3",action="store_true",help="V15.3 supervised H3, one separate read-only warmup before live cycles")
    p.add_argument("--cycles",type=int)
    p.add_argument("--execution-horizon",type=int)
    p.add_argument("--save-scene",type=Path,help="new private directory for a single preview")
    space=p.add_mutually_exclusive_group()
    space.add_argument("--full-cube",action="store_true",help="preview only, omit site clipping")
    space.add_argument("--site-mm",nargs=6,type=float,metavar=("XMIN","XMAX","YMIN","YMAX","ZMIN","ZMAX"),
                       help="absolute measured site, base_link mm, this invocation only")
    p.add_argument("--state",choices=["true","false"])
    p.add_argument("--adapter",choices=list("ABCDE"))
    p.add_argument("--state-adapter",choices=list("ABCDE"))
    p.add_argument("--action-adapter",choices=list("ABCDE"))
    p.add_argument("--seed",type=int)
    p.add_argument("--prompt")
    args=p.parse_args()
    mode=args.mode
    if args.chassis_profile and mode not in ("config","preview","run","recover-b"):
        p.error("--chassis-profile requires config, preview, run or recover-b")
    profile=args.chassis_profile or "stock"
    if args.strict_h3 and mode not in ("config","preview","run"):
        p.error("--strict-h3 requires config, preview or run")
    if args.save_scene and (mode!="preview" or args.save_scene.exists()):
        p.error("--save-scene requires preview and a new directory")
    if args.full_cube and mode!="preview":
        p.error("--full-cube is preview-only")
    if args.site_mm is not None and mode not in ("config","preview","run","recover-b"):
        p.error("--site-mm requires config, preview, recover-b or run")
    if mode in ("pin","init"):
        USER.parent.mkdir(parents=True,exist_ok=True)
        if mode=="init":
            with USER.open("x") as f:
                f.write(cfg.DEFAULT.read_text())
        else:
            c=cfg.load(args.config)
            ref=json.loads((selected(args.run_id)/"reference.json").read_text())
            c["state"].update(reference_mode="fixed_reference",fixed_reference=ref)
            cfg.validate(c)
            tmp=USER.with_suffix(".tmp")
            tmp.write_text(yaml.safe_dump(c,allow_unicode=True))
            tmp.replace(USER)
        print(USER)
        return
    if mode=="list":
        for path in sorted(HOME.glob("run-*/summary.json")):
            print(json.loads(path.read_text()))
        return
    if mode in ("pause","resume","stop","report","replay","export"):
        root=selected(args.run_id)
        if mode in ("pause","resume","stop"):
            if (root/"summary.json").exists():
                raise SystemExit("finished")
            if mode=="resume":
                (root/"PAUSE").unlink(missing_ok=True)
            else:
                (root/mode.upper()).touch()
            print(root.name,mode)
        elif mode=="export":
            import tarfile
            dest=root.with_suffix(".tar.gz")
            with tarfile.open(dest,"w:gz") as f:
                f.add(root,arcname=root.name)
            print(dest)
        elif mode=="report":
            print((root/"summary.json").read_text(),root/"report.html")
        else:
            for path in sorted(root.glob("obs*/reply.json")):
                r=json.loads(path.read_text())
                print(r["id"],r["pulse"],r["state"],r["a"],(path.parent/"steps.json").read_text())
        return
    c=cfg.load(args.config)
    cfg.site_override(c,mode,args.full_cube,args.site_mm)
    if args.state:
        c["model"]["state_enabled"]=args.state=="true"
    if args.seed is not None:
        c["model"]["seed"]=args.seed
    if args.prompt is not None:
        c["experiment"]["prompt"]=args.prompt
    for k,v in (("state",args.state_adapter),("action",args.action_adapter)):
        if v or args.adapter:
            c[k]["adapter"]=v or args.adapter
    if args.execution_horizon is not None:
        c["action"]["execution_horizon"]=args.execution_horizon
    if args.cycles is not None:
        c["experiment"]["preview_cycles" if mode=="preview" else "cycles"]=args.cycles
    if args.strict_h3:
        strict_h3.configure(c)
        print("Strict H3 · V15.3 · live run includes 1 read-only warmup,",
              c["experiment"]["cycles"],"formal cycles and",3*c["experiment"]["cycles"],"steps",flush=True)
    cfg.validate(c)
    if profile=="no-screen" and (c["workspace"]["mode"]!="exploration" or
                                 c["workspace"]["chassis_margin_mm"] is None):
        p.error("no-screen requires exploration with the existing chassis margin configured")
    if args.save_scene and c["experiment"]["preview_cycles"]!=1:
        p.error("use --cycles 1 to capture a single scene")
    if mode=="dashboard":
        from .e6.dashboard import main as serve
        return serve(HOME,c["network"]["dashboard_port"])
    if mode=="status":
        for url in ("http://127.0.0.1:8765/status.json",c["network"]["endpoint"]+"/"):
            try:
                with urlopen(url,timeout=4) as resp:
                    data=json.load(resp)
                print(url,data if "protocol" in data else list(data))
            except OSError as e:
                print(url,e)
        if (HOME/"latest").exists():
            root=selected(None)
            if (root/"status.json").exists():
                print(root,json.loads((root/"status.json").read_text())["phase"])
        return
    effective=yaml.safe_dump(c,allow_unicode=True)
    print(mode,args.config,effective,flush=True)
    print("Requested local chassis profile",profile,flush=True)
    if mode=="config":
        return
    if args.run_id:
        p.error("no replay for live or preview")
    if mode=="run" and c["action"]["gripper_mode"]=="binary":
        for k in ("open_pulse","closed_pulse"):
            cfg.check(500<=c["gripper"][k]<=550,"Manual ID10 target outside 500..550")
    lock=(HOME/"lock").open("a")
    fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    root=HOME/(time.strftime("run-%Y%m%d-%H%M%S-")+uuid4().hex[:10])
    root.mkdir()
    (root/"effective_config.yaml").write_text(effective)
    meta=dict(chassis_profile=profile,strict_h3=args.strict_h3,run=root.name,mode=mode,started=time.time(),config_sha256=cfg.digest(c),
              git=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip())
    (root/"metadata.json").write_text(json.dumps(meta))
    (HOME/"latest.tmp").write_text(root.name)
    (HOME/"latest.tmp").replace(HOME/"latest")
    print(root,flush=True)
    try:
        if mode=="recover-b":
            from .e6 import recover
            recover.run(root,c,chassis_profile=profile)
            (root/"status.json").write_text(json.dumps(dict(phase="recovered",live=True,sent=1)))
            return
        from .e6 import demo
        demo.run(root,c,mode=="run",strict_h3=args.strict_h3,chassis_profile=profile)
    except (RuntimeError,ValueError,OSError) as exc:
        raise SystemExit(f"Stopped: {exc}") from exc
    finally:
        report(root)
    if args.strict_h3:
        summary=json.loads((root/"summary.json").read_text())
        if summary["phase"]!="finished" or (mode=="run" and not summary["strict_h3_pass"]):
            raise SystemExit(f"Strict H3 incomplete: {summary}")
    if args.save_scene:
        cfg.check(json.loads((root/"summary.json").read_text())["phase"]=="finished","preview incomplete")
        names=("effective_config.yaml","metadata.json","reference.json","obs00/wire.json",
               "obs00/fk.json","obs00/reply.json")
        cfg.check(all((root/n).is_file() for n in names),"missing scene input")
        args.save_scene.mkdir(parents=True)
        (args.save_scene/"obs00").mkdir()
        for name in names:
            shutil.copyfile(root/name,args.save_scene/name)
        print("Private scene",args.save_scene,flush=True)


if __name__=="__main__":
    main()
