"""Offline matched prompts on private JetRover preview scenes. No ROS or command path."""
import json
from hashlib import sha256
from pathlib import Path
import numpy as np

from .inputs import noise
from .live import decode
from .run import setup, describe, REV, STATS
from .settings import load, convert, canonical, check
from workspace_analysis.retargeting.source_action import interpret_step


SCENES = ("left", "center", "right", "up", "down", "absent", "yl_br", "bl_yr")
YELLOW = "Move the gripper towards the yellow Ethernet cable connector."
TASKS = {
    "yellow": YELLOW, "repeat": YELLOW,
    "blue": YELLOW.replace("yellow", "blue"),
    "paraphrase": "Reach for the yellow network cable plug.",
    "pick_yellow": "Pick up the yellow Ethernet cable connector.",
    "pick_blue": "Pick up the blue Ethernet cable connector.",
}
NAMES = ("forward", "backward", "left", "right", "up", "down", "open", "close", "still")


def translations(actions, geometry):
    """For E and zero tool lever only. Match E step lengths to isolate direction."""
    scale = np.asarray(geometry["scale"])
    rotation = np.asarray(geometry["base"])[:3, :3]
    check(scale.shape == (3,) and np.all(scale > 0) and
          np.allclose(np.asarray(geometry["tool"])[:3, 3], 0), "expected E geometry")
    src = 1000 * np.array([interpret_step(row, i).translation_source_base_m
                           for i, row in enumerate(actions)])
    e = (src / scale) @ rotation
    length = np.linalg.norm(src, axis=1, keepdims=True)
    gain = np.divide(np.linalg.norm(e, axis=1, keepdims=True), length,
                     out=np.zeros_like(length), where=length > 0)
    return dict(osc_mm=src.tolist(), e_mm=e.tolist(), aligned_mm=((src @ rotation)*gain).tolist())


def read_scene(root, bounds):
    c = load(root/"effective_config.yaml")
    check(c["action"]["adapter"] == c["state"]["adapter"] == "E", "expected E/E")
    ref = json.loads((root/"reference.json").read_bytes())
    folder = root/"obs00"
    meta, frames = decode((folder/"wire.json").read_bytes(), c["experiment"]["prompt"])
    reply = json.loads((folder/"reply.json").read_bytes())
    fk = json.loads((folder/"fk.json").read_bytes())
    check(meta["id"] == reply["id"] and meta["images"] == reply["images"] and
          meta["pulse"] == reply["pulse"] and fk == reply["fk"], "scene mismatch")
    x, geom = convert(c, np.array(fk), ref, bounds, meta["pulse"][5])
    check(np.allclose(x, reply["state"]) and np.allclose(geom["scale"], reply["scale"]),
          "state or scale mismatch")
    identity = [ref["reference_pose"], c["calibration"]["source_from_base_rotation"],
                c["state"]["workspace_half_extent_m"], c["gripper"]]
    return meta, frames, x, geom, identity


def sample(policy, transform, sp, frames, x, flag, prompt, seed):
    z = noise(seed)
    trace = {}
    def capture(obs):
        result = transform(obs)
        desc = describe(prompt, x, result, sp, flag)
        check(not desc["truncated"], "prompt truncated")
        trace["input"] = desc
        return result
    policy._input_transform = capture
    obs = {**frames, "observation/state":x.copy(), "prompt":prompt}
    a = np.asarray(policy.infer(obs, noise=z.copy())["actions"])
    check(a.shape == (10, 7) and np.isfinite(a).all(), "invalid action")
    return dict(prompt=prompt, seed=seed, enabled=flag, noise=sha256(z).hexdigest(),
                input=trace["input"], action=a.tolist(), execution_allowed=False)


def paired(rows, scene, flag, seed):
    """Within-scene measures. Axis signs are hypotheses in base_link."""
    pairs = [("forward","backward",0), ("left","right",1), ("up","down",2),
             ("yellow","blue",1), ("pick_yellow","pick_blue",1),
             ("yellow","repeat",1), ("yellow","paraphrase",1), ("yellow","still",1)]
    result = dict(scene=scene, enabled=flag, seed=seed, pairs={}, yellow=rows["yellow"]["e_mm"])
    for first, second, axis in pairs:
        a,b = rows[first],rows[second]
        delta = np.asarray(a["action"])-b["action"]
        stats = dict(token_change=a["input"]["tokens"]!=b["input"]["tokens"],
                     native_l2=float(np.linalg.norm(delta)))
        for key in ("osc_mm","e_mm","aligned_mm"):
            m,n = np.asarray(a[key]),np.asarray(b[key])
            stats[key] = {str(h):float((m[:h,axis]-n[:h,axis]).sum()) for h in (1,3,5,10)}
        u,v = a["e_mm"][0][axis],b["e_mm"][0][axis]
        stats.update(axis_flip=bool(u*v<0), signed_hit=bool(u>0>v))
        result["pairs"][first+"-"+second] = stats
    result["open_close_hit"] = bool(rows["open"]["action"][0][6]<0<rows["close"]["action"][0][6])
    return result


def summarize(groups):
    result = {}
    for flag in (True,False):
        trials = [g for g in groups if g["enabled"] == flag]
        def mean(seq):
            return float(np.mean(list(seq)))
        key = "yellow-blue"
        rec = dict(paired_trials=len(trials),
                   repeat_l2=mean(g["pairs"]["yellow-repeat"]["native_l2"] for g in trials),
                   color_l2=mean(g["pairs"][key]["native_l2"] for g in trials),
                   color_token_changes=sum(g["pairs"][key]["token_change"] for g in trials),
                   open_close_hits=sum(g["open_close_hit"] for g in trials))
        rec["axis_hits"] = {k:sum(g["pairs"][k]["signed_hit"] for g in trials)
                            for k in ("forward-backward","left-right","up-down")}
        samples = {name:np.array([g["yellow"] for g in sorted(trials,key=lambda t:t["seed"])
                                  if g["scene"]==name]) for name in {g["scene"] for g in trials}}
        rec["seed_std_mm"] = {name:a[:,0].std(axis=0).tolist() for name,a in samples.items()}
        rec["mean_first_mm"] = {name:a[:,0].mean(axis=0).tolist() for name,a in samples.items()}
        rec["single_target"] = {}
        for pos,neg,axis in (("left","right",1),("up","down",2)):
            if pos in samples and neg in samples:
                rec["single_target"][pos+"-"+neg] = {
                    str(h): (samples[pos][:,:h,axis]-samples[neg][:,:h,axis]).sum(axis=1).tolist()
                    for h in (1,3,5,10)}
        swaps = {(g["scene"],g["seed"]):g["pairs"][key] for g in trials}
        seeds = sorted({g["seed"] for g in trials})
        if all((scene,s) in swaps for scene in ("yl_br","bl_yr") for s in seeds):
            rec["swap"] = {}
            for h in ("1","3","5","10"):
                a = np.array([swaps["yl_br",s]["e_mm"][h] for s in seeds])
                b = np.array([swaps["bl_yr",s]["e_mm"][h] for s in seeds])
                rec["swap"][h] = dict(both_correct=int(((a>0)&(b<0)).sum()),
                                      seeds=len(seeds), contrast_mm=((a-b)/2).tolist())
        result[str(flag)] = rec
    return result


def evaluate(args, language, seeds):
    paths = [(k,args.run/k) for k in SCENES if (args.run/k).is_dir()]
    if not paths and (args.run/"obs00/wire.json").is_file():
        paths = [("single",args.run)]
    summary = Path(str(args.output)+".summary.json")
    check(paths and not args.output.exists() and not summary.exists(),"missing inputs or output exists")
    policy,fn,sp,bounds,_ = setup(args.checkpoint,True,False)
    _,other,tok,other_bounds,_ = setup(args.checkpoint,False,True)
    np.testing.assert_equal(bounds,other_bounds)
    scenes = {k:read_scene(p,bounds) for k,p in paths}
    check(len({canonical(v[4]) for v in scenes.values()})==1,"use one reference and calibration")
    check(len({v[0]["id"] for v in scenes.values()})==len(scenes),"duplicate observation")
    anchor = next(iter(scenes.values()))[2]
    prompts = dict(zip(NAMES,language),**TASKS)
    groups = []
    print("scenes",list(scenes),"calls",len(scenes)*len(seeds)*2*len(prompts),flush=True)
    with args.output.open("xb") as out:
        for scene,(meta,frames,x,geom,_) in scenes.items():
            for flag,transform,tokenizer in ((True,fn,sp),(False,other,tok)):
                for seed in seeds:
                    rows = {}
                    for label,text in prompts.items():
                        # Fixed measured state isolates visual and language changes across scenes.
                        row = sample(policy,transform,tokenizer,frames,anchor,flag,text,seed)
                        row.update(translations(row["action"],geom),scene=scene,label=label,
                                   id=meta["id"],image_sha=meta["images"],measured_state=x.tolist(),
                                   fixed_state=anchor.tolist(),openpi=REV,stats=STATS,geometry=geom)
                        out.write(canonical(row)+b"\n")
                        rows[label] = row
                    out.flush()
                    groups.append(paired(rows,scene,flag,seed))
            print("complete",scene,flush=True)
    result = summarize(groups)
    with summary.open("x") as f:
        json.dump(dict(scenes=list(scenes),anchor_scene=paths[0][0],summary=result,groups=groups),
                  f,allow_nan=False,indent=2)
    print(result,summary,flush=True)
