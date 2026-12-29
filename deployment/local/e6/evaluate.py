"""Private offline GPU evaluation. No ROS, transport, or actuator imports."""
import argparse
import json
from hashlib import sha256
from pathlib import Path
import time
import numpy as np
from .inputs import noise
from .live import decode
from .run import setup,describe,REV,STATS
from .settings import load,convert,canonical,check

LANGUAGE=[
    "Move the gripper forward.","Move the gripper backward.",
    "Move the gripper to the left.","Move the gripper to the right.",
    "Move the gripper up.","Move the gripper down.",
    "Open the gripper.","Close the gripper.","Keep the gripper still."]
SEEDS=(7,19,41,53,67,79,97,109,127,149)


def experiments(suite,ids,states,prompt):
    first,last=ids[0],ids[-1]
    if suite=="language":
        for seed in SEEDS:
            for i,text in enumerate(LANGUAGE):
                yield seed,str(i),first,states[first],True,text
    elif suite=="state":
        for seed in SEEDS[:3]:
            for i,index in enumerate(ids):
                x=states[index]
                wrong=states[ids[(i+1)%len(ids)]]
                for name,v in [("false",x),("zero",np.zeros_like(x)),("correct",x),
                               ("initial",states[first]),("wrong",wrong),("shuffled",x[[1,2,0,5,3,4,7,6]])]:
                    yield seed,name,index,v,name!="false",prompt
    elif suite=="vision":
        for seed in SEEDS[:3]:
            for label,im,st in [("fixed",first,first),("repeat",first,first),
                                  ("state",first,last),("image",last,first),("both",last,last)]:
                yield seed,label,im,states[st],True,prompt


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("run",type=Path)
    parser.add_argument("--checkpoint",type=Path,required=True)
    parser.add_argument("output",type=Path)
    parser.add_argument("--suite",choices=["language","state","vision","all","semantics"],default="all")
    parser.add_argument("--seed-count",type=int,choices=range(1,len(SEEDS)+1),default=None)
    a=parser.parse_args()
    if a.suite=="semantics":
        import sys
        sys.path.append(str(Path(__file__).resolve().parents[3]/"workspace_analysis"/"src"))
        from .semantics import evaluate
        return evaluate(a,LANGUAGE,SEEDS[:a.seed_count])
    if a.seed_count is not None:
        parser.error("--seed-count is for semantics only")
    c=load(a.run/"effective_config.yaml")
    ref=json.loads((a.run/"reference.json").read_bytes())
    paths=sorted(a.run.glob("obs*/wire.json"))
    check(paths and not a.output.exists(),"missing wire records or output exists")
    ids=sorted(set([0,len(paths)//2,len(paths)-1]))
    policy,fn,sp,bounds,_=setup(a.checkpoint,True,False)
    _,other,tok,_,_=setup(a.checkpoint,False,True)
    transforms={True:(fn,sp),False:(other,tok)}
    frames,states,keys={},{},{}
    prompt=c["experiment"]["prompt"]
    for index in ids:
        path=paths[index]
        meta,frames[index]=decode(path.read_bytes(),prompt)
        keys[index]=meta["id"]
        fk=np.array(json.loads(path.with_name("fk.json").read_bytes()))
        x,_=convert(c,fk,ref,bounds,meta["pulse"][5])
        check(np.allclose(x,json.loads(path.with_name("reply.json").read_bytes())["state"]),"state mismatch")
        states[index]=x
    with a.output.open("xb") as out:
        for suite in (["language","state","vision"] if a.suite=="all" else [a.suite]):
            for seed,label,index,x,flag,text in experiments(suite,ids,states,prompt):
                fn,sp=transforms[flag]
                z=noise(seed)
                obs={**frames[index],"observation/state":x,"prompt":text}
                desc=describe(text,x,fn(dict(obs)),sp,flag)
                check(not desc["truncated"],"prompt")
                policy._input_transform=fn
                t=time.monotonic()
                act=np.asarray(policy.infer(obs,noise=z.copy())["actions"])
                check(act.shape==(10,7) and np.isfinite(act).all(),"action shape")
                result=dict(suite=suite,label=label,seed=seed,id=keys[index],index=index,noise=sha256(z).hexdigest(),
                            enabled=flag,input=desc,prompt=text,action=act.tolist(),seconds=time.monotonic()-t,
                            openpi=REV,stats=STATS,execution_allowed=False)
                out.write(canonical(result)+b"\n")
                out.flush()
            print(suite,"complete",flush=True)


if __name__=="__main__":
    main()
