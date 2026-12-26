"""Private E6 replay. Run tokenize first, then one switch value per process."""
import argparse
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import subprocess
import time
import numpy as np
from .inputs import read_pair, conditions, noise

REV = "c1e40ac360185778c98cf20da2820e22d2d415e7"
STATS = "b3a44bb2810436fb62917decaea58bd4d9110255df527dea21e8fd40c960bd84"


def configure(base, enabled):
    if not base.model.pi05 or base.model.discrete_state_input or base.model.action_horizon!=10 or base.data.extra_delta_transform:
        raise ValueError("unexpected baseline")
    return replace(base,model=replace(base.model,discrete_state_input=enabled))


def describe(prompt,x,inputs,tokenizer,enabled):
    norm = np.asarray(inputs["state"])[:8]
    bins = np.digitize(norm,np.linspace(-1,1,257)[:-1])-1
    clean = prompt.strip().replace("_"," ").replace("\n"," ")
    text = f"Task: {clean}, State: {' '.join(map(str,bins))};\nAction: " if enabled else clean
    ids = tokenizer.encode(text,add_bos=True)
    if not enabled:
        ids += tokenizer.encode("\n")
    actual = np.asarray(inputs["tokenized_prompt"])
    mask = np.asarray(inputs["tokenized_prompt_mask"],bool)
    if not np.array_equal(mask,np.arange(len(actual))<len(ids)) or actual[mask].tolist()!=ids[:len(actual)]:
        raise ValueError("unexpected tokenizer or mask")
    return dict(state=x.tolist(),normalized=norm.tolist(),model_input=np.asarray(inputs["state"]).tolist(),
                bins=bins.tolist(),text=text if enabled else clean+"\n",tokens=actual.tolist(),
                mask=mask.tolist(),length=int(mask.sum()),full_length=len(ids),truncated=len(ids)>len(actual))


def git(root,*args):
    return subprocess.check_output(["git","-C",str(root),*args],text=True).strip()


def setup(ckpt,enabled,tokens_only):
    from openpi.training import config, checkpoints
    from openpi import transforms as t
    from openpi.models import model
    from openpi.policies.policy import Policy
    import jax
    import jax.numpy as jnp
    src = Path(config.__file__).resolve().parents[3]
    if git(src,"rev-parse","HEAD")!=REV or git(src,"status","--porcelain","--","src/openpi"):
        raise ValueError("unexpected loaded OpenPI source")
    cfg = configure(config.get_config("pi05_libero"),enabled)
    data = cfg.data.create(cfg.assets_dirs,cfg.model)
    stats_path = ckpt/"assets"/data.asset_id/"norm_stats.json"
    if sha256(stats_path.read_bytes()).hexdigest()!=STATS or not data.use_quantile_norm:
        raise ValueError("unexpected normalization")
    stats = checkpoints.load_norm_stats(ckpt/"assets",data.asset_id)
    bounds = np.array([stats["state"].q01,stats["state"].q99])[:,:8]
    transforms = [t.InjectDefaultPrompt(None),*data.data_transforms.inputs,
                  t.Normalize(stats,use_quantiles=True),*data.model_transforms.inputs]
    tok, = [op for op in transforms if isinstance(op,t.TokenizePrompt)]
    if tok.discrete_state_input!=enabled:
        raise ValueError("switch lost")
    policy = None
    if not tokens_only:
        files = [p for p in ckpt.rglob("*") if p.is_file()]
        if (len(files),sum(p.stat().st_size for p in files))!=(16,12439085481) or jax.default_backend()!="gpu":
            raise ValueError("checkpoint inventory or GPU")
        # Same JAX path as policy_config, with stricter tree equality.
        params = model.restore_params(ckpt/"params",dtype=jnp.bfloat16)
        net = cfg.model.load(params,remove_extra_params=False)
        policy = Policy(net,transforms=transforms,output_transforms=[
            *data.model_transforms.outputs,t.Unnormalize(stats,use_quantiles=True),
            *data.data_transforms.outputs],metadata=cfg.policy_metadata)
    return policy,t.compose(transforms),tok.tokenizer._tokenizer,bounds,jax.devices()[0]


def replay(args):
    enabled = args.discrete_state_input=="true"
    if args.stage in ("scan","center") and not enabled:
        raise ValueError("scans require discrete state")
    if len(set(args.tasks)) != len(args.tasks):
        raise ValueError("duplicate task")
    pairs = [read_pair(args.data,i) for i in range(3)]
    poses = [np.asarray(m["nominal_fk"]) for m,_ in pairs]
    prompts = json.loads((args.data/"design.json").read_text())["prompts"]
    policy,transform,sp,bounds,device = setup(args.checkpoint,enabled,args.tokens_only)
    root = Path(__file__).resolve().parents[3]
    vocab = sha256(sp.serialized_model_proto()).hexdigest()
    identity = dict(vocab=vocab,git=git(root,"rev-parse","HEAD"),openpi=REV,stats=STATS,
                    checkpoint="pi05_libero",device=str(device),enabled=enabled,
                    stage=args.stage,bounds=bounds.tolist(),horizon=10,noise_shape=[10,32])
    if git(root,"status","--porcelain","--","deployment/local/e6"):
        raise ValueError("run from committed experiment code")
    trace = {}
    if policy:
        decode = policy._output_transform
        def capture(outputs):
            trace["raw"] = np.asarray(outputs["actions"]).copy()
            return decode(outputs)
        policy._output_transform = capture
    count = 0
    with args.output.open("x") as out:
        for i,(m,images) in enumerate(pairs):
            if i and args.stage!="mapping":
                break
            for task in args.tasks:
                for seed in ([7] if args.tokens_only else [7,19,41]):
                    z = noise(seed)
                    for label,flag,x in conditions(args.stage,poses,i,bounds):
                        if flag!=enabled:
                            continue
                        obs = {**images,"prompt":prompts[task],"observation/state":x}
                        inputs = transform(dict(obs))
                        if np.asarray(inputs["state"]).shape!=(32,) or not np.allclose(
                                inputs["state"][:8],(x-bounds[0])/(bounds[1]-bounds[0]+1e-6)*2-1):
                            raise ValueError("unexpected normalized state")
                        row = dict(identity,i=i,id=m["observation_id"],task=task,prompt=prompts[task],
                                   image_sha=[m["environment_rgb"],m["wrist_rgb"]],seed=seed,key=label,
                                   noise_sha=sha256(z).hexdigest(),outside=((x<bounds[0])|(x>bounds[1])).tolist(),
                                   **describe(prompts[task],x,inputs,sp,enabled))
                        if policy and not row["truncated"]:
                            start = time.perf_counter()
                            a = np.asarray(policy.infer(obs,noise=z.copy())["actions"])
                            ms = 1000*(time.perf_counter()-start)
                            if a.shape!=(10,7) or trace["raw"].shape!=(10,32):
                                raise ValueError("action contract")
                            mem = device.memory_stats() or {}
                            row.update(raw=trace["raw"].tolist(),a=a.tolist(),first=a[0].tolist(),
                                       ms=ms,cold=count==0,peak_bytes=mem.get("peak_bytes_in_use"))
                        print(json.dumps(row,allow_nan=False),file=out,flush=True)
                        if row["truncated"]:
                            raise ValueError("truncated prompt")
                        count += 1
    print(count,"token checks" if args.tokens_only else "inferences")


if __name__=="__main__":
    p = argparse.ArgumentParser()
    for name in ("data","checkpoint","output"):
        p.add_argument(name,type=Path)
    p.add_argument("--stage",choices=["pilot","scan","center","mapping"],default="pilot")
    p.add_argument("--discrete-state-input",choices=["false","true"],required=True)
    p.add_argument("--tasks",nargs="+",default=["A1"])
    p.add_argument("--tokens-only",action="store_true")
    replay(p.parse_args())
