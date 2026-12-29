"""Single real ResearchObservation, isolated E6 policies. No actuation."""
from hashlib import sha256
from pathlib import Path
import json
import sys
import time
import numpy as np
from .inputs import conditions, noise
from .run import setup, describe, REV, STATS, git

PROMPT="Move the gripper towards the yellow Ethernet cable connector."


def decode(body,prompt=PROMPT):
    from vla_protocol import codec
    from vla_protocol.research import ResearchObservation
    from vla_server.libero_camera import LiberoCameraAdapter, LiberoCameraConfig
    o=codec.loads(body,ResearchObservation)
    if (o.simulated or o.execution_enabled or o.execution_allowed or o.gripper.simulated
        or o.instruction!=prompt or o.model_id!="pi05_libero" or not o.feedback_report["complete"]
        or len({i.sha256 for i in o.images})!=2):
        raise ValueError("expected live dual-camera inspection")
    pulses=[c["raw_pulse"] for c in o.feedback_report["channels"]]
    if pulses!=o.conversion_evidence["raw_pulses"]:
        raise ValueError("pulse mismatch")
    images=LiberoCameraAdapter(LiberoCameraConfig(allow_host_receive_diagnostic=True)).bind(o).images
    meta=dict(id=o.request_id,prompt=o.instruction,pulse=pulses,joints=o.joints.positions,
              gripper=o.gripper.position,sha=sha256(body).hexdigest(),
              images={i.camera_id:[i.width,i.height,sha256(i.payload()).hexdigest()] for i in o.images})
    return meta,images


def receive(root):
    from http.server import BaseHTTPRequestHandler,HTTPServer
    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            self.connection.settimeout(30)
            size=int(self.headers["Content-Length"])
            if self.path!="/v1/inspect" or not 0<size<=8000000:
                self.send_error(400)
                return
            body=self.rfile.read(size)
            meta,_=decode(body)
            if meta["sha"]!=self.headers["X-SHA256"]:
                raise ValueError("transport checksum")
            with (root/"request.json").open("xb") as f:
                f.write(body)
            (root/"receipt.json").write_text(json.dumps(meta))
            self.send_response(200)
            self.end_headers()
            self.wfile.write(json.dumps(meta).encode())
    with HTTPServer(("127.0.0.1",19853),Handler) as server:
        server.timeout=180
        print("LISTEN",flush=True)
        server.handle_request()


def run(root,ckpt,enabled):
    meta,images=decode((root/"request.json").read_bytes())
    T=np.asarray(json.loads((root/"fk.json").read_text()))
    policy,transform,sp,bounds,device=setup(ckpt,enabled,False)
    pose=[T]
    pilot={k:x for k,flag,x in conditions("pilot",pose,0,bounds)}
    mapped={k:x for k,flag,x in conditions("mapping",pose,0,bounds)}
    cases={"G2":"B0","G3":"B1","G3r":"B1r","G4":"B2","G5":"B5","G6":"B6"} if enabled else {"G0":"A0","G1":"A1","G1r":"A1r"}
    states={k:pilot[v] for k,v in cases.items()}
    def prepare(x):
        obs={**images,"prompt":PROMPT,"observation/state":x}
        inputs=transform(dict(obs))
        np.testing.assert_allclose(inputs["state"][:8],2*(x-bounds[0])/(bounds[1]-bounds[0]+1e-6)-1,atol=1e-5)
        return obs,describe(PROMPT,x,inputs,sp,enabled)
    changes={}
    if enabled:
        ref=prepare(states["G3"])[1]
        for k,j in [("G4",0),("G5",3),("G6",6)]:
            desc=prepare(states[k])[1]
            if desc["tokens"]==ref["tokens"]:
                changes[k]=desc["state"]
                states[k]=states["G3"].copy()
                states[k][j]=bounds[:,j].mean()
                if prepare(states[k])[1]["tokens"]==ref["tokens"]:
                    raise ValueError("unchanged perturbation")
    identity=dict(**meta,openpi=REV,stats=STATS,vocab=sha256(sp.serialized_model_proto()).hexdigest(),
                  git=git(Path(__file__).resolve().parents[3],"rev-parse","HEAD"),enabled=enabled,
                  bounds=bounds.tolist(),device=str(device),changes=changes,original=pilot["A1"].tolist())
    trace={}
    decode_out=policy._output_transform
    def capture(outputs):
        trace["raw"]=np.asarray(outputs["actions"]).copy()
        return decode_out(outputs)
    policy._output_transform=capture
    sample=policy._sample_actions
    def verify(*args,**kwargs):
        obs=args[1]
        for name in ("state","tokenized_prompt","tokenized_prompt_mask"):
            trace[name]=np.asarray(getattr(obs,name))[0]
        return sample(*args,**kwargs)
    policy._sample_actions=verify
    with (root/("true.jsonl" if enabled else "false.jsonl")).open("x") as out:
        def batch(group):
            result={}
            for seed in (7,19,41):
                z=noise(seed)
                for k,x in group.items():
                    obs,desc=prepare(x)
                    if desc["truncated"]:
                        raise ValueError("truncated prompt")
                    start=time.perf_counter()
                    a=np.asarray(policy.infer(obs,noise=z.copy())["actions"])
                    ms=(time.perf_counter()-start)*1000
                    for name,key in [("state","model_input"),("tokenized_prompt","tokens"),("tokenized_prompt_mask","mask")]:
                        expected=np.asarray(desc[key],dtype=trace[name].dtype) if name=="state" else desc[key]
                        np.testing.assert_array_equal(trace[name],expected)
                    desc["model_input"]=trace["state"].tolist()
                    if a.shape!=(10,7) or trace["raw"].shape!=(10,32):
                        raise ValueError("action shape")
                    row=dict(identity,**desc,key=k,seed=seed,noise_sha=sha256(z).hexdigest(),
                             outside=((x<bounds[0])|(x>bounds[1])).tolist(),raw=trace["raw"].tolist(),
                             a=a.tolist(),ms=ms,execution_allowed=False)
                    print(json.dumps(row,allow_nan=False),file=out,flush=True)
                    print(k,seed,round(ms,2),flush=True)
                    result[k,seed]=a
            return result
        actions=batch(states)
        if enabled and any(np.linalg.norm(actions["G3",s]-actions["G2",s])>
                           np.linalg.norm(actions["G3",s]-actions["G3r",s]) for s in (7,19,41)):
            batch({k:mapped["E6-"+str(i)] for k,i in zip("BCD",(3,4,5))})


if __name__=="__main__":
    path=Path(sys.argv[1])
    if sys.argv[2]=="receive":
        receive(path)
    else:
        run(path,Path(sys.argv[3]),{"true":True,"false":False}[sys.argv[2]])
