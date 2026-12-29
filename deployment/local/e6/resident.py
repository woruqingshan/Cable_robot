"""Loopback-only E6 True inference. No actuator or motion permission."""
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import json
import sys
import time
import numpy as np
from .inputs import workspace, state, noise
from .live import decode
from .run import setup, describe, REV, STATS


def serve(root,checkpoint):
    policy,transform,sp,bounds,device=setup(checkpoint,True,False)
    seed=7
    z=noise(seed)
    scale=(bounds[1,:3]-bounds[0,:3])/.2
    reference=None
    seen=set()
    trace={}
    original=policy._output_transform
    def capture(outputs):
        trace["raw"]=np.asarray(outputs["actions"]).copy()
        return original(outputs)
    policy._output_transform=capture

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self):
            nonlocal reference
            self.connection.settimeout(20)
            try:
                size=int(self.headers["Content-Length"])
                if self.path!="/v1/inspect" or not 0<size<8000000:
                    raise ValueError("bad request")
                body=self.rfile.read(size)
                d=json.loads(body)
                fk=np.asarray(json.loads(self.headers["X-FK"]),float)
                digest=sha256(body+self.headers["X-FK"].encode()).hexdigest()
                if d.get("capture_mode")!="live" or digest!=self.headers["X-Digest"]:
                    raise ValueError("live envelope required")
                meta,images=decode(body)
                key=meta["id"]
                if key in seen or fk.shape!=(4,4) or not np.isfinite(fk).all():
                    raise ValueError("duplicate ID or FK")
                seen.add(key)
                if reference is None:
                    reference=fk[:3,3].copy()
                x=state(workspace(fk,reference+np.array([[-.1]*3,[.1]*3]),bounds[:,:3]))
                obs={**images,"observation/state":x,"prompt":meta["prompt"]}
                desc=describe(meta["prompt"],x,transform(dict(obs)),sp,True)
                if desc["truncated"]:
                    raise ValueError("truncated")
                t=time.perf_counter()
                a=np.asarray(policy.infer(obs,noise=z.copy())["actions"])
                ms=(time.perf_counter()-t)*1000
                if a.shape!=(10,7) or trace["raw"].shape!=(10,32):
                    raise ValueError("output shape")
                reply=dict(meta,digest=digest,model="pi05_libero",enabled=True,adapter="E",
                           seed=seed,noise_sha=sha256(z).hexdigest(),openpi=REV,stats=STATS,
                           scale=scale.tolist(),reference=reference.tolist(),fk=fk.tolist(),
                           state=x.tolist(),a=a.tolist(),ms=ms,execution_allowed=False)
                record=dict(reply,**{"input":desc,"raw":trace["raw"].tolist()})
                with (root/"inference.jsonl").open("a") as f:
                    print(json.dumps(record,allow_nan=False),file=f,flush=True)
                print(key,round(ms,1),flush=True)
                data=json.dumps(reply,allow_nan=False).encode()
            except Exception as exc:
                print(repr(exc),flush=True)
                self.send_error(400)
                return
            self.send_response(200)
            self.send_header("Content-Type","application/json")
            self.send_header("Content-Length",str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    with HTTPServer(("127.0.0.1",19854),Handler) as server:
        print("RESIDENT",device,flush=True)
        server.serve_forever()


if __name__=="__main__":
    serve(*map(Path,sys.argv[1:]))
