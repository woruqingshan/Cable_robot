"""One JAX checkpoint, two verified input transforms. Serial requests on SSH loopback."""
from http.server import BaseHTTPRequestHandler,HTTPServer
from pathlib import Path
import json
import sys
import time
import zlib
import numpy as np
from . import settings as cfg
from .live import decode
from .inputs import noise
from .run import setup,describe,REV,STATS,git
from hashlib import sha256

clock=time.perf_counter


def serve(root,checkpoint):
    config=cfg.validate(cfg.load())
    enabled=config["model"]["state_enabled"]
    policy,transform,sp,bounds,device=setup(checkpoint,enabled,False)
    transforms={enabled:(transform,sp)}
    _,fn,tok,other,_=setup(checkpoint,not enabled,True)
    np.testing.assert_equal(bounds,other)
    transforms[not enabled]=(fn,tok)
    seen=set()
    refs={}
    original=policy._output_transform
    version=git(Path.cwd(),"rev-parse","HEAD")

    class Handler(BaseHTTPRequestHandler):
        def reply(self,obj,status=200):
            data=cfg.canonical(obj)
            self.send_response(status)
            self.send_header("Content-Type","application/json")
            self.send_header("Content-Length",str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            self.reply(dict(model="pi05_libero",states=[True,False],version=version,device=str(device),
                            port=19854,requests=len(seen),protocol=12))

        def do_POST(self):
            try:
                self.reply(self.process())
            except Exception as exc:
                print(repr(exc),flush=True)
                self.reply(dict(error=str(exc)[:250]),400)

        def process(self):
            start=clock()
            self.connection.settimeout(config["network"]["receive_timeout_s"])
            size=int(self.headers["Content-Length"])
            cfg.check(self.path=="/v12" and 0<size<8000000,"request")
            packet=self.rfile.read(size)
            received=clock()
            cfg.check(sha256(packet).hexdigest()==self.headers["X-Digest"],"payload")
            header,body=zlib.decompress(packet).split(b"\n",1)
            h=json.loads(header)
            c=cfg.validate(h["config"])
            key=h["run"]
            identity=cfg.digest([c,h["reference"]])
            cfg.check(refs.setdefault(key,identity)==identity,"run configuration changed")
            meta,images=decode(body,c["experiment"]["prompt"])
            cfg.check(meta["id"] not in seen,"duplicate")
            seen.add(meta["id"])
            fk=np.array(h["fk"])
            cfg.check(fk.shape==(4,4) and np.isfinite(fk).all(),"FK")
            state_start=clock()
            x,geometry=cfg.convert(c,fk,h["reference"],bounds,meta["pulse"][5])
            flag=c["model"]["state_enabled"]
            seed=c["model"]["seed"]
            z=noise(seed)
            fn,tok=transforms[flag]
            data={**images,"observation/state":x,"prompt":meta["prompt"]}
            tm=dict(receive=received-start,decode=state_start-received,state=clock()-state_start)
            trace={}
            def inputs(obs):
                t=clock()
                result=fn(obs)
                trace["input"]=describe(meta["prompt"],x,result,tok,flag)
                cfg.check(not trace["input"]["truncated"],"truncated prompt")
                tm["tokenizer_pipeline"]=clock()-t
                return result
            def outputs(out):
                t=clock()
                trace["raw"]=np.asarray(out["actions"]).copy().tolist()
                result=original(out)
                tm["output"]=clock()-t
                return result
            policy._input_transform=inputs
            policy._output_transform=outputs
            t=clock()
            act=np.asarray(policy.infer(data,noise=z.copy())["actions"])
            tm["policy"]=clock()-t
            tm["gpu_pipeline"]=tm["policy"]-tm["tokenizer_pipeline"]-tm["output"]
            cfg.check(act.shape==(10,7) and np.isfinite(act).all(),"action")
            r=dict(meta,**geometry,id_digest=identity,run=key,digest=self.headers["X-Digest"],model="pi05_libero",
                   enabled=flag,adapter=c["state"]["adapter"],action_adapter=c["action"]["adapter"],seed=seed,
                   noise_sha=sha256(z).hexdigest(),openpi=REV,stats=STATS,version=version,fk=h["fk"],
                   state=x.tolist(),reference=h["reference"],a=act.tolist(),ms=1000*tm["policy"],
                   timing=tm,execution_allowed=False,normalized=trace["input"]["normalized"],bins=trace["input"]["bins"],
                   tokens=trace["input"]["tokens"],mask=trace["input"]["mask"])
            with (root/"inference.jsonl").open("ab") as f:
                f.write(cfg.canonical(dict(r,config=c,**trace))+b"\n")
            print(key,meta["id"],flag,seed,r["ms"],flush=True)
            tm["server"]=clock()-start
            return r

    with HTTPServer(("127.0.0.1",19854),Handler) as server:
        print("READY",device,version,flush=True)
        server.serve_forever()


if __name__=="__main__":
    serve(*map(Path,sys.argv[1:]))
