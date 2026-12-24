"""Private CPU/GPU diagnostic harness. No robot publisher or execution endpoint."""
import hashlib, json, os, sys, time, traceback
from http.server import HTTPServer, BaseHTTPRequestHandler
from pathlib import Path
import numpy as np
from vla_protocol import codec
from vla_protocol.research import ResearchObservation
from vla_server.config import load_config
from vla_server.policies.pi05_libero import Pi05LiberoPolicyAdapter

clock = time.perf_counter
env, wrist = 'observation/image', 'observation/wrist_image'
state = 'observation/state'
root = Path(sys.argv[1])
cfg = load_config(root/'config.yaml')
backend = Pi05LiberoPolicyAdapter(cfg.policy)
backend.start()
print('GPU', backend.runtime_info, flush=True)
policy = backend.policy
original = policy.infer
sample = policy._sample_actions
timing = {}


def measured(*args, **kw):
    timing['gpu_start'] = clock()
    y = sample(*args, **kw)
    y.block_until_ready()
    timing['gpu_end'] = clock()
    timing['raw'] = np.asarray(y)[0].tolist()
    return y


policy._sample_actions = measured


def infer(frame, seed=7):
    noise = np.random.default_rng(seed).standard_normal((10,32)).astype(np.float32)
    t = clock()
    result = original(frame, noise=noise)
    end = clock()
    a = result['actions']
    if a.shape != (10,7) or not np.isfinite(a).all():
        raise ValueError('invalid chunk')
    timing.update(total=end-t, gpu=timing['gpu_end']-timing['gpu_start'],
                  pre=timing['gpu_start']-t, post=end-timing['gpu_end'])
    return result


def decode(b):
    o = codec.loads(b, ResearchObservation)
    if (o.model_id != 'pi05_libero' or o.execution_enabled or o.execution_allowed
            or o.simulated or len({i.sha256 for i in o.images}) != 2):
        raise ValueError('real dual inspection only')
    return o


def frame(o):
    backend.camera.reset()
    x = backend.camera.bind(o).images
    return dict(x, prompt=o.instruction, **{state:np.zeros(8,np.float32)})


body = (root/'replay.json').read_bytes()
base = frame(decode(body))
policy.infer = infer
direct = infer(base)['actions']
cold = timing['total']
warm = infer(base)['actions']
print('DIRECT', cold, timing['total'], np.max(abs(warm-direct)),flush=True)
backend.camera.reset()

def summary(x, seed):
    model = policy._input_transform(dict(x))
    return dict(a=infer(x,seed)['actions'].tolist(), prompt=x['prompt'],
                state=x[state].tolist(), normalized=model['state'].tolist(),
                tokens=hashlib.sha256(model['tokenized_prompt'].tobytes()).hexdigest())


def compare(live, candidate):
    prompts = ['Move the gripper '+s+'.' for s in ('to the left','to the right','upward','downward')]
    prompts += ['Open the gripper.', 'Close the gripper.',
                'Insert the Ethernet cable into the router.',
                'Unplug the Ethernet cable from the router.', 'Lift the gripper above the table.']
    variants = {'P'+str(i):dict(live,prompt=p) for i,p in enumerate(prompts)}
    z = np.zeros_like
    for i,(e,w) in enumerate([(live[env],live[wrist]),(z(live[env]),live[wrist]),
            (live[env],z(live[wrist])),(z(live[env]),z(live[wrist])),
            (base[env],live[wrist]),(live[env],base[wrist]),(live[wrist],live[wrist])]):
        variants['V'+str(i)] = {**live,env:e,wrist:w}
    variants['repeat'] = live
    for i,s in enumerate([live[state], candidate, [.1,0,0,0,0,0,0,0],
                          [0,0,0,.2,0,0,0,0], [0]*6+[.02,-.02]]):
        variants['S'+str(i)] = {**live,state:np.array(s,np.float32)}
    return {seed:{k:summary(x,seed) for k,x in variants.items()} for seed in (7,19,41)}


class Handler(BaseHTTPRequestHandler):
    def do_POST(self):
        if self.path != '/v1/inspect':
            return self.send_error(404)
        try:
            self.connection.settimeout(60)
            size = int(self.headers["Content-Length"])
            if not 0 < size <= 5000000:
                return self.send_error(413)
            b = self.rfile.read(size)
            if len(b) != size:
                raise ValueError("incomplete observation")
            start = clock()
            o = decode(b)
            mode = self.headers['X-Mode']
            if mode == 'replay':
                if b != body:
                    raise ValueError("replay digest mismatch")
                backend.camera.reset()
            elif mode != 'live':
                raise ValueError('mode')
            chunk = backend.predict(o)
            end = clock()
            (root/(str(o.request_id)+'.json')).write_bytes(b)
            record = dict(mode=mode,server=end-start,**timing)
            if mode=='replay':
                record.update(direct=direct.tolist(),cold=cold,warm=warm.tolist())
            response = json.dumps(dict(chunk=chunk.model_dump(mode='json'),record=record),
                                  allow_nan=False).encode()
            self.send_response(200)
            self.end_headers()
            self.wfile.write(response)
        except Exception:
            traceback.print_exc()
            self.send_error(400)


with HTTPServer(('127.0.0.1',19853),Handler) as server:
    server.timeout = 1
    while not (root/'compare.json').exists():
        server.handle_request()
    args=json.loads((root/'compare.json').read_text())
    live=frame(decode((root/(args['id']+'.json')).read_bytes()))
    result=compare(live,args['candidate'])
    (root/'result.json').write_text(json.dumps(result,allow_nan=False))
