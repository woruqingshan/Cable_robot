"""D1 offline GPU batch. Run inside the checked Phase 1.8 environment."""
import time,json,sys,hashlib,itertools
from pathlib import Path
import numpy as np
from PIL import Image
from vla_server.policies.pi05_libero import Pi05LiberoPolicyAdapter
from vla_server.config import load_config
from vla_protocol import codec
from vla_protocol.research import ResearchObservation

root=Path(sys.argv[1])
backend=Pi05LiberoPolicyAdapter(load_config(root/'config.yaml').policy)
backend.start()
policy=backend.policy
print('loaded',flush=True)
frames=[]
for i in range(3):
    o=codec.loads((root/f'{i}.json').read_bytes(),ResearchObservation)
    assert len(set(im.sha256 for im in o.images))==2 and not o.simulated and not o.execution_enabled
    x=backend.camera.bind(o).images
    x.update({'observation/state':np.zeros(8,np.float32),'prompt':'Lift the gripper above the table.'})
    frames.append(x)
    m=policy._input_transform(dict(x))
    print(o.request_id,m['image_mask'],flush=True)
    for k in ['base_0_rgb','left_wrist_0_rgb']:
        Image.fromarray(np.asarray(m['image'][k])).save(root/f'{i}_{k}.png')

prompts={'A'+str(i+1):'Move the gripper toward the '+p+'.' for i,p in enumerate([
'leftmost yellow Ethernet port','rightmost yellow Ethernet port','blue Ethernet port',
'leftmost Ethernet port','rightmost Ethernet port','center of the router',
'second yellow Ethernet port from the left','third yellow Ethernet port from the left','router'])}
prompts.update(L='Lift the gripper above the table.',
 B1='Move the gripper toward the first yellow port from the left.',
 B2='Move the gripper toward the leftmost Ethernet port on the router.',
 B3='Move the gripper toward the Ethernet port to the right of the four yellow ports.',
 Y='Move the gripper toward a yellow Ethernet port.',
 E1='Insert the Ethernet cable into the leftmost yellow port.',
 E2='Insert the Ethernet cable into the blue port.',
 E3='Unplug the Ethernet cable from the router.',E4='Grasp the Ethernet connector.')
roles=['observation/image','observation/wrist_image']
centers=[[(243,112),(254,113),(265,114),(276,114),(301,116),(393,110)],
         [(282,277),(318,274),(353,272),(389,270),(479,265),(739,275)]]
crops=[[136,0,430,171],[201,31,369,133]]
def variants(x):
    for k in prompts:
        yield k,k,x
    for k,t in [('A1',0),('A3',4),('Y',0)]:
        for c,key in enumerate(roles):
            for label,j in [('target',t),('other',4-t),('background',5)]:
                u,v=centers[c][j]
                w,h=((6,5),(20,16))[c]
                a=x[key].copy()
                a[v-h:v+h,u-w:u+w]=127
                yield f'{k}.{c}.{label}',k,{**x,key:a}
    for k in ('A1','A2','A3','A7','A8'):
        for j,(l,t,r,b) in enumerate(crops):
            yield f'{k}.crop{j}',k,{**x,roles[0]:x[roles[0]][t:b,l:r].copy()}
    yield 'repeat','A1',x

def sha(a):return hashlib.sha256(np.asarray(a).tobytes()).hexdigest()
seeds=[7,19,41,59,73,89,101,127,149,163]
original=policy.infer
def run():
    with (root/'actions.jsonl').open('x') as out:
        for si,seed in enumerate(seeds):
            noise=np.random.default_rng(seed).standard_normal((10,32)).astype(np.float32)
            for i,x in enumerate(frames):
                o=codec.loads((root/f'{i}.json').read_bytes(),ResearchObservation)
                first=None
                for key,p,images in variants(x):
                    f=dict(images,prompt=prompts[p])
                    start=time.perf_counter()
                    if key.startswith(('A','B','E','L','Y')) and '.' not in key:
                        backend.camera.reset()
                        policy.infer=lambda z:original(z,noise=noise)
                        chunk=backend.predict(o.model_copy(update={'instruction':prompts[p]}))
                        a=np.asarray(chunk.values)
                        if key=='A1' and si==0:
                            (root/f'chunk{i}.json').write_text(chunk.model_dump_json())
                    else:
                        a=original(f,noise=noise)['actions']
                    elapsed=time.perf_counter()-start
                    assert a.shape==(10,7) and np.isfinite(a).all()
                    if key=='A1':first=a
                    if key=='repeat':np.testing.assert_allclose(first,a,rtol=0,atol=1e-6)
                    row=dict(i=i,id=o.request_id,key=key,prompt=prompts[p],seed=seed,noise_sha=sha(noise),
                             images=[sha(f[k]) for k in roles],a=a.tolist(),elapsed_s=elapsed)
                    out.write(json.dumps(row)+'\n')
                out.flush()
                print('done',seed,i,flush=True)
            if si==2:print('SMOKE_PASS',flush=True)
    (root/'design.json').write_text(json.dumps(dict(prompts=prompts,centers=centers,crops=crops,seeds=seeds)))
run()
