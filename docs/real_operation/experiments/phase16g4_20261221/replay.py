import json,sys,numpy as np
from pathlib import Path
from deployment.local.phase16g4_supervision import raw_decision
d,w=map(Path,sys.argv[1:])
def load(name):return list(map(json.loads,(d/name).open()))
e=load('events.jsonl')
v=load('sync.jsonl')
a=next(x for x in e if x['event']=='validated')['plan']
p=None
rows=[]
for x in e:
 if x['event']!='tracking':continue
 r=raw_decision(a["start"],a["pulse"],x["pulse"],json.load(open(d.parent/'requestA.json'))['region']['arm_pulse'],p)
 rows.append(dict(t=x['mono_ns'],pulse=x['pulse'],decision=r))
 if r['stop']:break
 p=x['pulse']
info=json.load(open(d/'incident.json'))
stamp=info['j4_response_ns']
q=[x for x in v if x.get('responses')]
i=min(range(len(q)),key=lambda n:abs(q[n]['responses'][3][2]-stamp))
dt=(q[i+1]['responses'][3][2]-stamp)/1e9
r=dict(causal=rows,retrospective=dict(bracket=[x["row"][6] for x in q[i-2:i+3]],
 optical_px=info["observed_px"],label="ISOLATED_READING_AFTER_STOP",
 next_j4_s=dt,nominal_extra_pulse=5*dt,physical_bound=None))
print(rows[-1],r['retrospective'])
(w/'replay.json').write_text(json.dumps(r,indent=1)+'\n')
