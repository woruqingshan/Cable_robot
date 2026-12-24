import json,sys
from pathlib import Path
from deployment.local.phase18 import observation,codec,ResearchObservation
from deployment.local.analyze_phase12_drift import rig
t=Path(sys.argv[1])
tr=rig()
valid=[]
for f in sorted(t.glob('paired/run*/observation_*.json')):
    o=codec.loads(f.read_bytes(),ResearchObservation)
    if len(o.images)!=2:continue
    d=observation(o,tr)
    for k in ['environment_rgb','wrist_rgb']:d[k]=d[k].sha256
    valid.append((f,d))
print(len(valid))
assert len(valid)>=5
for k in ['environment_rgb','wrist_rgb']:assert len(set(d[k] for f,d in valid))==len(valid)
for i,j in enumerate([0,len(valid)//2,-1]):
    (t/f'{i}.json').write_bytes(valid[j][0].read_bytes())
(t/'meta.json').write_text(json.dumps([d for f,d in valid],indent=1))
