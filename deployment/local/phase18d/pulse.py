"""Audit pulse conversion separately from IK without modifying candidates."""
from pathlib import Path
import gzip,json,sys
from collections import Counter
import numpy as np
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase1_adapter import NAMES,URDF

def audit(d):
    tr=rig()
    rows=list(map(json.loads,gzip.open(d/'rows.jsonl.gz','rt')))
    groups={}
    for key in ['A_all']+sorted({x['key'] for x in rows}):
        xs=[r for r in rows if r['key']==key or
            (key=='A_all' and r['key'].startswith('A') and '.' not in r['key'])]
        errors=Counter()
        for x in xs:
            for z in x['ik']:
                if z['accepted'] and z['pulse'] is None:
                    q=np.asarray(z['q'])
                    try:
                        tr.a.encode(q[None,:],names=NAMES,units='absolute_rad',model_sha=URDF)
                    except ValueError as e:
                        errors[str(e)+' nearest J'+str(1+np.argmax(abs(q)))]+=1
                    else:raise ValueError('inconsistent conversion')
        passes=[sum(x['n']>=h and all(z['pulse'] for z in x['ik'][:h]) for x in xs)
                for h in (1,3,5,6,10)]
        groups[key]=dict(passes=passes,refused_steps=errors,
                         complete_seeds=Counter(x['seed'] for x in xs if x['n']==10))
    return groups

if __name__=='__main__':
    d=Path(sys.argv[1])
    result=audit(d)
    print(result['A_all'])
    (d/'pulse_audit.json').write_text(json.dumps(result,indent=1))
