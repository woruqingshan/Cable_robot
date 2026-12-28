"""Offline I7 screens and directional summaries. No hardware interface."""
from collections import defaultdict
import numpy as np
from deployment.local.phase14_taskspace import solve_step
from deployment.local.phase16i6 import endpoint

STROKES={'+X':[10,0,0],'-X':[-10,0,0],'+Z':[0,0,10],'-Z':[0,0,-10]}


def screen(tr,p,region):
    result={}
    for label,mm in STROKES.items():
        row={}
        g=tr.fk(p).copy()
        g[:3,3]+=np.array(mm)/1000
        try:
            solve_step(tr,p,g,False,row)
            endpoint(tr,p,dict(reference=None,mm=mm,seconds=2),region)
            row['screen']='kinematics_only'
        except ValueError as exc:
            row['screen']=str(exc)
        result[label]={k:row[k] for k in ('screen','pulse','rounded_error','ik_error') if k in row}
    return result


def summary(rows):
    """Call separately per matched setup. Freeze A/B outside relative groups."""
    groups=defaultdict(list)
    for r in rows:
        if not r['complete'] or r['gap_count']:
            continue
        direction=next((k for k,d in STROKES.items() if np.allclose(r['cmd'],d,atol=1e-6)),None)
        if direction and r['duration']==2 and r['reference_pulses'] is None:
            groups[direction].append(r)
    def stats(values):
        x=np.array(values)
        return dict(mean=float(x.mean()),sd=float(x.std(ddof=1)) if len(x)>1 else None,
                    mae=float(np.mean(abs(x))),rmse=float(np.sqrt(np.mean(x*x))))
    return {name:dict(n=len(g),tag_error_mm=stats([r['lengths'][3]-10 for r in g]),
                      fk_vector_error_mm=stats([r['base_error_mm'] for r in g]),
                      tag_rotation_deg=stats([r['tag_deg'] for r in g]),
                      noise95_mm=[r['noise95'] for r in g]) for name,g in groups.items()}
