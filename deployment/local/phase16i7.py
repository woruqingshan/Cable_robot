"""I7 relative requests, screens and measurement summaries. No publishers."""
from collections import defaultdict
import numpy as np
from deployment.local.phase14_taskspace import solve_step
from deployment.local.phase16i6 import endpoint

STROKES={'+X':[10,0,0],'-X':[-10,0,0],'+Z':[0,0,10],'-Z':[0,0,-10]}


def request(label,direction,region):
    """One independent relative target, always recomputed from measured pulses."""
    return dict(kind='i7_relative',rate=22,continuous=True,suite=[label],region=region,
                strokes={label:dict(reference=None,mm=STROKES[direction].copy(),seconds=2)})


def checked_request(req):
    from deployment.local.phase16i6 import specs
    from deployment.local.phase1_supervised import require
    require(req.get('kind') in ('i7_relative','i7_fixed'),'I7 request')
    canonical=dict(req,kind='tag_cartesian')
    stroke=next(iter(specs(canonical).values()))
    fixed = req['kind']=='i7_fixed'
    mm = stroke['mm']
    allowed = ([0,0,0], [10,0,0]) if fixed else (
        *STROKES.values(), *([x,0,0] for x in (-20,-5,5,20)))
    require((stroke['reference'] is not None)==fixed and mm in allowed
            and stroke['seconds']==(4 if abs(mm[0])==20 else 2), 'invalid I7 stroke')
    return canonical


def quality(row):
    """Retain completion even when vision permits only endpoint analysis."""
    if row['gap_count'] or min(x[2] for x in row['frames'])<15:
        return 'insufficient'
    valid,total=row['dynamic_count']
    if valid!=total or not total or row['gap_ms']>200:
        return 'endpoints_only'
    return 'dynamic_and_endpoints'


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
        if not r['complete'] or r['gap_count'] or r.get('quality')=='insufficient':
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
