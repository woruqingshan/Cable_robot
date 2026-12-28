"""Full-pose endpoint experiments through the existing tagged stroke supervisor."""
import numpy as np
from deployment.local.phase14_taskspace import solve_step
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import review_path

MOVES = {(x,0,0) for x in (-20,-5,5,10,20,30,-10)} | {(0,0,10),(0,0,-10),(0,0,0)}


def specs(req):
    names=req['suite']
    require(req['kind']=='tag_cartesian' and req['rate']==22 and req['continuous'] is True
            and len(names)==1 and list(req['strokes'])==names,'one reviewed endpoint')
    stroke=req['strokes'][names[0]]
    d=stroke['mm']
    require(len(d)==3 and all(type(x) is int for x in d) and tuple(d) in MOVES,'translation')
    a=stroke['reference']
    require((a is None and any(d)) or
            (isinstance(a,list) and len(a)==6 and all(type(x) is int for x in a)),
            'frozen origin')
    require(type(stroke['seconds']) is int and 1<=stroke['seconds']<=6,'duration')
    return req['strokes']


def endpoint(tr,p,stroke,region):
    ref=p if stroke['reference'] is None else np.array(stroke['reference'])
    goal=tr.fk(ref).copy()
    goal[:3,3]+=np.asarray(stroke['mm'])/1000
    row={}
    target=solve_step(tr,p,goal,False,row)
    require(target[4]==p[4] and np.any(target[:4]!=p[:4]),'wrist change or empty command')
    require(row['duration_s']<=stroke['seconds'],'rate')
    review_path(tr,p,target,region)
    row.update(duration_s=stroke['seconds'],origin=ref.tolist(),offset_mm=stroke['mm'])
    return row


def preview(tr,start,req):
    key,stroke=next(iter(specs(req).items()))
    row=endpoint(tr,start,stroke,req['region'])
    return {key:[row]}, {key:dict(source='SYNTHETIC_TASKSPACE_TEST',mode='full_pose')}
