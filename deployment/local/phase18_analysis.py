"""Post-run CPU analysis, never publishes to ROS."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.phase18 import observation, codec, ResearchObservation
from deployment.local.analyze_phase12_drift import rig
from workspace_analysis.retargeting.pipeline import retarget_offline
from workspace_analysis.retargeting.source_action import interpret_step


def metrics(values, base):
    a = np.array(values)
    diff = a-np.array(base)
    steps = [interpret_step(row) for row in a]
    xyz = np.cumsum([d.translation_source_base_m for d in steps],axis=0)*1000
    r=Rotation.identity()
    for d in steps:
        r=Rotation.from_rotvec(d.axis_angle_source_base_rad)*r
    return dict(l1=abs(diff).sum(),l2=np.linalg.norm(diff),maximum=abs(diff).max(),
                first=a[0].tolist(),xyz_mm=xyz.tolist(),rotvec=r.as_rotvec().tolist(),
                grip_mean=a[:,6].mean())


if __name__=='__main__':
    src,out=map(Path,sys.argv[1:3])
    out.mkdir(exist_ok=True)
    tr=rig()
    obs={}
    for f in src.glob('live/run*/observation_*.json'):
        o=codec.loads(f.read_bytes(),ResearchObservation)
        obs[o.request_id]=o
    rows=[]
    stamps=[set(),set()]
    for line in (src/'live.jsonl').read_text().splitlines():
        d=json.loads(line)
        if 'error' in d:
            rows.append(d)
            continue
        o=obs[d['id']]
        m=observation(o,tr)
        for i,key in enumerate(['environment_rgb','wrist_rgb']):
            if m['camera_timestamps'][key] in stamps[i]:
                raise ValueError('frame reused')
            stamps[i].add(m['camera_timestamps'][key])
            m[key]=m[key].sha256
        chunk=d.pop('chunk')
        q=np.asarray(m['joint_rad'])
        fk=np.array(m['nominal_fk'])
        ik=retarget_offline(chunk,tr.ik,q,fk,np.eye(4),mode='source_faithful')
        m.update(seq=o.observation_seq,policy=chunk['policy'],action=chunk['values'],ik=ik)
        rows.append(dict(**d,obs=m))
    (out/'live.json').write_text(json.dumps(rows,indent=1,allow_nan=False))
    for k in ('rtt','e2e','gpu','pre','post','server'):
        print(k,np.percentile([(r if k in r else r['record'])[k]*1000 for r in rows if 'obs' in r],[50,95,100]))
    print('steps',[r['obs']['ik']['completed_steps'] for r in rows if 'obs' in r])
    w=next(r for r in rows if 'obs' in r)
    fk=np.array(w['obs']['nominal_fk'])
    print(json.dumps(dict(id=w['id'],candidate=np.r_[fk[:3,3],Rotation.from_matrix(fk[:3,:3]).as_rotvec(),0.,0.].tolist())))
    if (src/'result.json').exists():
        result=json.loads((src/'result.json').read_text())
        for run in result.values():
            for k,x in run.items():
                x.update(metrics(x['a'],run['V0']['a']))
        (out/'response.json').write_text(json.dumps(result,indent=1))
        for k in run:
            print(k,np.round([r[k]['l2'] for r in result.values()],4),
                  np.round(np.mean([r[k]['xyz_mm'][-1]+[r[k]['grip_mean']] for r in result.values()],0),2))
