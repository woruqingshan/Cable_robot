"""Offline source interpretation and measured-q R2 screening, no publisher."""
from pathlib import Path
import json,sys,gzip
from multiprocessing import Pool
import numpy as np
from scipy.spatial.transform import Rotation
from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase1_adapter import URDF,NAMES
from workspace_analysis.retargeting.pipeline import retarget_offline
from workspace_analysis.retargeting.source_action import interpret_step

def init(directory):
    global tr,meta,chunks
    tr=rig()
    meta={m['observation_id']:m for m in json.loads((directory/'meta.json').read_text())}
    chunks=[json.loads((directory/f'chunk{i}.json').read_text()) for i in range(3)]

def analyze(row):
    m=meta[row['id']]
    # Apply the validated native contract to diagnostic variants, no execution identity.
    chunk=dict(chunks[row['i']],values=row['a'])
    assert chunk['request_id']==row['id']
    a=np.asarray(row['a'])
    r=Rotation.identity()
    path=[]
    for v in a:
        d=interpret_step(v)
        r=Rotation.from_rotvec(d.axis_angle_source_base_rad)*r
        path.append([*d.translation_source_base_m,*r.as_rotvec(),v[6]])
    path=np.array(path)
    path[:,:3]=np.cumsum(path[:,:3],axis=0)*1000
    q=np.array(m['joint_rad'])
    result=retarget_offline(chunk,tr.ik,q,tr.ik.tcp(q),np.eye(4),mode='source_faithful')
    ik=[]
    for step in result['steps']:
        k=step['ik']
        z=k['q_rad']
        try:
            p=tr.a.encode(np.array([z]),names=NAMES,units='absolute_rad',model_sha=URDF)[0].tolist()
        except ValueError:
            p=None
        ik.append(dict(q=z,pulse=p,accepted=k['accepted'],mm=k['position_residual_m']*1000,
                       rad=k['orientation_residual_rad'],reason=k['failure_reason'],
                       fk_mm=(tr.ik.tcp(np.array(z))[:3,3]*1000).tolist()))
    row.update(path=path.tolist(),ik=ik,n=result['completed_steps'])
    return row

if __name__=='__main__':
    root,out=map(Path,sys.argv[1:])
    with Pool(5,initializer=init,initargs=(root,)) as pool,gzip.open(out,'wt') as f:
        for i,v in enumerate(pool.imap(analyze,map(json.loads,(root/'actions.jsonl').open()),chunksize=3)):
            f.write(json.dumps(v,allow_nan=False)+'\n')
            if i%100==0: print(i,flush=True)
