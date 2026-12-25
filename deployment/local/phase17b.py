"""Joint camera and mount fit. T_A_B maps B to A, metres; never installs a result."""
import json, sys
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from deployment.local.phase18 import rigid

def matrix(v):
    m=np.eye(4)
    m[:3,:3]=Rotation.from_rotvec(v[:3]).as_matrix()
    m[:3,3]=v[3:6]
    return m

def vec(m):
    return np.r_[Rotation.from_matrix(m[:3,:3]).as_rotvec(),m[:3,3]]

def diversity(rows):
    if len(rows)<2:return [0.]*3
    v=[vec(np.linalg.inv(rigid(rows[0]['robot']))@rigid(r['robot']))[:3] for r in rows[1:]]
    return np.pad(np.linalg.svd(v,compute_uv=False),(0,max(0,3-len(v)))).tolist()

def solve(rows):
    if len(set(r['id'] for r in rows))!=len(rows):raise ValueError('duplicate id')
    train=[r for r in rows if r['split']=='CALIBRATION']
    test=[r for r in rows if r['split']=='VALIDATION']
    result=dict(status='NOT_VALIDATED',n_train=len(train),n_test=len(test),
                diagnostic_diversity=diversity(rows),train_singular_rad=diversity(train))
    if len(train)<6 or diversity(train)[1]<.15:
        return dict(result,reason='insufficient independent rotation axes or calibration poses')
    def residual(v,row):
        a=matrix(v)@rigid(row['tag'])
        b=rigid(row['robot'])@matrix(v[6:])
        return vec(np.linalg.inv(a)@b)
    def obj(v):
        return np.concatenate([residual(v,r)*[100,100,100,1000,1000,1000] for r in train])
    init=np.r_[vec(rigid(train[0]['robot'])@np.linalg.inv(rigid(train[0]['tag']))),np.zeros(6)]
    fit=least_squares(obj,init,loss='soft_l1',max_nfev=500)
    sv=np.linalg.svd(fit.jac,compute_uv=False)
    result.update(singular_values=sv.tolist(),rank=int(np.linalg.matrix_rank(fit.jac)))
    if not fit.success or sv[-1]<sv[0]*1e-5:return dict(result,reason='degenerate fit')
    errors=[]
    for r in train+test:
        v=residual(fit.x,r)
        errors.append(dict(id=r['id'],split=r['split'],mm=np.linalg.norm(v[3:])*1000,
                           deg=np.degrees(np.linalg.norm(v[:3]))))
    for key in ('mm','deg'):
        a=np.array([r[key] for r in errors[:len(train)]])
        cutoff=np.median(a)+max(.1,4.45*np.median(abs(a-np.median(a))))
        for r in errors:r[key+'_outlier']=bool(r[key]>cutoff)
    overlap=any(np.allclose(a['robot'],b['robot'],atol=1e-6) for a in train for b in test)
    return dict(result,T_base_env=matrix(fit.x).tolist(),T_link4_tag=matrix(fit.x[6:]).tolist(),
                errors=errors,holdout_distinct=bool(test and not overlap),
                status='CANDIDATE_ONLY',reason='requires independent scale and installation review')

def export(path):
    import plotly.graph_objects as go
    rows=json.loads(path.read_text())
    r=solve(rows)
    path.with_suffix('.diagnostic.json').write_text(json.dumps(r,indent=2))
    fig=go.Figure()
    for name,T in [(s['id'],s['robot']) for s in rows]+[('environment',r.get('T_base_env'))]:
        if T is None:continue
        t=rigid(T)
        for j,col in enumerate(['red','green','blue']):
            a=t[:3,3]*1000
            x,y,z=np.stack((a,a+25*t[:3,j])).T
            fig.add_scatter3d(x=x,y=y,z=z,name=name,line_color=col)
    fig.update_layout(scene_aspectmode='data',title='Base → link4 · mm · '+r['status'])
    fig.write_html(str(path.with_suffix('.html')))

if __name__=='__main__':export(Path(sys.argv[1]))
