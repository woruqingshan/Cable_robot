import numpy as np
from deployment.local.phase17b import solve,matrix
from deployment.local.phase16i_analysis import endpoint
import pytest

def test_joint():
    x=matrix([.4,.3,-.1,.12,.2,.18])
    y=matrix([.2,.13,.12,.04,.08,-.03])
    rows=[]
    for i in range(10):
        a=matrix([.5*np.cos(i),.4*np.sin(i),0,.02*i,.2,.4])
        rows.append(dict(id=i,robot=a,tag=np.linalg.inv(x)@a@y,
                    split='CALIBRATION' if i<8 else 'VALIDATION'))
    out=solve(rows)
    assert out['holdout_distinct'] and np.allclose(out['T_base_env'],x)
    assert np.allclose(out['T_link4_tag'],y)
    assert 'T_base_env' not in solve([dict(r,robot=np.eye(4)) for r in rows])

def test_outlier():
    def frame(x):
        pose=np.eye(4);pose[0,3]=x
        return dict(tag=[dict(id=0,front=True,ambiguous=False,rms_px=.1,edges_px=[30]*4,T_camera_tag=pose)])
    assert endpoint([frame(0)]*16+[frame(.08)])[2][-1]==16
    with pytest.raises(ValueError):endpoint([frame(0)]*9)
