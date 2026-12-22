import numpy as np
import pytest
from deployment.local.phase18 import state_payload


def test_state_selection():
    o = dict(joint_pulse=[500]*6, nominal_fk=np.eye(4))
    assert state_payload(o,mode='diagnostic_zero')['state']==[0]*8
    with pytest.raises(ValueError):
        state_payload(o,mode='mapped')
    cal = dict(id='synthetic', pulse_to_fingers_m=[[400,0,0],[600,.04,-.04]],
               world_base=np.eye(4),nominal_eef=np.eye(4))
    cal['world_base'][0,3]=.1
    r = state_payload(o,mode='mapped',calibration=cal)
    assert np.allclose(r['state'],[.1,0,0,0,0,0,.02,-.02])
    o['joint_pulse'][-1]=700
    with pytest.raises(ValueError):
        state_payload(o,mode='mapped',calibration=cal)


def test_nominal_layout():
    pytest.importorskip('PyKDL')
    from deployment.local import phase17 as w
    w.setup()
    points=np.array([[225,0,220],[200,150,220]])
    q,m,pose=w.screen(points,w.F)
    assert pose.tolist()==[True,False]
    rows=w.eval_paths(points,q,m)
    assert len(rows)==1 and w.verify(rows[0])
    assert rows[0]['pos_mm']<=1 and len(rows[0]['sensitivity'])==20
    assert rows[0]['env']['edge_px']>0 and rows[0]['wrist_min_edge']<0
