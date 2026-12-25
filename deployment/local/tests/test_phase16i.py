import pytest
from deployment.local.phase16i_transfer import specs


def test_transfer_schedule():
    keys=["T1","T2a","T3a","T4"]
    req=dict(continuous=True,rate=22,suite=keys,strokes={k:[500,700,100,218,500,3] for k in keys})
    assert len(specs(req))==4
    req['strokes']['T1'][-1]=1
    with pytest.raises(ValueError):
        specs(req)

def test_teach():
    from deployment.local.jet_teach import target
    import numpy as np
    p=np.array([500]*6)
    assert target('JOG 1+',p,10).tolist()==[510,500,500,500,500]
    assert target('SET 1 450 3 400',p,10).tolist()==[450,500,400,500,500]
    for s in ('SET 1 450 1 490','SET 10 450','G+'):
        with pytest.raises(ValueError):target(s,p,10)
