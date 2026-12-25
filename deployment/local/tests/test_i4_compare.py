from deployment.local.phase18d.compare import summary

def test_strict_rounding():
    s=dict(ik=True,pulse=[1]*5,round_err=[.00501,.09],candidate=[2]*5,margin=.1,mm=3,rad=.04)
    rows=[dict(seed=1,old=[s]*10)]
    assert summary(rows,'old','round')['prefix']==[0]*5
    assert summary(rows,'old','encode')['prefix']==[1]*5
    assert summary(rows,'old','candidate')['prefix']==[1]*5
