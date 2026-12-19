import pytest
from deployment.local.feedback_estimator import Shadow
from deployment.local.phase16f_injections import run


def test_injections():
    assert len(run())==17


def test_warmup_and_floor():
    shadow=Shadow()
    for i in range(12):
        r=shadow.step([i,i*10,i*10+1]+[500]*6,i*10+2)
        if i<10:
            assert not any(r["valid"])
    assert all(r["valid"]) and r["estimated"]==[500]*6
    assert not any(r["flags"]) and r["mad"]==[0]*6
    v=shadow.step([12,120,121]+[504]*6,121)
    assert all(v["hampel"]) and not any(v["valid"])
    assert v["estimated"]==[500]*6 and v["delay_ms"]==.00002


def test_fault_latched():
    s=Shadow()
    assert s.step(None,1)["latched"]
    for i in range(15):
        d=s.step([i,10*i,10*i+1]+[500]*6,10*i+2)
    assert d["latched"] and not any(d["valid"])
    with pytest.raises(ValueError):
        Shadow([(0,1000)]*6)


@pytest.mark.parametrize("x",[float('nan'),True,None,1001,-1])
def test_invalid(x):
    assert Shadow().step([1,2,3]+[x]*6,4)["state"]=="FEEDBACK_FAULT"


def test_same_sample_safety_wins():
    s=Shadow()
    for n in range(20):
        row=[n,100*n,100*n+1]+[500]*6
        s.step(row,row[2],phase="motion",start=[500]*6,target=[525]*6)
    row=[20,2000,2001,496,500,500,500,500,500]
    d=s.step(row,2002,phase="motion",start=[500]*6,target=[525]*6)
    assert "reverse" in d["reasons"] and not any(d["valid"])
    assert d["estimated"] is None and d["row"]==row


def test_drift_median_not_reanchored():
    s=Shadow()
    for n in range(50):
        row=[n,n*100,n*100+1]+[500+max(0,(n-15)//6)]*6
        d=s.step(row,row[2])
    assert d["latched"] and d["state"]=="SUSTAINED_DEVIATION"


def test_unobserved_event_not_certified():
    import numpy as np
    from deployment.local.phase16f_events import events
    rows=np.array([[i,100*i,100*i+1]+[500]*6 for i in range(30)])
    rows[18,5]=505
    ev=events("test",rows,{"volt":[]},[])
    assert len(ev)==1 and ev[0]["truth"]=="UNCONFIRMED"
    assert ev[0]["joint"]==3 and ev[0]["optical_n"]==0


def test_cross_joint_cluster():
    import numpy as np
    from deployment.local.phase16f_events import events
    rows=np.array([[i,100*i,100*i+1]+[500]*6 for i in range(30)])
    rows[18,5]=505
    rows[20,6]=496
    ev=events("test",rows,{"volt":[]},[])
    assert len(ev)==2 and all(e["category"]=="Short Clustered Anomaly" and
                              e["nearby_channels"]=="3|4" for e in ev)
