import numpy as np
import pytest
from deployment.local.phase15_stationary import diagnose
from deployment.local.feedback_estimator import Shadow


def fixture():
    p = np.tile([498,764,10,220,498,489],(600,1))
    t = np.arange(600)*100_000_000
    p[100,2] = 16
    g = [[int(t[100]+i*50_000_000),290.,149.,-30.,-27.,320.] for i in range(-8,9)]
    return p,t,{str(t[100]):g}


def test_endpoint_only():
    p,t,g = fixture()
    r = diagnose(p,t,g)
    assert not r["reasons"] and p[100,2]==16
    assert r["events"][0]["optical"] == "rest_supported_transient_unresolved"
    assert diagnose(p,t,{},None)["classification"] == "INSUFFICIENT_EVIDENCE"
    assert diagnose(p,t,g,[[2,998]]*2+[[5,998]]+[[2,998]]*2)["classification"] == "FEEDBACK_FAULT"


@pytest.mark.parametrize("mode,kind", [
    ("pair","PERSISTENT_DEVIATION"),("drift","PERSISTENT_DEVIATION"),
    ("cross","CORRELATED_ANOMALY"),("limit","FEEDBACK_FAULT"),
    ("delay","FEEDBACK_FAULT"),("gap","INSUFFICIENT_EVIDENCE"),
    ("visible","MECHANICAL_MOTION_SUSPECTED"),("duplicate","INSUFFICIENT_EVIDENCE")])
def test_reject(mode,kind):
    p,t,g = fixture()
    a = next(iter(g.values()))
    if mode=="pair": p[101,2]=16
    if mode=="drift": p[110:,2]+=3
    if mode=="cross": p[102,3]+=4
    if mode=="limit": p[9,2]=1
    if mode=="delay": t[50:]+=600_000_000
    if mode=="gap": del a[5:12]
    if mode=="visible": a[8][5]+=4
    if mode=="duplicate": a[8]=a[7]
    assert kind in [k for k,_ in diagnose(p,t,g)["reasons"]]


def test_stop_and_loss():
    m = Shadow()
    p = [498,764,10,220,498,489]
    assert m.step([1,1,2,*p],3,phase="stopped",start=p)["state"]=="UNCONFIRMED"
    assert m.silence(600_000_000)["latched"]
    assert "after stop" in Shadow().step([1,1,2,498,764,16,220,498,489],
                                       3,phase="stopped",start=p)["reasons"]
