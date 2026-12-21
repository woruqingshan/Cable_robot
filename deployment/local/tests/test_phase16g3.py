import numpy as np
import pytest

from deployment.local.tests.test_phase1 import rig
from deployment.local.phase1_trajectory import Trajectory
from deployment.local.phase16g3_joint import preview, relative, specs


def request():
    return dict(kind="jointspace",continuous=True,rate=22,suite=["J1A","J3A"],
                strokes={"J1A":[1,30,6],"J3A":[3,30,6]},
                region=dict(arm_pulse=[[480,550],[720,780],[3,70],[190,260],[475,530]],
                            xyz_mm=[[80,200],[-50,50],[120,280]]))


def test_relative_does_not_reset_others(rig,monkeypatch):
    tr=Trajectory(*rig,22)
    monkeypatch.setattr(tr.ik,"solve",lambda *a,**k: pytest.fail("unexpected IK"))
    start=np.array([498,764,15,217,498,489])
    paths,_=preview(tr,start,request())
    assert paths["J1A"][0]["pulse"]==[528,764,15,217,498]
    actual=np.array([525,763,16,218,497,488])
    assert relative(tr,actual,[3,30,6],request()["region"])["pulse"]==[525,763,46,218,497]
    with pytest.raises(ValueError):
        relative(tr,actual,[3,-30,6],request()["region"])


@pytest.mark.parametrize("step",[[10,30,6],[0,30,6],[3,0,6],[3,30,0],[3,50,2],[3,True,6],[3,30,float("nan")]])
def test_bad_step(step):
    req=request()
    req["strokes"]["J1A"]=step
    with pytest.raises(ValueError):
        specs(req)


@pytest.mark.parametrize("target,end,ratio,wrong,overshoot",[
    (470,476,.8,False,0),(470,503,-.1,True,0),(530,535,35/30,False,5)])
def test_signed_progress(target,end,ratio,wrong,overshoot):
    from deployment.local.analyze_phase16g3 import stats
    result=stats(np.arange(70)/10,np.array([500]*5+[end]*65),500,target,6,end)
    assert result["completion_ratio"]==ratio and result["wrong_direction"]==wrong
    assert result["overshoot"]==overshoot
