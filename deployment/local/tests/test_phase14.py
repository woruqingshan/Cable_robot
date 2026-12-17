import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from deployment.local.tests.test_phase1 import rig
from deployment.local.phase1_trajectory import Trajectory
from deployment.local.phase1_batch import preview
from deployment.local.phase14_taskspace import (references, request, plan_case,
    metrics, margins, replan, assess14)

P = np.array([496,764,15,221,501,505])
REGION = dict(arm_pulse=[[487,550],[701,773],[6,68],[183,242],[492,510]],
              xyz_mm=[[118,160],[-13,29],[169,211]])


@pytest.mark.parametrize("angle,count",[(-10,2),(0,4),(5,7),(10,10)])
def test_coupling(rig,angle,count):
    tr = Trajectory(*rig,22)
    c = plan_case(tr,P,request("D",(0,1,0),20,deg=angle))
    assert c["prefix"]==count
    assert c["source"]=="SYNTHETIC_TASKSPACE_TEST"
    if count<10:
        assert c["rejection"]["step"]==count+1
        with pytest.raises(ValueError):
            preview(tr,P,dict(kind="taskspace",region=REGION,cases=[c["spec"]]),{})


def test_modes_and_frames(rig):
    tr = Trajectory(*rig,22)
    x = tr.fk(P)
    a,b = [list(references(x,**request("C",deg=10,frame=k)))[-1]
           for k in ("tool","base_link")]
    assert not np.allclose(a,b)
    np.testing.assert_allclose(a[:3,:3],x[:3,:3]@Rotation.from_euler("z",10,degrees=True).as_matrix())
    assert margins(tr,P)["pulse_minus_plus"][2]==[13,983]
    relaxed = plan_case(tr,P,request("A",(0,1,0),20,mode="position_only"))
    assert relaxed["prefix"]==10 and relaxed["constraint"]=="POSITION_ONLY_RELAXED"
    row = relaxed["rows"][-1]
    p = np.array(row["pulse"]+[505])
    result = assess14(p,x,row,np.array(row["goal"]),tr,P,True)
    assert result["position_pass"] and not result["full_pose_pass"]


def test_preview_gate(rig):
    tr = Trajectory(*rig,22)
    spec = request("A",(0,0,1),20)
    paths,_ = preview(tr,P,dict(kind="taskspace",region=REGION,cases=[spec]),{})
    assert replan(tr,P,spec,REGION,paths["A1"])["prefix"]==10
    with pytest.raises(ValueError):
        replan(tr,P+[8,0,0,0,0,0],spec,REGION,paths["A1"])
    with pytest.raises(ValueError):
        replan(tr,P,spec,dict(REGION,xyz_mm=[[0,100],[-10,10],[0,300]]),paths["A1"])


def test_projection():
    x = np.eye(4)
    y = x.copy()
    y[0,3] = .02
    assert metrics(x,y,x)["direction_deg"] is None
    z = x.copy()
    z[:2,3] = [-.01,.01]
    m = metrics(x,y,z)
    assert m["fraction"]==pytest.approx(-.5) and m["direction_deg"]==pytest.approx(135)
    assert m["lateral_mm"]==pytest.approx(10)


@pytest.mark.parametrize("kw",[dict(deg=1), dict(steps=0), dict(mm=np.nan),
    dict(mode="wrong"),dict(frame="world"),dict(direction=(0,0,0))])
def test_invalid(kw):
    spec = dict(request("A",(1,0,0),20),**kw)
    with pytest.raises(ValueError):
        list(references(np.eye(4),**spec))


def test_static_gate():
    from deployment.local.phase14_static import verify_window
    identity = [1,2,3,"start_app_node.service"]
    rows = [[i*100000000,i*100000000+10000000,*P.tolist()] for i in range(600)]
    h = dict(owner=identity, unchanged=True, error=None, elapsed=60, valid=600, rows=rows,
             counts=dict(commands=0, imu=2000,battery=60),end_ns=60000000000)
    verify_window(h,identity,h["end_ns"])
    for updates in [dict(unchanged=False),dict(valid=0),dict(error="TIMEOUT"),
                    dict(counts=dict(commands=1,imu=1000,battery=50))]:
        with pytest.raises(ValueError):
            verify_window(dict(h,**updates),identity,h["end_ns"])
    with pytest.raises(ValueError):
        verify_window(h,identity,h["end_ns"]+901000000000)
    rows[10][5] += 4
    with pytest.raises(ValueError):
        verify_window(h,identity,h["end_ns"])


def test_coupled_quantization_boundary(rig):
    tr = Trajectory(*rig,22)
    c = plan_case(tr,np.array([503,761,15,217,501,505]),request("D",(0,1,0),20,deg=5))
    rejected = c["rejection"]
    assert rejected["step"]==8 and rejected["error"]=="quantized residual"
    assert rejected["candidate"]["ik_error"][0] <= .005 < rejected["candidate"]["rounded_error"][0]
