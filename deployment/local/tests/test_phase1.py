import os
import json
import time
from types import SimpleNamespace
import numpy as np
import pytest
from deployment.local.phase1_adapter import ArmMap,NAMES,URDF
from deployment.local.phase1_supervised import plan,position,execute_segment,arrived,CONFIG_FILE
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK


@pytest.fixture(scope="module")
def rig():
    if not CONFIG_FILE.exists():
        pytest.skip("vendor hardware configuration required")
    model=load_model("workspace_analysis/config/workspace.yaml")
    return ArmMap(model,CONFIG_FILE,[[0,1000]]*5),ReferencePoseIK(model)


def enc(a,q,**kw):
    return a.encode(q,**dict(dict(names=NAMES,units="absolute_rad",model_sha=URDF),**kw))


def test_vendor_round_trip(rig):
    from servo_controller.joint_position_controller import JointPositionController
    from cable_robot_vla.hardware_feedback import JointFeedbackConversion
    a,_=rig
    conv=JointFeedbackConversion.from_vendor_file(CONFIG_FILE)
    p=np.tile(np.arange(2,999)[:,None],(1,5))
    q=a.decode(p)
    for j,k in enumerate(NAMES):
        ctrl=JointPositionController({n:SimpleNamespace(value=v) for n,v in conv.mapping[k].items()},k)
        np.testing.assert_allclose(q[:,j],[ctrl.pos_pulse_to_rad(int(v)) for v in p[:,j]])
        np.testing.assert_allclose(p[:,j],[ctrl.pos_rad_to_pulse(v) for v in q[:,j]])
    np.testing.assert_array_equal(enc(a,q),p)


@pytest.mark.parametrize("bad",[[],[[0]*4],[[0]*6],[[float("nan")]*5],[[None]*5],[[True]*5],[[2.10]*5],[[2.09]*5]])
def test_invalid_or_quantized_limit(rig,bad):
    with pytest.raises(ValueError):
        enc(rig[0],bad)


@pytest.mark.parametrize("kw",[dict(names=NAMES[::-1]),dict(units="deg"),dict(model_sha="other"),dict(local=[[1,20]]*5)])
def test_reject_wrong_identity_and_bounds(rig,kw):
    with pytest.raises(ValueError):
        enc(rig[0],[[0]*5],**kw)


def test_arrival_needs_motion_and_stability():
    p=np.array([502,764,14,219,498,505])
    t=p[:5]+[12,0,0,0,0]
    end=p+[11,0,0,0,0,0]
    assert not arrived([p,p,p],t,p)
    assert not arrived([p,end,end],t,p)
    assert arrived([end,end,end],t,p)


def test_stale_and_reused():
    raw=dict(valid=True,source_type="vendor_sdk_get_state_service",
             service="/ros_robot_controller/bus_servo/get_state",
             host_request_start_monotonic_ns=10,host_response_end_monotonic_ns=20,
             pulses={str(i):500 for i in (1,2,3,4,5,10)})
    for now,last in [(9,0),(21,10),(600000000,0)]:
        with pytest.raises(ValueError):
            position(raw,now,last)


def test_single_segment_stops_on_read_failure(rig):
    a,ik=rig
    start=np.array([502,764,14,219,498,505])
    r=plan(a,ik,start,"T2-B",delta=12)
    calls=[]
    arm=SimpleNamespace(move_joint=lambda p,d:calls.append(p),stop_arm=lambda:calls.append("stop"))
    def fault(_):
        raise TimeoutError("no readback")
    with pytest.raises(TimeoutError):
        execute_segment(arm,a,r,np.array([[0,1000]]*5),start,time.monotonic_ns(),fault,
                        lambda:None,lambda *x,**kw:None)
    assert calls==[{1:514},"stop"]


def test_batch_envelope_and_ik_roundtrip(rig):
    from deployment.local.phase1_batch import Batch, profile
    env=profile()
    start=np.array(env["initial_pulse"])
    batch=Batch(*rig,env,start,None)
    first=batch.prepare("T2-A",start)[0]
    p=np.r_[first["pulse"],start[5]]
    rows=batch.prepare("T2-B",p)
    assert len(rows)==3 and rows[0]["pulse"][0]<p[0]
    assert all(r["rounded_error"][0]<=.005 and r["rounded_error"][1]<=.1 for r in rows)
    with pytest.raises(ValueError):
        batch.validate(np.array([502,764,7,219,498,505]))
    with pytest.raises(ValueError):
        batch.validate(np.array([502,738,56,228,498,505]))


def test_batch_stop_and_gate(rig):
    from deployment.local.phase1_batch import Batch, profile
    env=profile()
    start=np.array(env["initial_pulse"])
    batch=Batch(*rig,env,start,None)
    row=batch.prepare("T2-A",start)[0]
    calls=[]
    arm=SimpleNamespace(move_joint=lambda p,d:calls.append(p),stop_arm=lambda:calls.append("stop"))
    def run():
        return execute_segment(arm,rig[0],row,batch.bounds,start,time.monotonic_ns(),
            lambda prev:(start-[5,0,0,0,0,0],time.monotonic_ns()),lambda:None,
            lambda *x,**kw:None,envelope=env,validate_actual=batch.validate)
    with pytest.raises(ValueError,match="reverse motion"):
        run()
    assert calls==[{1:516},"stop"]
    row["duration_s"]=2
    with pytest.raises(ValueError,match="speed"):
        run()
    assert len(calls)==2
