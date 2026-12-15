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


from deployment.local.phase1_trajectory import Trajectory, classify, review_path


def test_long_fk_ik_and_workspace(rig):
    tr=Trajectory(*rig,22)
    start=np.array([510,764,14,219,498,505])
    witness=tr.a.decode([start[:5]+[x,0,0,0,0] for x in [38,76,38,0]])
    trial=tr.preview(start,witness=witness)
    assert trial["strict_quantized_prefix"]==4 and trial["travel_pulse"][0]>140
    assert .05<trial["length_m"]<.1 and trial["net_m"]<.005
    region=dict(arm_pulse=[[465,610],[675,855],[6,180],[100,250],[460,560]],
                xyz_mm=[[30,170],[-35,65],[140,280]])
    for r in trial["steps"]:
        review_path(tr,np.array(r["start"]),r["pulse"],region)
    region["arm_pulse"][0][1]=520
    with pytest.raises(ValueError,match="outside reviewed joints"):
        review_path(tr,start,trial["steps"][0]["pulse"],region)


@pytest.mark.parametrize("end,err,status",[
    (515,.002,"JOINT_REACHED"),(510,.002663,"TASK_SPACE_ACCEPTED"),
    (510,.007,"STABLE_WITH_RESIDUAL"),(503,.004,"FAILED"),(511,.013,"FAILED")])
def test_measured_verdict(end,err,status):
    start=np.array([503,764,14,219,498,505])
    p=start.copy()
    p[0]=end
    result=classify(start[:5]+[13,0,0,0,0],p,start,[err,.02548])
    assert result["state"]==status
    assert result["joint_reached"]==(status=="JOINT_REACHED")


def test_batch_stop_and_gate(rig):
    tr=Trajectory(*rig,22)
    start=np.array([510,764,14,219,498,505])
    row=tr.solve(start,tr.fk(start+[38,0,0,0,0,0]))
    calls=[]
    arm=SimpleNamespace(move_joint=lambda p,d:calls.append(p),stop_arm=lambda:calls.append("stop"))
    def run():
        return execute_segment(arm,rig[0],row,np.array([[0,1000]]*5),start,time.monotonic_ns(),
            lambda prev:(start-[5,0,0,0,0,0],time.monotonic_ns()),lambda:None,
            lambda *x,**kw:None,rate=22,validate_actual=lambda p:None,assess=lambda p:None)
    with pytest.raises(ValueError,match="reverse motion"):
        run()
    assert len(calls)==2 and calls[-1]=="stop" and 10 not in calls[0]
    row["duration_s"]=.1
    with pytest.raises(ValueError,match="timing"):
        run()
    assert len(calls)==2


def test_driver_identity_pairs():
    from deployment.local.phase1_supervised import driver_profile, STOCK, ENHANCED
    entry="lib/ros_robot_controller/ros_robot_controller"
    env=dict(IDC_VENDOR_FEEDBACK_ENABLED="1",IDC_VENDOR_FEEDBACK_HZ="10",
             IDC_VENDOR_FEEDBACK_TIMEOUT_S="0.1")
    full="idc-vendor-feedback-full-20261208.service"
    assert driver_profile(full,ENHANCED/entry,env)[0]==ENHANCED
    assert driver_profile("start_app_node.service",STOCK/entry,{})[0]==STOCK
    for unit,root,settings in [(full,STOCK,env),("start_app_node.service",ENHANCED,env),
                               (full,ENHANCED,{}),("other.service",ENHANCED,env),
                               (full,ENHANCED,dict(env,IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL="1"))]:
        with pytest.raises(ValueError):
            driver_profile(unit,root/entry,settings)


def test_reanchor_uses_measured_fk(rig):
    from workspace_analysis.retargeting.source_action import interpret_step
    tr=Trajectory(*rig,22)
    delta=interpret_step([.01,.01,.02,.01,0,0,1])
    planned=np.array([540,764,14,219,498,505])
    actual=planned-[6,0,0,0,0,0]
    g=tr.vla_goal(actual,delta,None)
    np.testing.assert_allclose(g[:3,3],tr.fk(actual)[:3,3]+delta.translation_source_base_m)
    assert not np.allclose(g,tr.vla_goal(planned,delta,None))
