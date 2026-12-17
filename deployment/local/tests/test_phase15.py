from pathlib import Path
import struct

import numpy as np
import pytest

from deployment.local.phase1_supervised import driver_profile, ENHANCED
from deployment.local.phase1_trajectory import Trajectory
from deployment.local.phase14_taskspace import plan_case, request
from deployment.local.phase15_feedback import Stream, pair, verify_enhanced
from deployment.local.tests.test_phase1 import rig


def frames():
    ids = [1,2,3,4,5,10]
    state = dict(valid=True, sequence=9, servo_ids=ids, raw_pulses=[500]*6,
                 current_channel_valid=[True]*6,
                 host_response_received_at_ns=list(range(10,22,2)))
    rows = [dict(read_started_at_ns=t-1,response_received_at_ns=t,command=5,
                 raw_payload_hex=struct.pack("<BBbh",i,5,0,500).hex(),servo_id=i,
                 error=None,events=[],outer_frame_validated=True,raw_pulse=500)
            for i,t in zip(ids,state["host_response_received_at_ns"])]
    return dict(sequence=9,channels=rows,complete=True), state


@pytest.mark.parametrize("problem",["cache","seq","wrong_id","crc","pulse","stale","replay","event",
                                     "order","invalid","gap","command","timestamp","future"])
def test_bad_pair(problem):
    raw,s = frames()
    assert pair(raw,s,30)==[9,9,20]+[500]*6
    now,prev = 30,(8,8)
    row = raw["channels"][2]
    if problem=="cache": s["last_valid_pulses"]=s.pop("raw_pulses")
    if problem=="seq": raw["sequence"]=8
    if problem=="wrong_id": row["servo_id"]=4
    if problem=="crc": row["outer_frame_validated"]=False
    if problem=="pulse": row["raw_payload_hex"]="0305000100"
    if problem=="stale": now=500000010
    if problem=="replay": prev=(9,8)
    if problem=="event": row["events"]=[{"error":"REPLY_KEY_MISMATCH"}]
    if problem=="order": raw["channels"].reverse()
    if problem=="invalid": s["valid"]=False
    if problem=="gap": prev=(7,8)
    if problem=="command": row["command"]=7
    if problem=="timestamp": row["read_started_at_ns"]=10
    if problem=="future": now=19
    with pytest.raises(ValueError):
        pair(raw,s,now,prev)


def test_cross_command_boundary():
    stream = object.__new__(Stream)
    values = iter([[8,10,14]+[480]*6,[9,21,25]+[500]*6])
    stream.next = lambda timeout:next(values)
    events=[]
    p,end=stream.sample(12, lambda name,**kw:events.append(name))
    assert events==["before_boundary","read"] and end==25 and np.all(p==500)


def test_readonly_never_control():
    unit = "idc-rrc-readonly-123.service"
    entry = ENHANCED/"lib/ros_robot_controller/ros_robot_controller"
    env = dict(IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL="1",IDC_VENDOR_FEEDBACK_ENABLED="1",
               IDC_VENDOR_FEEDBACK_HZ="10",IDC_VENDOR_FEEDBACK_TIMEOUT_S=".1")
    assert driver_profile(unit,entry,env,readonly=True)[0]==ENHANCED
    with pytest.raises(ValueError):
        driver_profile(unit,entry,env)
    with pytest.raises(ValueError):
        driver_profile("idc-vendor-feedback-full-test.service",entry,env)


def test_two_windows():
    owner = ["1","2","device","idc-vendor-feedback-full-test.service",{}]
    data = [[k,k*100000000,k*100000000+1]+[500]*6 for k in range(1200)]
    h = dict(owner=owner,boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
             end_ns=data[-1][2],error=None,unchanged=True,
             windows=[dict(rows=rows,counts=dict(imu=1,battery=1),elapsed=60)
                      for rows in (data[:600],data[600:])])
    verify_enhanced(h,owner,h["end_ns"])
    with pytest.raises(ValueError):
        verify_enhanced(h,owner,h["end_ns"]+901000000000)
    data[600][6]+=5
    with pytest.raises(ValueError):
        verify_enhanced(h,owner,h["end_ns"])


def test_same_endpoint_and_duration(rig):
    tr = Trajectory(*rig,22)
    p = np.array([504,764,15,216,501,505])
    spec = dict(request("D",(0,1,0),20,deg=10),total_s=8,sampling="shared20")
    cases = [plan_case(tr,p,dict(spec,steps=n)) for n in (10,4,2)]
    for n,c in zip((10,4,2),cases):
        assert c["OFFLINE_IK_PASS"] and len(c["rows"])==n
        assert sum(v["duration_s"] for v in c["rows"])==pytest.approx(8)
        assert c["rows"][-1]["pulse"]==cases[0]["rows"][-1]["pulse"]
        assert all(r["max_sample_error_m_rad"][0]<=.005 for r in c["rows"])
    for change in (dict(total_s=.1),dict(steps=3),dict(sampling="unknown")):
        with pytest.raises(ValueError):
            plan_case(tr,p,dict(spec,**change))
    assert not plan_case(tr,p,dict(spec,deg=-10,steps=2))["OFFLINE_IK_PASS"]
