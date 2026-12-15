import json
from types import SimpleNamespace
import numpy as np
import pytest
from deployment.local.analyze_phase13_timing import analyze


def test_waveform_boundaries_and_overlap():
    # Trace with measured response after 0.2 s, final band at 0.6 s,
    # command duration 0.5 s and final read at 0.8 s.
    events=[{"event":"identity","git":"test"}]
    def sample(t):
        events.append(dict(event="read",sample=dict(host_response_end_monotonic_ns=t,
            host_request_start_monotonic_ns=t-20_000_000,host_transaction_span_ns=20_000_000)))
    def stage(t,idx):
        sample(t-50_000_000)
        events.append(dict(event="validated",stage="witness",index=idx,
            plan=dict(start=[500]*6,pulse=[510]+[500]*4,duration_s=.5,
                      goal=np.eye(4).tolist(),q0_rad=[0]*5),
            feedback_end_ns=t-50_000_000,mono_ns=t-1_000_000))
        events.append(dict(event="published",before_ns=t,sent_ns=t+100_000))
        for k,value in enumerate([502,505,508,510],1):
            end=t+k*200_000_000
            sample(end)
            events.append(dict(event="tracking",received_ns=end,pulse=[value]+[500]*5))
    stage(1_000_000_000,0)
    stage(1_900_000_000,1)
    events.append(dict(event="complete"))
    rig=SimpleNamespace(ik=SimpleNamespace(solve=lambda *args:SimpleNamespace(accepted=True)))
    data=analyze("\n".join(map(json.dumps,events)).encode(),"witness",rig)
    assert data["totals"]["total_ms"]==1700
    assert data["totals"]["between_read_ms"]==20
    assert data["totals"]["tracking_read_sum_ms"]==160
    assert data["steps"][1]["enters_final_band_ms"]==600
    assert data["steps"][1]["first_response_ms"]==200
    assert data["steps"][1]["after_duration_ms"]==300
    assert data["steps"][1]["gap_before_read_ms"]==30


def test_timing_does_not_count_incomplete_trace():
    with pytest.raises(ValueError,match="incomplete trace"):
        analyze(b'{"event":"failure"}',"T3",None)

@pytest.mark.parametrize("fault",["none","invalid","stale","future","reused","bad_channel","wrong_order","empty","cache_only"])
def test_pulse_groups(fault):
    from deployment.local.phase13_feedback import current_reading
    d=dict(sequence=13,servo_ids=[1,2,3,4,5,10],valid=True,raw_pulses=[500]*6,
           current_channel_valid=[True]*6,host_response_received_at_ns=list(range(100,106)),
           last_valid_pulses=[123]*6)
    now=110
    if fault=="invalid":
        d["valid"]=False
    if fault=="stale":
        now+=500_000_000
    if fault=="future":
        now=101
    if fault=="reused":
        d["sequence"]=12
    if fault=="bad_channel":
        d["current_channel_valid"][2]=False
    if fault=="wrong_order":
        d["servo_ids"].reverse()
    if fault=="empty":
        d["raw_pulses"]=[]
    if fault=="cache_only":
        del d["raw_pulses"]
    assert current_reading(d,now,12,99)==(([500]*6,105) if fault=="none" else None)
