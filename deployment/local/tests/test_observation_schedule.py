"""Slot accounting, conservative state consumption and pure-preview persistence."""
import json
from types import SimpleNamespace as NS
import numpy as np
import pytest
from cable_robot_vla.observation_schedule import ObservationSchedule
from cable_robot_vla.real_camera import CameraRecordAdapter
from cable_robot_vla.real_recording import RealRecorder


def test_legacy_slot_is_one_immediate_attempt():
    s=ObservationSchedule(0.)
    assert s.current(1.99) is None
    assert s.current(2.) is not None
    assert s.reject("IMAGE_STATE_RECEIVE_SKEW_EXCEEDED",2.,retryable=True)
    assert len(s.slots)==1 and not s.slots[0]["accepted"]
    assert s.current(2.49) is None
    assert s.current(2.5).index==1


def test_bounded_checks_keep_one_candidate_and_fixed_rate():
    s=ObservationSchedule(0.,wait_s=.12)
    slot=s.current(2.)
    assert not s.reject("NO_RGB_FRAME",2.01,retryable=True)
    assert s.current(2.03) is slot
    s.accept(2.04,2.10,feedback_sequence=100,wrist_source_ns=200)
    assert len(s.slots)==1 and s.slots[0]["wait_s"]==pytest.approx(.04)
    assert s.slots[0]["checks"]==2 and s.slots[0]["intermediate_rejections"]=={"NO_RGB_FRAME":1}
    assert s.current(2.499) is None
    assert s.current(2.5).index==1


def test_latest_invalid_feedback_cannot_be_accepted_by_schedule():
    s=ObservationSchedule(0.,wait_s=.12)
    s.current(2.)
    assert not s.reject("RAW_FEEDBACK_INVALID",2.01,retryable=True)
    assert s.reject("RAW_FEEDBACK_INVALID",2.121,retryable=True)
    assert not s.slots[0]["accepted"] and len(s.slots)==1


@pytest.mark.parametrize("ready,finished", [(1.9,2.1),(2.13,2.2),(2.05,2.01)])
def test_invalid_or_over_budget_acceptance_rejected(ready,finished):
    s=ObservationSchedule(0.,wait_s=.12);s.current(2.)
    with pytest.raises(ValueError):s.accept(ready,finished,feedback_sequence=1,wrist_source_ns=1)


def test_no_feedback_or_bounded_mode_image_reuse():
    s=ObservationSchedule(0.,wait_s=.12);s.current(2.)
    s.accept(2.01,2.03,feedback_sequence=10,wrist_source_ns=10)
    s.current(2.5)
    with pytest.raises(ValueError):s.accept(2.51,2.53,feedback_sequence=10,wrist_source_ns=11)
    with pytest.raises(ValueError):s.accept(2.51,2.53,feedback_sequence=11,wrist_source_ns=10)


def test_last_open_candidate_closes_after_new_candidates_stop():
    s=ObservationSchedule(0.,wait_s=.12);s.current(2.)
    assert s.current(2.05,allow_new=False) is not None
    assert s.reject("NO_RGB_FRAME",2.13,retryable=True)
    assert s.current(2.6,allow_new=False) is None and len(s.slots)==1


def test_pure_preview_stats_and_camera_info_do_not_write_image_files(tmp_path):
    class Bridge:
        def imgmsg_to_cv2(self,*a,**k):raise AssertionError("preview recorder must not encode")
    r=RealRecorder(tmp_path,{})
    cam=CameraRecordAdapter(r,bridge=Bridge(),camera_id="environment_rgb",record_samples=False)
    msg=NS(header=NS(stamp=NS(sec=1,nanosec=2),frame_id="environment"),width=2,height=1)
    assert cam.rgb(msg) is None
    assert cam.stats["rgb"].count==1
    assert not list((r.path/"cameras/environment_rgb/camera").iterdir())
    info=NS(header=msg.header,width=2,height=1,distortion_model="plumb_bob",k=[0]*9,d=[],r=[0]*9,p=[0]*12)
    cam.camera_info("rgb",info)
    r.close()
    events=[json.loads(x) for x in (r.path/"diagnostics/events.jsonl").read_text().splitlines()]
    assert events[0]["camera_id"]=="environment_rgb"

from cable_robot_vla.observation_schedule import current_feedback


def feedback_fixture():
    return {"feedback":{"feedback":{"valid":True,"report":{"sequence":10,"complete":True}}},
            "feedback_received":.95,"raw_report":{"sequence":11,"complete":True},"raw_received":.96}


def test_new_invalid_raw_report_never_hidden_by_older_embedded_report():
    latest=feedback_fixture();latest["raw_report"]["complete"]=False
    with pytest.raises(ValueError,match="RAW_FEEDBACK_INVALID"):
        current_feedback(latest,1.)


def test_current_driver_invalid_or_fault_never_hidden_by_valid_history():
    latest=feedback_fixture();latest["feedback"]["feedback"]["valid"]=False
    with pytest.raises(ValueError,match="FEEDBACK_INVALID"):
        current_feedback(latest,1.)
    latest=feedback_fixture();latest["feedback"]["gate"]={"error":"READ_TIMEOUT"}
    with pytest.raises(ValueError,match="FEEDBACK_CURRENT_FAULT"):
        current_feedback(latest,1.)


@pytest.mark.parametrize("field,value", [
    ("feedback_received",1.01),("raw_received",1.01),
    ("feedback_received",.1),("raw_received",.1),
])
def test_future_or_stale_receipts_rejected(field,value):
    latest=feedback_fixture();latest[field]=value
    with pytest.raises(ValueError):current_feedback(latest,1.)


def test_newest_report_unique_consumption_and_legacy_status_only():
    latest=feedback_fixture()
    report,received=current_feedback(latest,1.,10)
    assert report["sequence"]==11 and received==.96
    with pytest.raises(ValueError,match="RAW_SEQUENCE_REUSED"):
        current_feedback(latest,1.,11)
    del latest["raw_report"]
    assert current_feedback(latest,1.)[0]["sequence"]==10

def test_expiry_reports_latest_rejection_even_when_reason_repeats():
    s=ObservationSchedule(0.,wait_s=.12);s.current(2.)
    s.reject("IMAGE_STATE_RECEIVE_SKEW_EXCEEDED",2.01,retryable=True)
    s.reject("RAW_FEEDBACK_INVALID",2.02,retryable=True)
    s.reject("IMAGE_STATE_RECEIVE_SKEW_EXCEEDED",2.03,retryable=True)
    assert s.pending.last_reason=="IMAGE_STATE_RECEIVE_SKEW_EXCEEDED"
