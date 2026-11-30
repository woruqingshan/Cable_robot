"""Collector acceptance gates; synthetic ROS topic payloads, no hardware access."""
import pytest

from handeye_calibration.collector import check_feedback


def example(now=2_000_000_000):
    status = {"received_ns": now - 10_000_000,
              "data": {"collector_state": "RUNNING", "motion_error": None,
                       "gate": {"error": None}, "feedback": {"valid": True},
                       "source_type": "unknown", "physical_calibrated": False}}
    reports = []
    for index in range(20):
        reports.append({"received_ns": now - 950_000_000 + index * 50_000_000,
                        "data": {"sequence": index, "complete": True,
                                 "source_type": "unknown", "canonical_observation_eligible": False,
                                 "channels": [{"servo_id": id_, "raw_pulse": 500,
                                               "outer_frame_validated": True,
                                               "source_type": "unknown", "error": None}
                                              for id_ in (1, 2, 3, 4, 5, 10)]}})
    return status, reports, now


def test_stationary_diagnostic_stream_is_accepted():
    status, reports, now = example()
    latest, quality = check_feedback(status, reports, now)
    assert latest["sequence"] == 19 and quality["group_count"] == 20


def test_gate_fault_prevents_capture():
    status, reports, now = example()
    status["data"]["gate"]["error"] = "READ_TIMEOUT"
    with pytest.raises(ValueError, match="gate fault"):
        check_feedback(status, reports, now)


def test_motion_and_replay_prevent_capture():
    status, reports, now = example()
    reports[-1]["data"]["channels"][0]["raw_pulse"] = 510
    with pytest.raises(ValueError, match="not stationary"):
        check_feedback(status, reports, now)
    reports[-1]["data"]["channels"][0]["raw_pulse"] = 500
    reports[-1]["data"]["sequence"] = 18
    with pytest.raises(ValueError, match="replay"):
        check_feedback(status, reports, now)


def test_missing_or_stale_feedback_prevents_capture():
    status, reports, now = example()
    with pytest.raises(ValueError, match="missing or stale"):
        check_feedback(None, reports, now)
    stale_reports = reports[:10]
    for item in stale_reports:
        item["received_ns"] -= 40_000_000
    with pytest.raises(ValueError, match="latest feedback report is stale"):
        check_feedback(status, stale_reports, now)
