import numpy as np
import pytest
from deployment.local.phase16g4_supervision import raw_decision, outcomes


def classify(p, prev=None):
    return raw_decision([497,764,15,217,498,488],[527,764,15,217,498],p,
                        [[485,539],[722,776],[3,57],[205,259],[486,510]],prev)


def test_hold_causal_and_after_stop():
    a=[513,764,15,217,498,489]
    trigger=[513,764,16,223,498,489]
    r=classify(trigger,a)
    assert r["stop"] and r["kind"]=="HELD_UNCONFIRMED" and not r["confirmation_wait_ms"]
    assert classify(trigger,trigger)["kind"]=="PERSISTENT_DEVIATION"
    p=[513,764,15,221,498,489]
    assert not classify(p,a)["stop"] and classify(p,p)["stop"]


@pytest.mark.parametrize("p,reason",[
    ([493,764,15,217,498,489],"ACTIVE_REVERSE"),
    ([533,764,15,217,498,489],"ACTIVE_OVERSHOOT"),
    ([513,764,15,262,498,489],"BOUND_OR_GRIPPER"),
    ([513,764,15,217,498,494],"BOUND_OR_GRIPPER"),
    ([513,764,19,221,498,489],"CORRELATED_ANOMALY"),
    ([513,764,15,217,498],"FEEDBACK_FAULT")])
def test_stop(p,reason):
    r=classify(p)
    assert r["stop"] and r["kind"]==reason


def test_independent_outcomes():
    assert outcomes(True,reached=False,optical=False)==[
        "MOTION_COMPLETED","TRACKING_ERROR","TARGET_NOT_REACHED","MEASUREMENT_INVALID"]
    assert outcomes(False,stop=True,feedback_fault=True)==[
        "MOTION_INTERRUPTED","FEEDBACK_FAULT","SAFETY_STOP"]


def test_optical_ready():
    import pytest
    from deployment.local.phase16_vision import ready_optics
    ticks = iter([1, 1, None, 2, 3, 4])

    def read():
        t = next(ticks)
        if t is None:
            raise ValueError("missing or stale dynamic optical reference")
        return dict(t=t)

    assert ready_optics(read) == dict(t=4, startup_gaps=1)
    with pytest.raises(ValueError, match="timeout"):
        ready_optics(lambda: dict(t=1), timeout=.1)


@pytest.mark.parametrize("reason", ["STOP", "controller fault", "feedback lost", "held drift"])
def test_live_fault_latches_stop(reason):
    from types import SimpleNamespace
    import time
    from deployment.local.phase1_supervised import execute_segment

    history = []
    start = np.array([497, 764, 15, 217, 498, 488])
    target = [527, 764, 15, 217, 498]
    plan = dict(target_rad=[0]*5, urdf="mock", pulse=target,
                start=start.tolist(), duration_s=6)
    arm = SimpleNamespace(move_joint=lambda p, d: history.append(p),
                          stop_arm=lambda: history.append("stop"))
    adapter = SimpleNamespace(encode=lambda *a, **kw: np.array([target]),
                              decode=lambda a: np.zeros((1, 5)))

    def check():
        if history and reason in ("STOP", "controller fault"):
            raise ValueError(reason)

    def read(last):
        if reason == "feedback lost":
            raise ValueError(reason)
        return start + [1, 0, 0, 4, 0, 0], last + 100000000

    expected = "persistent held drift" if reason == "held drift" else reason
    with pytest.raises(ValueError, match=expected):
        execute_segment(arm, adapter, plan, np.array([[0, 1000]]*5), start,
                        time.monotonic_ns(), read, check, lambda *a, **kw: None,
                        validate_actual=lambda p: None, assess=lambda p: None, rate=22)
    assert history == [{1: 527}, "stop"]
