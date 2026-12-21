"""Offline fixtures only. No ROS commands."""
from types import SimpleNamespace

import numpy as np
import pytest

from deployment.local.phase15_feedback import publishers_ready, STATE
from deployment.local.phase15_suite import pilot_cases, chain_preview
from deployment.local.phase16g_measure import measurement


def test_discovery():
    pub = SimpleNamespace(node_namespace="/", node_name="ros_robot_controller")
    node = SimpleNamespace(get_publishers_info_by_topic=lambda t: [] if t == STATE else [pub])
    assert not publishers_ready(node, bootstrap=True)
    with pytest.raises(ValueError):
        publishers_ready(node, bootstrap=False)
    unknown = SimpleNamespace(node_namespace="_NODE_NAMESPACE_UNKNOWN_", node_name="_NODE_NAME_UNKNOWN_")
    node.get_publishers_info_by_topic = lambda t: [unknown]
    assert not publishers_ready(node, bootstrap=True)
    with pytest.raises(ValueError):
        publishers_ready(node, bootstrap=False)
    node.get_publishers_info_by_topic = lambda t: [pub, pub]
    with pytest.raises(ValueError):
        publishers_ready(node, bootstrap=True)
    node.get_publishers_info_by_topic = lambda t: [pub]
    assert publishers_ready(node, bootstrap=False)


def test_pilot_is_separate():
    s = pilot_cases()["G_pilot"]
    assert s["direction"] == [0,0,1] and s["mm"] == 8 and s["mode"] == "full_pose"
    assert s["steps"] == 1 and s["total_s"] == 6
    for names in [["G_pilot","E1"], ["G_pilot","G_pilot"]]:
        with pytest.raises(ValueError):
            chain_preview(None, None, {"suite": names})


def synthetic():
    row = dict(start=[500]*6, pulse=[508]+[500]*4, duration_s=6, goal=np.eye(4))
    vision = []
    for i in range(100):
        t = i*100_000_000+10_000_000
        p = 500+round(8*min(1,max(0,(i-20)/60)))
        vision.append(dict(t=t, kind="pulse", row=[i,t-1,t,p]+[500]*5))
        vision.append(dict(t=t, kind="frame", stamp=t, depth_stamp=t,
                           point=dict(xyz=[0,0,p], inliers=11)))
    def fk(p):
        x = np.eye(4)
        x[2,3] = p[0]/1000
        return x
    return SimpleNamespace(fk=fk), vision, 2_000_000_000, 8_200_000_000, row


def test_synced_endpoints():
    r = measurement(*synthetic())
    assert np.allclose(r["feedback_base_mm"], [0,0,8])
    assert r["visual_camera_mm"] == [0,0,8]
    assert r["trace"][40]["shadow"]["delay_ms"] == 200


@pytest.mark.parametrize("kind", ["pulse", "frame"])
def test_missing_coverage(kind):
    tr, v, a, b, row = synthetic()
    v = [x for x in v if x["kind"] != kind or not 4e9 < x["t"] < 5e9]
    with pytest.raises(ValueError):
        measurement(tr, v, a, b, row)


def test_single_dispatch_without_recovery(monkeypatch):
    from deployment.local import phase1_supervised as control
    from deployment.local import phase15_suite as suite

    p = np.array([500]*6)
    target = np.array([500,493,514,494,500])
    row = dict(start=p.tolist(), pulse=target.tolist(), duration_s=6,
               urdf="fixture", target_rad=[0]*5)
    def solve(tr, start, spec, region):
        assert spec == pilot_cases()["G_pilot"]
        return dict(OFFLINE_IK_PASS=True, rejection=None, rows=[row])
    monkeypatch.setattr(suite, "plan_case", solve)
    paths, _ = chain_preview(SimpleNamespace(rate=22), p,
                             dict(suite=["G_pilot"], rate=22, region={}))
    assert list(paths) == ["G_pilot"] and len(paths["G_pilot"]) == 1
    commands = []
    arm = SimpleNamespace(move_joint=lambda cmd, sec: commands.append((cmd, sec)))
    adapter = SimpleNamespace(encode=lambda *a, **k: [target], decode=lambda a: np.zeros((1,5)))
    clock = [10**9]
    monkeypatch.setattr(control, "time", SimpleNamespace(
        monotonic_ns=lambda: clock[0], sleep=lambda _: None))
    def read(prev):
        clock[0] = prev+100_000_000
        actual = p.copy()
        actual[:5] += np.rint((target-p[:5])*min(1,(clock[0]-10**9)/6e9)).astype(int)
        return actual, clock[0]
    control.execute_segment(arm, adapter, row, np.array([[470,530]]*5), p, clock[0],
                            read, lambda: None, lambda *a, **k: None, rate=22,
                            validate_actual=lambda x: None, assess=lambda x: dict(state="JOINT_REACHED"))
    assert commands == [({2:493,3:514,4:494},6)]
