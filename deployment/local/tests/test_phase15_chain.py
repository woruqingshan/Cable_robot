import time
from types import SimpleNamespace

import numpy as np
import pytest

from deployment.local.analyze_phase12_drift import rig
from deployment.local.phase15_suite import (chain_boundary, chain_review, continuous_cases,
                                            preview_suite, validate_tube)
from deployment.local.phase1_supervised import execute_segment


def test_chain_has_no_return_and_stays_bounded():
    tr = rig()
    start = np.array([530,764,15,216,501,505])
    req = dict(suite=list(continuous_cases()), rate=22, continuous=True,
               region=dict(arm_pulse=[[458,574],[710,785],[7,55],[196,280],[480,560]],
                           xyz_mm=[[113,161],[-26,44],[164,221]]))
    paths, cases = preview_suite(tr,start,req)
    assert list(paths)==req["suite"] and len(paths)==12
    p = start.copy()
    for k,rows in paths.items():
        assert rows[0]["start"]==p.tolist() and len(rows)==1
        chain_review(tr,p,cases[k],rows)
        validate_tube(tr,p,rows[0],rows[0],continuous=True)
        p[:5] = rows[0]["pulse"]
    with pytest.raises(ValueError):
        chain_boundary(tr,start+13,start)
    with pytest.raises(ValueError):
        preview_suite(tr,start,dict(req,suite=req["suite"][2:]))


@pytest.mark.parametrize("follow,expected", [
    ([530,531,530], "ISOLATED_READING_AFTER_STOP"),
    ([534,534,534], "CONSECUTIVE_REVERSE_READINGS"),
    ([], "UNCONFIRMED"), ([530,530,534], "UNCONFIRMED")])
def test_immediate_stop_then_diagnose(follow, expected):
    tr = rig()
    start = np.array([530,764,15,216,501,505])
    row = tr.solve(start,tr.fk(start-[16,0,0,0,0,0]))
    calls = []
    frames = iter([530,534]+follow)
    def read(prev):
        calls.append("read")
        p = start.copy()
        try:
            p[0] = next(frames)
        except StopIteration:
            raise TimeoutError()
        return p,time.monotonic_ns()
    read.enhanced_audit = True
    arm = SimpleNamespace(move_joint=lambda *a:calls.append("send"),
                          stop_arm=lambda:calls.append("STOP"))
    def log(kind, **data):
        if kind=="reverse_evidence":
            calls.append(data["verdict"])
    with pytest.raises(ValueError,match="reverse motion"):
        execute_segment(arm,tr.a,row,np.array([[2,998]]*5),start,time.monotonic_ns(),
            read,lambda:None,log,rate=22,validate_actual=lambda p:None,assess=lambda p:None)
    assert calls[:4]==["send","read","read","STOP"] and calls[-1]==expected
    assert calls.count("send")==1 and calls.count("read")<=5

def test_suffix_needs_fixed_reference():
    tr = rig()
    p = np.array([497,764,15,221,498,489])
    req = dict(suite=list(continuous_cases())[1:],rate=22,continuous=True,
               region=dict(arm_pulse=[[425,550],[730,815],[7,62],[173,263],[477,560]],
                           xyz_mm=[[99,148],[-40,29],[165,224]]))
    paths,_ = preview_suite(tr,p,req)
    req["suite"] = req["suite"][2:]
    req["reference"] = {k:paths[k] for k in req["suite"]}
    current = np.array([454,786,13,190,498,489])
    resumed,_ = preview_suite(tr,current,req)
    assert list(resumed)==req["suite"] and "X-" not in resumed
    with pytest.raises(ValueError,match="outside approved"):
        chain_boundary(tr,np.array([486,786,11,188,498,489]),paths["Y+"][0]["pulse"])
