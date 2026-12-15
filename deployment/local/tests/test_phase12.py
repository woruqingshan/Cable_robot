import numpy as np
import pytest

from deployment.local.phase1_batch import preview
from deployment.local.phase1_trajectory import Trajectory
from deployment.local.phase12_tracking import measured_row, j3_row
from deployment.local.tests.test_phase1 import rig


def test_multiaxis_ik_and_reseed(rig):
    tr = Trajectory(*rig, 22)
    p = np.array([509,832,83,122,502,505])
    req = dict(kind="witness", destination=[587,682,83,242,502], points=6,
               region=dict(arm_pulse=[[485,610],[655,855],[35,135],[100,270],[475,530]],
                           xyz_mm=[[45,175],[-15,70],[155,265]]))
    rows = preview(tr,p,req,{})[0]["witness"]
    assert len(rows)==6 and all("witness_rad" in r for r in rows)
    assert np.linalg.norm(tr.fk(rows[-1]["pulse"])[:3,3]-tr.fk(p)[:3,3])>.08
    actual = p+[10,-20,0,17,0,0]
    r = measured_row(tr,actual,"witness",rows[1],{},1)
    assert r["start"]==actual.tolist() and r["goal"]==rows[1]["goal"]
    req["region"]["xyz_mm"][0][1]=125
    with pytest.raises(ValueError,match="workspace"):
        preview(tr,p,req,{})


def test_controlled_duration_and_single_axis(rig):
    tr=Trajectory(*rig,22)
    p=np.array([586,688,83,241,502,505])
    r=j3_row(tr,p,103,2.6)
    assert r["pulse"]==[586,688,103,241,502] and r["duration_s"]==2.6
    assert j3_row(tr,p,51,.8)["duration_s"]==pytest.approx(32/22)
    for val in (0,1001,100.4):
        with pytest.raises(ValueError):
            j3_row(tr,p,val,1)


def test_global_holds_reference_and_rejects_modified_action(rig):
    tr=Trajectory(*rig,22)
    p=np.array([509,764,13,218,498,505])
    goal=tr.fk(p+[0,-8,16,-6,0,0])
    template=dict(native=[.1]*7,goal=goal.tolist())
    actions={40:{"values":[[.1]*7]}}
    r=measured_row(tr,p,"global",template,actions,0)
    assert r["goal"]==template["goal"] and r["start"]==p.tolist()
    template["native"][1]=.12
    with pytest.raises(ValueError,match="source"):
        measured_row(tr,p,"global",template,actions,0)


def test_reference_decomposition_on_history(rig):
    import json
    from deployment.local.analyze_phase12_drift import OLD
    from deployment.local.phase1_trajectory import pose_error
    r2=json.loads((OLD/"r2_at_t3_start.json").read_text())
    historical=json.loads((OLD/"steps.json").read_text())[4:]
    tr=Trajectory(*rig,22)
    shift=[]
    for r,goal in zip(historical,r2["targets"],strict=True):
        actual=tr.fk(r["measured_pulse"])
        local=np.array(r["goal"])
        fixed=np.array(goal)
        np.testing.assert_allclose(pose_error(local,actual),r["error_m_rad"],atol=1e-10)
        shift.append(np.linalg.norm(local[:3,3]-fixed[:3,3]))
        candidate=tr.solve(np.array(r["measured_start"]),fixed)
        assert candidate["rounded_error"][0]<=.005
    assert shift[0]<1e-9 and shift[-1]==pytest.approx(.036701,abs=1e-6)
    assert pose_error(fixed,actual)[0]==pytest.approx(.039557,abs=1e-6)


def test_source_digest_rejects_substitution(tmp_path):
    from deployment.local.phase12_tracking import sample40
    (tmp_path/"inference_responses.jsonl").write_text("{}\n"*41)
    with pytest.raises(ValueError,match="historical output"):
        sample40(tmp_path)


def test_incomplete_run_has_no_success_metrics(rig):
    from deployment.local.analyze_phase12_motion import analyze
    with pytest.raises(ValueError,match="incomplete run"):
        analyze({},b'{"event":"failure"}\n')
