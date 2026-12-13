"""New real-vendor integration checks. No saved experiment or hardware access."""
import importlib.util
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from reference_fk import reference_fk, pose_errors
from workspace_analysis.robot.model import load_model
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location("r3b_experiment",ROOT/"experiments/run_r3b_vendor.py")
r3b=importlib.util.module_from_spec(spec)
spec.loader.exec_module(r3b)


def solver():
    return ReferencePoseIK(load_model(ROOT/"config/workspace.yaml"))


def test_vendor_fk_random_independent_reference():
    ik=solver()
    rng=np.random.default_rng(20261213)
    for q in rng.uniform(ik.limits[:,0],ik.limits[:,1],size=(100,5)):
        expected=reference_fk(ik.model.urdf_xml,q,base_frame=ik.model.base_frame,
                              ee_frame=ik.model.ee_frame,joint_order=ik.model.joint_order)
        p,r=pose_errors(ik.fk(q),expected)
        assert p<1e-10 and r<1e-10


def test_idc_frame_phases_and_fixed_seed_comparison():
    cases=[c for c in r3b.make_cases(solver().fk) if c["stage"]=="B2"]
    assert len(cases)==18 and len(set(r3b.PHASES))==5
    for first,second in zip(cases[::2],cases[1::2]):
        np.testing.assert_array_equal(first["goals"],second["goals"])
        assert not np.array_equal(first["q0"],second["q0"])
        port=first["port"]
        for offset,goal in zip(r3b.OFFSETS_M,first["goals"]):
            np.testing.assert_allclose(goal[:3,3]-port[:3,3],offset*port[:3,2],atol=1e-12)
            np.testing.assert_array_equal(goal[:3,:3],port[:3,:3])
    assert r3b.OFFSETS_M[6]>r3b.OFFSETS_M[4]
    assert r3b.OFFSETS_M[-1]<0


def test_four_solvers_zero_and_far_rejection():
    ik=solver()
    cases={c["name"]:c for c in r3b.make_cases(ik.fk) if c["stage"]=="B1"}
    for mode in r3b.MODES:
        zero=r3b.evaluate(ik,cases["zero"],mode)
        assert zero["strict_complete"] and zero["task_complete"]
        far=r3b.evaluate(ik,cases["far_unreachable"],mode)
        assert not far["strict_complete"] and not far["task_complete"]
        assert far["joint_margin_min_rad"]>=-1e-10


def test_position_only_does_not_imply_strict_pose_pass():
    ik=solver()
    case=next(c for c in r3b.make_cases(ik.fk) if c["name"]=="orientation_conflict")
    result=r3b.evaluate(ik,case,"R2_position_only")
    assert result["position_max_m"]<.005
    assert result["orientation_max_rad"]>.10
    assert not result["strict_complete"]
    assert result["collision"]=="NOT_CHECKED"
    assert result["physical_motion"]=="PHYSICAL_MOTION_NOT_RUN"


def test_scene_port_axis_adaptation(tmp_path):
    import sys
    sys.path.insert(0,str(ROOT/"experiments"))
    from inspect_r3b_simulation import make_scene
    port=solver().fk([0.,-.4,1.2,np.pi/2-.8,0.])
    scene=make_scene(port,tmp_path/"scene.yaml")
    frame=scene.frame_graph.resolve("base_link",scene.ports[0]["frame"])
    np.testing.assert_allclose(frame[:3,:3]@np.array(scene.ports[0]["insertion_axis_local"]),port[:3,2],atol=1e-12)
    assert len(scene.collision_objects)==7
    assert scene.provenance["hardware_verified"] is False


def test_real_replay_requires_explicit_counterfactual_q0(tmp_path):
    import sys,json,pytest
    sys.path.insert(0,str(ROOT/"experiments"))
    from replay_r3b_vla import load_inputs
    path=ROOT/"config/r3b_replay.json"
    cfg,source,_=load_inputs(path)
    assert len(source["runs"])==2
    ik=solver()
    from workspace_analysis.retargeting.horizon_ik import build_fixed_references
    for sample in source["runs"].values():
        q=np.array(cfg["initial_states"][0]["q0_rad"])
        fixed=build_fixed_references(sample["action"],ik,q,ik.tcp(q),np.eye(4),mode="source_faithful")
        np.testing.assert_array_equal(fixed["native_action"],sample["action"]["values"])
        assert len(fixed["gripper_intents"])==10
    cfg["initial_states"][0]["matches_action_observation"]=True
    bad=tmp_path/"mislabelled.json";bad.write_text(json.dumps(cfg))
    with pytest.raises(ValueError,match="no matched original q0"):load_inputs(bad)
