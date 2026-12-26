"""Read-only State projection for paired phase18d meta records."""
import numpy as np
from scipy.spatial.transform import Rotation


def encode_state(record, tr, *, mode="baseline", max_skew=.05,
                 task_to_source=None, finger_map=None):
    pulse = np.array(record["joint_pulse"], copy=True)
    q = tr.q(pulse)
    if not np.allclose(q, record["joint_rad"], atol=1e-6, rtol=0):
        raise ValueError("feedback and decoded angles disagree")
    grip = record["gripper_state"]
    timing = record["synchronization_quality"]
    if timing["status"] != "paired" or grip["unit"] != "rad":
        raise ValueError("unpaired or unknown gripper unit")
    stamps = np.array([timing[k+"_receive_monotonic_s"] for k in ("wrist","environment")]
                      + [end*1e-9 for _,end in record["feedback_timestamp"]])
    skew = float(np.ptp(stamps))
    if not np.isfinite(skew) or skew > max_skew:
        raise ValueError("receive span exceeds diagnostic window")
    pose = tr.fk(pulse)
    robot = dict(pulse=pulse, q=q, gripper_rad=grip["position"], receive_s=stamps)
    task = dict(frame="base_link", link="end_effector_link", nominal_T=pose,
                xyz_m=pose[:3,3], rotvec_rad=Rotation.from_matrix(pose[:3,:3]).as_rotvec())
    if mode == "baseline":
        model = np.zeros(8)
    elif mode == "diagnostic":
        model = np.r_[task["xyz_m"],task["rotvec_rad"],0.,0.]
    elif mode == "libero_proxy":
        if task_to_source is None or finger_map is None:
            raise ValueError("source frame/tool and two-finger mappings required")
        T = task_to_source(pose.copy())
        model = np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_rotvec(),
                      finger_map(grip["position"])]
    else:
        raise ValueError(mode)
    if model.shape != (8,) or not np.isfinite(model).all():
        raise ValueError("invalid LIBERO representation")
    return dict(robot_state=robot, task_state=task, model_state=model,
                mode=mode, normalized=False, receive_span_s=skew, observation_id=record["observation_id"])


def differences(base, value):
    delta = np.asarray(value)-np.asarray(base)
    if delta.ndim != 2 or delta.shape[1] < 7:
        raise ValueError("expected time by channel array")
    return dict(first=float(np.linalg.norm(delta[0])), chunk=float(np.linalg.norm(delta)),
                channels=[float(np.linalg.norm(delta[:,sl])) for sl in
                          (slice(3),slice(3,6),slice(6,7))])


def compare_seeds(records):
    """C records store decoded actions only. Never impute missing layers."""
    out = {}
    for seed, groups in records.items():
        b = groups["S0"]
        out[seed] = {}
        for key, row in groups.items():
            if not key.startswith("S"):
                continue
            diff = np.subtract(row["normalized"],b["normalized"])
            out[seed][key] = dict(normalized_l2=float(np.linalg.norm(diff)),
                same_tokens=row["tokens"]==b["tokens"], decoded=differences(b["a"],row["a"]))
    return out


def experiment_groups(matched, other, alternate=None):
    """Unnormalized diagnostic inputs. S6 repeats S1 with identical noise."""
    state = matched["model_state"]
    if matched["mode"]=="baseline" or other["mode"] != matched["mode"]:
        raise ValueError("use comparable non-baseline states")
    if matched["observation_id"] == other["observation_id"]:
        raise ValueError("S5 needs a distinct record")
    result = dict(S0=np.zeros(8), S1=state.copy(), S5=other["model_state"].copy(),
                  S6=state.copy())
    for key,i,x in (("S2",0,.1),("S3",3,.2),("S4",6,[.02,-.02])):
        result[key] = np.zeros(8)
        result[key][i:i+np.size(x)] = x
    if alternate is not None:
        if alternate["mode"]!=matched["mode"]:
            raise ValueError("representation mismatch")
        result["S7"] = alternate["model_state"].copy()
    return result


def evaluate_groups(groups, infer, adapt, noise):
    """infer closes over one immutable image pair, prompt and checkpoint."""
    runs = {}
    for key,state in groups.items():
        raw,decoded,latency = infer(state.copy(),noise.copy())
        decoded = np.asarray(decoded)
        if decoded.shape != (10,7):
            raise ValueError("unexpected policy output")
        runs[key] = (raw, decoded, latency, adapt(decoded.copy()))
    base_raw, base, _, _ = runs["S0"]
    return {k:dict(raw=differences(base_raw,r),decoded=differences(base,d),
                   latency_s=t,adapted=a,xyz_sum=d[:,:3].sum(axis=0).tolist())
            for k,(r,d,t,a) in runs.items()}
