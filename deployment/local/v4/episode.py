"""D1 metadata to episode records. No image upload or robot commands."""
import hashlib
import numpy as np
from deployment.local.phase18e import encode_state


def frame(record,tr,*,episode,index,stage,model,images,calibration=None,
          executed=None,command=None,action_ns=None,feedback=None,terminal=False,
          success=None,source="archive",max_skew=.05):
    state=encode_state(record,tr,max_skew=max_skew)
    measured=state["robot_state"]
    task=state["task_state"]
    timestamp=round(max(measured["receive_s"])*1e9)
    if action_ns is not None and action_ns<timestamp:
        raise ValueError("action precedes observation")
    return dict(episode_id=episode,frame_index=index,timestamp=timestamp,
                observation_id=record["observation_id"],source=source,
                environment_image=images["environment_rgb"],wrist_image=images["wrist_rgb"],
                joint_position=measured["q"].tolist(),joint_velocity=None,
                raw_pulse=measured["pulse"].tolist(),gripper_state=float(measured["gripper_rad"]),
                ee_position=task["xyz_m"].tolist(),ee_orientation=task["rotvec_rad"].tolist(),
                tcp_pose=None,command_action=command,executed_action=executed,
                measured_feedback=feedback,language_instruction=record["language_instruction"],
                task_stage=stage,terminal=terminal,task_success=success,
                camera_timestamp=record["camera_timestamps"],feedback_timestamp=record["feedback_timestamp"],
                receive_span_s=state["receive_span_s"],action_timestamp=action_ns,
                calibration_version=calibration,robot_model_version=model)


def vector(row,kind):
    joint=row["joint_position"]
    pose=row["ee_position"]+row["ee_orientation"]
    x={"joint":joint,"cartesian":pose,"hybrid":joint+pose}[kind]
    v=np.asarray(x+[row["gripper_state"]],dtype=float)
    if not np.isfinite(v).all():
        raise ValueError("missing state")
    return v


def split(group):
    # Group all related episodes before splitting.
    v=int(hashlib.sha256(group.encode()).hexdigest()[:8],16)%10
    return "train" if v<8 else ("validation" if v==8 else "test")


def chunks(rows,n=10,*,max_delay_ns):
    """Executed absolute arm+gripper setpoints, not raw LIBERO actions."""
    if n<1 or len({r["episode_id"] for r in rows})!=1:
        raise ValueError("single episode required")
    if len({r["observation_id"] for r in rows}) != len(rows):
        raise ValueError("duplicate observation")
    for i,r in enumerate(rows):
        if i and (r["frame_index"]!=rows[i-1]["frame_index"]+1 or
                  r["timestamp"]<=rows[i-1]["timestamp"] or rows[i-1]["terminal"]):
            raise ValueError("episode boundary or discontinuity")
    for i in range(len(rows)-n+1):
        w=rows[i:i+n]
        if any(r["executed_action"] is None or r["action_timestamp"] is None for r in w):
            continue
        if any(not 0<=r["action_timestamp"]-r["timestamp"]<=max_delay_ns or
               (i+j+1<len(rows) and r["action_timestamp"]>=rows[i+j+1]["timestamp"])
               for j,r in enumerate(w)):
            continue
        a=np.array([r["executed_action"] for r in w],dtype=float)
        if a.shape!=(n,6) or not np.isfinite(a).all():
            raise ValueError("expected six finite executed setpoints")
        yield i,a


def training_row(row,action,kind):
    return {"episode_index":row["episode_id"],"frame_index":row["frame_index"],
            "observation.state":vector(row,kind),"task":row["language_instruction"],
            "observation.images.wrist":row["wrist_image"],
            "observation.images.environment":row["environment_image"],"action":action}

