"""Read-only deployment evidence for Phase 1.6-F."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time
from urllib.request import urlopen

from deployment.local.phase1_supervised import owner, require, TOPIC, BUS
from deployment.local.phase15_feedback import STATE, RAW, STATUS
from deployment.local.phase15_suite import controller


def graph(node):
    expected={TOPIC:[], "/joint_controller":[], BUS+"set_state":[],
              BUS+"set_position":["servo_manager"],"/ros_robot_controller/set_motor":[],
              RAW:["ros_robot_controller"],STATE:["ros_robot_controller"],STATUS:["ros_robot_controller"]}
    pubs={k:sorted(x.node_name for x in node.get_publishers_info_by_topic(k)) for k in expected}
    require(pubs==expected,str(pubs))
    for k,name in [(TOPIC,"controller_manager"),(BUS+"set_position","ros_robot_controller"),
                   (BUS+"set_state","ros_robot_controller")]:
        require(name in [x.node_name for x in node.get_subscriptions_info_by_topic(k)],"missing "+k)
    return pubs


def optical():
    with urlopen("http://127.0.0.1:8767/status.json",timeout=2) as f:
        s=json.load(f)
    with urlopen("http://127.0.0.1:8765/status.json",timeout=2) as f:
        dual=json.load(f)
    frame=s["frame"]
    require(0<=time.monotonic_ns()-frame["t"]<500_000_000 and s["grid"] and
            (frame["point"] or {}).get("xyz") and max(dual["wrist_age_s"],dual["environment_age_s"])<.5,
            "optical reference unavailable")
    return dict(xyz=frame["point"]["xyz"],grid=s["grid"]["center"],inliers=frame["point"]["inliers"],
                wrist_age_s=dual["wrist_age_s"],environment_age_s=dual["environment_age_s"])


def identity():
    from servo_controller import servo_controller,controller_manager
    source={Path(m.__file__).name:hashlib.sha256(Path(m.__file__).read_bytes()).hexdigest()
            for m in (servo_controller,controller_manager)}
    return dict(rrc=owner(),servo=controller(),source=source,
                git=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip())


if __name__=="__main__":
    import rclpy
    rclpy.init()
    node=rclpy.create_node("phase16f_audit")
    time.sleep(2)
    info=dict(identity=identity(),publishers=graph(node),optical=optical())
    print(info)
    Path(sys.argv[1]).write_text(json.dumps(info,indent=2))
    node.destroy_node()
    rclpy.shutdown()
