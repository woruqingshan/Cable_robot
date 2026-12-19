"""One finite passive observation. No command publisher, service call or device open."""
from pathlib import Path
import hashlib
import json
import sys
import time
from urllib.request import urlopen

from deployment.local.feedback_estimator import Shadow
from deployment.local.phase16f_audit import identity, graph, optical
from deployment.local.phase15_feedback import Stream, STATUS
from deployment.local.phase1_supervised import require, TOPIC, BUS


def main(root):
    import rclpy
    from std_msgs.msg import String,UInt16
    from ros_robot_controller_msgs.msg import ServosPosition as BusPosition
    from servo_controller_msgs.msg import ServosPosition
    root.mkdir(exist_ok=False)
    rclpy.init()
    node=rclpy.create_node("phase16f_shadow")
    model=Shadow()
    with (root/"events.jsonl").open("x",buffering=1) as log:
        def emit(kind,**data):
            print(json.dumps(dict(kind=kind,t=time.monotonic_ns(),**data),allow_nan=False),file=log)
        def reject(_):
            raise ValueError("command observed")
        node.create_subscription(ServosPosition,TOPIC,reject,10)
        node.create_subscription(BusPosition,BUS+"set_position",reject,10)
        node.create_subscription(UInt16,"/ros_robot_controller/battery",lambda v:emit("battery",value=v.data),10)
        node.create_subscription(String,STATUS,lambda m:emit("status",data=json.loads(m.data)),10)
        try:
            start_id=identity()
            time.sleep(2)
            hashes={f.name:hashlib.sha256(f.read_bytes()).hexdigest()
                    for f in Path(__file__).parent.glob("*.py") if f.name.startswith(
                        ("phase16f","feedback_estimator","phase15_feedback","phase15_stationary","phase1_supervised"))}
            emit("audit",source=hashes,identity=start_id,pubs=graph(node),optical=optical())
            stream=Stream(node)
            start=last_graph=time.monotonic()
            last_frame=0
            n=0
            while time.monotonic()-start<125:
                row=stream.next(timeout=5 if n==0 else .45)
                now=time.monotonic_ns()
                emit("pulse",row=row,received=now)
                output=model.step(row,now)
                emit("shadow",output=output)
                require(output["state"]!="FEEDBACK_FAULT","fault")
                n+=1
                if time.monotonic()-last_graph>=2:
                    graph(node)
                    last_graph=time.monotonic()
                try:
                    with urlopen("http://127.0.0.1:8767/status.json",timeout=.08) as f:
                        view=json.load(f)
                    frame=view["frame"]
                    if last_frame<frame["t"] and 0<=time.monotonic_ns()-frame["t"]<=500_000_000:
                        last_frame=frame["t"]
                        print(json.dumps(dict(kind="frame",**frame)),file=log)
                except (OSError,ValueError,KeyError):
                    emit("optical_gap")
            require(n>=1200 and identity()==start_id,"sample count or owner")
            emit("complete",n=n,pubs=graph(node),optical=optical())
        except BaseException as exc:
            emit("error",error=repr(exc),output=model.step(None,time.monotonic_ns()))
            raise
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__=="__main__":
    main(Path(sys.argv[1]))
