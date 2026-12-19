"""Stationary, read-only bus diagnostics through the sole enhanced RRC."""
import argparse
import json
import time
from pathlib import Path

from deployment.local.phase15_feedback import Stream, STATUS
from deployment.local.phase1_supervised import owner, require, TOPIC, BUS
from deployment.local.vendor_servo_snapshot import SERVICE


def voltage_owner():
    """Bind only the isolated read-only voltage build. No motion allowlist changes."""
    import subprocess
    from hashlib import sha256
    from deployment.local.phase1_supervised import ENHANCED_HASHES
    from ros_robot_controller import ros_robot_controller_node
    pid, = subprocess.check_output(["sudo","-n","fuser","/dev/rrc"],timeout=2,
                                   stderr=subprocess.DEVNULL,text=True).split()
    proc=Path("/proc")/str(int(pid))
    require("/idc-vin-readonly-" in (proc/"cgroup").read_text(),"wrong diagnostic unit")
    env=(proc/"environ").read_bytes().split(bytes(1))
    for value in (b"IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL=1",b"IDC_VENDOR_FEEDBACK_ENABLED=1",
                  b"IDC_VENDOR_FEEDBACK_HZ=10",b"IDC_VENDOR_FEEDBACK_TIMEOUT_S=0.1"):
        require(value in env,"diagnostic mode mismatch")
    path, = [v.decode().split("=",1)[1] for v in env if v.startswith(b"PYTHONPATH=")]
    root=next(Path(v)/"ros_robot_controller" for v in path.split(":")
              if (Path(v)/"ros_robot_controller/ros_robot_controller_node.py").is_file())
    require(root.resolve()==Path(ros_robot_controller_node.__file__).resolve().parent,
            "diagnostic overlay mismatch")
    hashes=dict(ENHANCED_HASHES)
    hashes["ros_robot_controller_sdk.py"]="89658cc5e0d0266c649c2f6e791f3896a11102f8e92e06c1c712131f8e46ecc8"
    require(all(sha256((root/k).read_bytes()).hexdigest()==v for k,v in hashes.items()),
            "unexpected voltage candidate")
    return pid,(proc/"stat").read_text().split()[21]


def main():
    import rclpy
    from std_msgs.msg import UInt16, String
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd, ServosPosition as BusPosition
    from servo_controller_msgs.msg import ServosPosition
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    parser.add_argument("--voltage-readonly", action="store_true")
    args=parser.parse_args()
    identify=voltage_owner if args.voltage_readonly else owner
    identity=identify()
    if not args.voltage_readonly:
        require(identity[3].startswith("idc-vendor-feedback-full-"),"enhanced only")
    rclpy.init()
    node=rclpy.create_node("phase16_power_observer")
    stream=Stream(node)
    client=node.create_client(GetBusServoState,SERVICE)
    with args.output.open("x",buffering=1) as log:
        def record(kind,data):
            print(json.dumps([time.monotonic_ns(),kind,data]),file=log)
        def command(_):
            record("external_command",True)
            raise ValueError("not stationary")
        node.create_subscription(ServosPosition,TOPIC,command,10)
        node.create_subscription(BusPosition,BUS+"set_position",command,10)
        node.create_subscription(UInt16,"/ros_robot_controller/battery",lambda m:record("battery",m.data),10)
        node.create_subscription(String,STATUS,lambda m:record("status",json.loads(m.data)),10)
        require(client.wait_for_service(timeout_sec=4),"no read service")
        stream.next(timeout=5)
        start=time.monotonic()
        next_query=start
        pending=None
        idx=0
        while time.monotonic()-start<125:
            row=stream.next()
            record("pulse",row)
            now=time.monotonic()
            if pending is not None:
                require(now-sent<1,"diagnostic timeout")
                if pending.done():
                    result=pending.result()
                    require(result.success and len(result.state)==1,"no response")
                    data=result.state[0]
                    record("servo",dict(id=sid,voltage=list(data.voltage),sent=sent,temp=list(data.temperature),limit=list(data.voltage_limit),
                                        max_temp=list(data.max_temperature_limit)))
                    require(len(data.temperature)==1,"temperature missing")
                    if args.voltage_readonly:
                        require(len(data.voltage)==1,"voltage missing")
                    pending=None
            if now>=next_query and pending is None and now-start<123:
                order=(3,4,2,1,3,4,3,4) if args.voltage_readonly else (3,4,2,1)
                sid=order[idx%len(order)]
                req=GetBusServoState.Request()
                req.cmd=[GetBusServoCmd(id=sid,get_voltage=int(args.voltage_readonly),get_temperature=1,get_voltage_limit=int(idx<4),
                                          get_max_temperature_limit=int(idx<4))]
                sent=now
                pending=client.call_async(req)
                idx+=1
                next_query=now+(.4 if args.voltage_readonly else 2)
        require(identity==identify(),"owner changed")
        record("complete",idx)
    node.destroy_node()
    rclpy.shutdown()


if __name__=="__main__":
    main()
