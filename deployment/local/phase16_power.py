"""Stationary, read-only bus diagnostics through the sole enhanced RRC."""
import argparse
import json
import time
from pathlib import Path

from deployment.local.phase15_feedback import Stream, STATUS
from deployment.local.phase1_supervised import owner, require, TOPIC, BUS
from deployment.local.vendor_servo_snapshot import SERVICE


def main():
    import rclpy
    from std_msgs.msg import UInt16, String
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import GetBusServoCmd, ServosPosition as BusPosition
    from servo_controller_msgs.msg import ServosPosition
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    identity=owner()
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
                    record("servo",dict(id=sid,temp=list(data.temperature),limit=list(data.voltage_limit),
                                        max_temp=list(data.max_temperature_limit)))
                    require(len(data.temperature)==1,"temperature missing")
                    pending=None
            if now>=next_query and pending is None and now-start<123:
                sid=(3,4,2,1)[idx%4]
                req=GetBusServoState.Request()
                req.cmd=[GetBusServoCmd(id=sid,get_temperature=1,get_voltage_limit=int(idx<4),
                                          get_max_temperature_limit=int(idx<4))]
                sent=now
                pending=client.call_async(req)
                idx+=1
                next_query=now+2
        require(identity==owner(),"owner changed")
        record("complete",idx)
    node.destroy_node()
    rclpy.shutdown()


if __name__=="__main__":
    main()
