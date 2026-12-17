"""Stock driver only. Read-only 60 s preflight, no command publishers."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from deployment.local.phase1_supervised import active_graph, owner, require, sample, TOPIC, BUS
from deployment.local.vendor_servo_snapshot import SERVICE


def verify_window(health, current_owner, now_ns):
    require(current_owner[3]=="start_app_node.service" and health["owner"]==current_owner
            and health["unchanged"] and health["error"] is None and health["elapsed"]>=60
            and health["valid"]==len(health["rows"]) and health["valid"]>=120
            and not health["counts"]["commands"] and health["counts"]["imu"]
            and health["counts"]["battery"], "stock health window failed")
    rows = np.asarray(health["rows"])
    require(rows.shape==(health["valid"],8) and rows.dtype.kind=="i"
            and np.all(np.diff(rows[:,:2].ravel())>0)
            and rows[-1,1]<=health["end_ns"] and rows[-1,1]-rows[0,0]>=59e9
            and np.all(rows[:,1]-rows[:,0]<=500_000_000)
            and np.all((rows[:,2:]>=0) & (rows[:,2:]<=1000))
            and np.all(np.abs(np.diff(rows[:,2:],axis=0))<=3)
            and 0<=now_ns-health["end_ns"]<900e9, "unstable or expired static window")


def main():
    import rclpy
    from ros_robot_controller_msgs.srv import GetBusServoState
    from ros_robot_controller_msgs.msg import ServosPosition as BusPosition
    from servo_controller_msgs.msg import ServosPosition
    from sensor_msgs.msg import Imu
    from std_msgs.msg import UInt16

    parser = argparse.ArgumentParser()
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    identity = owner()
    require(identity[3] == "start_app_node.service", "stock driver required")
    rclpy.init()
    node = rclpy.create_node("phase14_static")
    counts = dict(commands=0, imu=0, battery=0)

    def counter(key):
        def inc(_):
            counts[key] += 1
        return inc

    node.create_subscription(ServosPosition, TOPIC, counter("commands"), 10)
    node.create_subscription(BusPosition, BUS+"set_position", counter("commands"), 10)
    node.create_subscription(Imu, "/ros_robot_controller/imu_raw", counter("imu"), 10)
    node.create_subscription(UInt16, "/ros_robot_controller/battery", counter("battery"), 10)
    client = node.create_client(GetBusServoState, SERVICE)
    rows = []
    last = valid = 0
    error = None
    require(client.wait_for_service(timeout_sec=4), "missing readback")
    deadline = time.monotonic()+5
    while True:
        try:
            active_graph(node, observe_bus=True)
            break
        except ValueError:
            if time.monotonic()>=deadline:
                raise
            rclpy.spin_once(node,timeout_sec=.05)
    start = time.monotonic()
    while time.monotonic()-start < 60:
        try:
            p, last = sample(node, client, last, lambda _, sample: rows.append([
                sample["host_request_start_monotonic_ns"], sample["host_response_end_monotonic_ns"],
                *sample["pulses"].values()]))
            valid += 1
            require(counts["commands"] == 0, "unexpected activity")
        except (TimeoutError, ValueError) as exc:
            error = repr(exc)
            break
        time.sleep(.08)
    elapsed = time.monotonic()-start
    active_graph(node, observe_bus=True)
    spans = [(r[1]-r[0])/1e6 for r in rows]
    pulses = np.array(rows)[:,2:] if rows else None
    result = dict(max_jump=np.abs(np.diff(pulses,axis=0)).max(axis=0).tolist() if len(rows)>1 else None,
                  jumps_gt3=(np.abs(np.diff(pulses,axis=0))>3).sum(axis=0).tolist() if len(rows)>1 else None,
                  owner=identity, unchanged=owner() == identity, counts=counts, elapsed=elapsed,
                  valid=valid, error=error, timeout=int(bool(error and 'Timeout' in error)),
                  median_p95_max_ms=np.percentile(spans, [50,95,100]).tolist() if rows else [],
                  last=rows[-1][2:] if rows and not error else None, end_ns=time.monotonic_ns())
    print(result, flush=True)
    with args.out.open("x") as f:
        json.dump(dict(result, rows=rows), f, allow_nan=False)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
