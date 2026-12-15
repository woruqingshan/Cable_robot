"""Read-only health window for an already running enhanced RRC node."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import time

from deployment.local.phase1_supervised import owner
from deployment.local.vendor_servo_snapshot import query_once, SERVICE, IDS


def current_reading(d, now, previous_seq=None, previous_time=None):
    """Reject incomplete, repeated or stale groups without last-valid fallback."""
    ts = d.get("host_response_received_at_ns")
    p = d.get("raw_pulses")
    seq = d.get("sequence")
    flags = d.get("current_channel_valid")
    if not (d.get("valid") is True and d.get("servo_ids") == list(IDS)
            and isinstance(flags,list) and len(flags)==6 and all(x is True for x in flags)
            and isinstance(p,list) and len(p)==6 and all(type(x) is int and 0<=x<=1000 for x in p)
            and isinstance(ts,list) and len(ts)==6 and all(type(t) is int for t in ts)
            and all(a<b for a,b in zip(ts,ts[1:])) and ts[-1]<=now and now-ts[0]<=500_000_000
            and type(seq) is int and (previous_seq is None or seq>previous_seq)
            and (previous_time is None or ts[0]>previous_time)):
        return None
    return p,ts[-1]


def main():
    import rclpy
    from std_msgs.msg import String, UInt16
    from sensor_msgs.msg import Imu
    from ros_robot_controller_msgs.srv import GetBusServoState
    from patches.jetrover_vendor_feedback.monitor_readonly import Monitor

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds",type=int,default=60)
    parser.add_argument("--out",type=Path,required=True)
    args = parser.parse_args()
    identity = owner()
    rclpy.init()
    node = Monitor()
    counts, errors = Counter(), Counter()
    frames, services = [], []
    last_timestamp=None
    def pulse(msg):
        now = time.monotonic_ns()
        d = json.loads(msg.data)
        nonlocal last_timestamp
        reading=current_reading(d,now,frames[-1][1] if frames else None,last_timestamp)
        if reading:
            last_timestamp=reading[1]
        frames.append((now,d.get("sequence"),*(reading or (None,None))))
    def status(msg):
        d = json.loads(msg.data)
        for key in ("worker_error","receiver_error"):
            if d.get(key):
                errors[str(d[key])] += 1
    def counter(key):
        def inc(_):
            counts[key]+=1
        return inc
    node.create_subscription(String,"/idc_vla/real/feedback/pulse_state",pulse,30)
    node.create_subscription(String,"/idc_vla/real/feedback/status",status,10)
    node.create_subscription(Imu,"/ros_robot_controller/imu_raw",counter("imu"),10)
    node.create_subscription(UInt16,"/ros_robot_controller/battery",counter("battery"),10)
    c=node.create_client(GetBusServoState,SERVICE)
    available=c.wait_for_service(timeout_sec=4)
    began=time.monotonic()
    probe=began+2
    while time.monotonic()-began<args.seconds:
        rclpy.spin_once(node,timeout_sec=.05)
        if available and time.monotonic()>=probe:
            try:
                v=query_once(node,c,deadline_s=.45)
                services.append(dict(t_s=time.monotonic()-began,ms=v["host_transaction_span_ns"]/1e6,
                                     pulse=[v["pulses"][str(j)] for j in IDS]))
            except (TimeoutError, ValueError) as exc:
                services.append(dict(t_s=time.monotonic()-began,error=str(exc)))
            probe+=10
    end=time.monotonic()
    valid=[r for r in frames if r[2] is not None]
    times=[int(began*1e9)]+[r[0] for r in valid]+[int(end*1e9)]
    gaps=[(b-a)/1e6 for a,b in zip(times,times[1:])]
    detail=Counter(ev.get("detail",ev.get("error")) for row in node.first_errors
                   for ev in row["events"])
    result=dict(git=subprocess.check_output(["git","rev-parse","HEAD"],text=True).strip(),
        hashes=identity[4],owner_unchanged=owner()==identity,elapsed_s=end-began,
        raw_reports=len(node.report_times),raw_complete=node.complete,raw_errors=dict(node.errors),
        first_error_types=dict(detail),sequence_errors=node.sequence_errors,worker_receiver_errors=dict(errors),
        seq_first_last=[frames[0][1],frames[-1][1]] if frames else [],
        reports=len(frames),valid=len(valid),max_valid_gap_ms=max(gaps),
        valid_fraction=len(valid)/len(frames) if frames else 0,
        pulse_ranges=[[min(v),max(v)] for v in zip(*(r[2] for r in valid))],
        last_valid=valid[-1][2] if valid else None,counts=dict(counts),service=services,
        timestamps_increase=bool(valid) and all(b[3]>a[3] for a,b in zip(valid,valid[1:])))
    with args.out.open("x") as f:
        print(json.dumps(result,indent=2,allow_nan=False),file=f)
    print({k:v for k,v in result.items() if k not in ("hashes","git")})
    node.destroy_node()
    rclpy.shutdown()


if __name__=="__main__":
    main()
