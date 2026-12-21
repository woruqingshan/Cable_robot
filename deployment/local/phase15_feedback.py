"""Passive enhanced RRC stream. Never open the serial device or publish commands."""
import argparse
from collections import Counter
import json
from pathlib import Path
import struct
import time

import numpy as np

from deployment.local.phase13_feedback import current_reading
from deployment.local.phase15_stationary import diagnose_windows
from deployment.local.phase1_supervised import owner, require, stable, TOPIC, BUS
from deployment.local.vendor_servo_snapshot import IDS

RAW = "/idc_vla/real/raw_feedback"
STATE = "/idc_vla/real/feedback/pulse_state"
STATUS = "/idc_vla/real/feedback/status"


def pair(raw, state, now, previous=None):
    """Return sequence, first request, last response and six actual positions."""
    seq, end = previous if previous else (None, None)
    valid = current_reading(state, now, seq, end)
    require(valid is not None and raw["sequence"] == state["sequence"]
            and raw["complete"] is True and len(raw["channels"]) == len(IDS)
            and (seq is None or state["sequence"] == seq+1), "invalid or missing feedback")
    pulses, last = valid
    first = raw["channels"][0]["read_started_at_ns"]
    prev = end or 0
    for sid, row, p, ts in zip(IDS, raw["channels"], pulses,
                               state["host_response_received_at_ns"], strict=True):
        start = row["read_started_at_ns"]
        require(row["servo_id"] == sid and row["command"] == 5 and row["error"] is None
                and not row["events"] and row["outer_frame_validated"] is True
                and bytes.fromhex(row["raw_payload_hex"]) == struct.pack("<BBbh",sid,5,0,p)
                and row["raw_pulse"] == p and row["response_received_at_ns"] == ts
                and type(start) is int and prev < start <= ts, "raw/state mismatch")
        prev = ts
    require(0 <= now-first <= 500_000_000, "expired raw group")
    return [state["sequence"], first, last, *pulses]


def publishers_ready(node, *, bootstrap):
    """Wait for DDS discovery only before the first group. Never trust unknown IDs."""
    missing = False
    for topic in (RAW, STATE, STATUS):
        pubs = [(p.node_namespace, p.node_name) for p in node.get_publishers_info_by_topic(topic)]
        if bootstrap and (not pubs or pubs == [("_NODE_NAMESPACE_UNKNOWN_", "_NODE_NAME_UNKNOWN_")]):
            missing = True
            continue
        require(pubs == [("/", "ros_robot_controller")],
                f"unexpected feedback publisher {topic}: {pubs}")
    return not missing


class Stream:
    def __init__(self, node):
        from std_msgs.msg import String
        self.node = node
        self.raw, self.state = {}, {}
        self.last = None
        self.status_time = None
        self.subs = []
        for topic, target in ((RAW,self.raw),(STATE,self.state)):
            def receive(msg, buf=target):
                d = json.loads(msg.data)
                k = d["sequence"]
                require(k not in buf and (self.last is None or k > self.last[0])
                        and len(buf)<12, "duplicate or backlogged feedback")
                buf[k] = d
            self.subs.append(node.create_subscription(String,topic,receive,20))
        self.subs.append(node.create_subscription(String,STATUS,self.status,10))

    def status(self, msg):
        d = json.loads(msg.data)
        require(d["collector_state"]=="RUNNING" and not d["worker_error"]
                and not d["receiver_error"] and d["feedback"]["valid"] is True
                and not d["feedback"]["error"] and not d["motion_error"]
                and not d["gate"]["error"], "enhanced RRC status fault")
        self.status_time = time.monotonic_ns()

    def close(self):
        for sub in self.subs:
            self.node.destroy_subscription(sub)

    def next(self, timeout=.45):
        import rclpy
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            keys = self.raw.keys() & self.state.keys()
            if keys and self.status_time is not None:
                # During DDS discovery the status topic can arrive after raw/state.
                # Bootstrap with the most recent common pair only before any
                # sample is accepted. Never skip a sequence in an active stream.
                k = max(keys) if self.last is None and timeout == 5 else min(keys)
                now = time.monotonic_ns()
                require(0<=now-self.status_time<=500_000_000, "stale driver status")
                if not publishers_ready(self.node, bootstrap=self.last is None and timeout == 5):
                    # Never carry an unverified group through discovery.
                    self.raw.clear()
                    self.state.clear()
                    self.status_time = None
                    rclpy.spin_once(self.node, timeout_sec=.02)
                    continue
                if self.last is None:
                    # DDS discovery of the two subscriptions need not coincide.
                    for buf in (self.raw,self.state):
                        for old in [n for n in buf if n<k]:
                            del buf[old]
                raw = self.raw.pop(k)
                row = pair(raw,self.state.pop(k),now,self.last)
                self.last_raw = raw
                if getattr(self, "audit", None):
                    self.audit(row)
                self.last = row[0],row[2]
                return row
            rclpy.spin_once(self.node,timeout_sec=.02)
        raise TimeoutError("no complete enhanced group")

    def sample(self, previous, log):
        deadline = time.monotonic()+.45
        while time.monotonic()<deadline:
            seq, start, end, *p = self.next(deadline-time.monotonic())
            if start <= previous:
                log("before_boundary",sequence=seq,first_request=start,boundary=previous)
                continue
            log("read",sample=dict(source_type="enhanced_matched",sequence=seq,
                host_request_start_monotonic_ns=start,host_response_end_monotonic_ns=end,
                host_transaction_span_ns=end-start,pulses=dict(zip(map(str,IDS),p))))
            return np.array(p),end
        raise TimeoutError("no complete group after command")

    def collect(self, log):
        last = time.monotonic_ns()
        rows = []
        for _ in range(5):
            p,last = self.sample(last,log)
            rows.append(p)
        require(stable(rows) and np.abs(np.diff(rows,axis=0)).max()<=3, "unstable start")
        return rows[-1],last

def verify_enhanced(health, identity, now, bounds=None):
    require(identity[3].startswith("idc-vendor-feedback-full-")
            and health["owner"]==identity and health["unchanged"]
            and not health["error"] and health["boot"]==Path("/proc/sys/kernel/random/boot_id").read_text().strip()
            and len(health["windows"])==2 and 0<=now-health["end_ns"]<900e9,
            "wrong mode, owner or expired enhanced preflight")
    for window in health["windows"]:
        counts = window["counts"]
        rows = window["rows"]
        require(window["elapsed"]>=60 and len(rows)>=590 and counts.get("imu") and
                counts.get("battery") and not counts.get("command") and
                rows[-1][2]-rows[0][1]>=59e9, "incomplete static window")
    a = np.asarray([r for w in health["windows"] for r in w["rows"]])
    require(a.shape[1:]==(9,) and a.dtype.kind=="i" and np.all(np.diff(a[:,0])==1)
            and np.all(np.diff(a[:,1:3].ravel())>0) and np.max(np.diff(a[:,2]))<=500_000_000
            and np.max(a[:,2]-a[:,1])<=500_000_000
            and 0<=health["end_ns"]-a[-1,2]<=500_000_000
            and np.all((a[:,3:]>=0)&(a[:,3:]<=1000)), "invalid enhanced feedback")
    reports = diagnose_windows(health,bounds)
    errors = [f"{n}: {kind} {why}" for n, report in enumerate(reports)
              for kind,why in report["reasons"]]
    require(not errors, "; ".join(errors))
    return reports[-1]


def main():
    import rclpy
    from sensor_msgs.msg import Imu
    from std_msgs.msg import UInt16
    from servo_controller_msgs.msg import ServosPosition
    from ros_robot_controller_msgs.msg import ServosPosition as BusPosition

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--readonly", action="store_true")
    parser.add_argument("--static-optical", type=Path)
    args = parser.parse_args()
    identity = owner(readonly=args.readonly)
    require(identity[3].startswith("idc-"), "enhanced only")
    result = dict(owner=identity,boot=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
                  windows=[],error=None,unchanged=False)
    rclpy.init()
    node = rclpy.create_node("phase15_preflight")
    counts = Counter()

    def counter(key):
        def inc(_):
            counts[key] += 1
        return inc

    node.create_subscription(Imu,"/ros_robot_controller/imu_raw",counter("imu"),10)
    node.create_subscription(UInt16,"/ros_robot_controller/battery",counter("battery"),10)
    node.create_subscription(ServosPosition,TOPIC,counter("command"),10)
    node.create_subscription(BusPosition,BUS+"set_position",counter("command"),10)
    stream = Stream(node)
    with args.output.open("x") as f:
        try:
            stream.next(timeout=5)
            require(not counts["command"],"external command")
            for _ in range(2):
                counts.clear()
                rows = []
                start = time.monotonic()
                while time.monotonic()-start<60:
                    rows.append(stream.next())
                    require(not counts["command"],"external command")
                result["windows"].append(dict(rows=rows,counts=dict(counts),elapsed=time.monotonic()-start))
                print(len(rows),counts,np.abs(np.diff(np.asarray(rows)[:,3:],axis=0)).max(0),flush=True)
            result["end_ns"] = time.monotonic_ns()
            result["unchanged"] = owner(readonly=args.readonly)==identity
            if not args.readonly:
                if args.static_optical:
                    from deployment.local.phase15_stationary import stationary_optical_evidence
                    result["optical"] = stationary_optical_evidence(
                        [np.asarray(w["rows"]) for w in result["windows"]],args.static_optical)
                result["diagnostics"] = diagnose_windows(result)
                result["stationary"] = verify_enhanced(result,identity,time.monotonic_ns())
                print(result["stationary"], flush=True)
        except BaseException as exc:
            result["error"] = repr(exc)
            raise
        finally:
            json.dump(result,f,allow_nan=False)
            node.destroy_node()
            rclpy.shutdown()


if __name__=="__main__":
    main()
