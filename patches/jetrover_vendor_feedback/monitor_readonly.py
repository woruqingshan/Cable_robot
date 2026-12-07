"""Read-only ROS2 acceptance monitor; subscribes only and writes a summary."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import statistics
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Monitor(Node):
    def __init__(self):
        super().__init__('idc_vendor_feedback_readonly_monitor')
        self.report_times = []
        self.complete = 0
        self.invalid = 0
        self.errors = Counter()
        self.latencies_ms = []
        self.first_errors = []
        self.last_sequence = None
        self.sequence_errors = 0
        self.pulse_min = {}
        self.pulse_max = {}
        self.status_count = 0
        self.valid_status = 0
        self.latest_status = None
        self.create_subscription(String, '/idc_vla/real/raw_feedback', self.raw, 50)
        self.create_subscription(String, '/idc_vla/real/feedback/status', self.status, 10)

    def raw(self, message):
        now = time.monotonic_ns()
        report = json.loads(message.data)
        self.report_times.append(now)
        sequence = report.get('sequence')
        if self.last_sequence is not None and (not isinstance(sequence, int) or sequence <= self.last_sequence):
            self.sequence_errors += 1
        self.last_sequence = sequence
        self.complete += report.get('complete') is True
        self.invalid += report.get('complete') is not True
        for row in report.get('channels', []):
            servo_id = row.get('servo_id')
            error = row.get('error')
            if error:
                self.errors[f'{servo_id}:{error}'] += 1
                if len(self.first_errors) < 20:
                    self.first_errors.append(dict(sequence=sequence, servo_id=servo_id,
                        error=error, read_started_at_ns=row.get('read_started_at_ns'),
                        tx_frame_hex=row.get('tx_frame_hex'), rx_frame_hex=row.get('rx_frame_hex'),
                        events=row.get('events')))
                continue
            pulse = row['raw_pulse']
            self.pulse_min[servo_id] = min(pulse, self.pulse_min.get(servo_id, pulse))
            self.pulse_max[servo_id] = max(pulse, self.pulse_max.get(servo_id, pulse))
            self.latencies_ms.append((row['response_received_at_ns'] - row['read_started_at_ns']) / 1e6)

    def status(self, message):
        data = json.loads(message.data)
        self.status_count += 1
        self.valid_status += data.get('feedback', {}).get('valid') is True
        self.latest_status = data


def percentile(values, pct):
    if not values:
        return None
    ordered = sorted(values)
    return ordered[int((len(ordered) - 1) * pct)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--duration', type=float, default=600.)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.duration <= 3600:
        parser.error('duration must be 1..3600 seconds')
    rclpy.init()
    node = Monitor()
    started_ns = time.monotonic_ns()
    started_at = datetime.now(timezone.utc).isoformat()
    last_progress = started_ns
    try:
        while (time.monotonic_ns() - started_ns) / 1e9 < args.duration:
            rclpy.spin_once(node, timeout_sec=0.2)
            now = time.monotonic_ns()
            if now - last_progress >= 60_000_000_000:
                print(json.dumps(dict(elapsed_s=round((now-started_ns)/1e9, 1),
                    reports=len(node.report_times), complete=node.complete,
                    invalid=node.invalid, errors=dict(node.errors)), sort_keys=True), flush=True)
                last_progress = now
    finally:
        ended_ns = time.monotonic_ns()
        elapsed = (ended_ns - started_ns) / 1e9
        intervals_ms = [(b-a)/1e6 for a,b in zip(node.report_times,node.report_times[1:])]
        summary = dict(started_utc=started_at, ended_utc=datetime.now(timezone.utc).isoformat(),
            elapsed_s=elapsed, reports=len(node.report_times), complete=node.complete,
            invalid=node.invalid, complete_fraction=node.complete/max(1,len(node.report_times)),
            observed_hz=len(node.report_times)/elapsed, sequence_errors=node.sequence_errors,
            per_id_errors=dict(node.errors), first_errors=node.first_errors,
            status_count=node.status_count, valid_status=node.valid_status,
            pulse_min=node.pulse_min, pulse_max=node.pulse_max,
            read_latency_ms=dict(mean=statistics.mean(node.latencies_ms) if node.latencies_ms else None,
                p95=percentile(node.latencies_ms,.95), max=max(node.latencies_ms,default=None)),
            report_interval_ms=dict(p50=percentile(intervals_ms,.5),
                p95=percentile(intervals_ms,.95), max=max(intervals_ms,default=None)),
            latest_status=node.latest_status)
        args.output.parent.mkdir(parents=True,exist_ok=True)
        args.output.write_text(json.dumps(summary, indent=2, sort_keys=True)+'\n')
        print(json.dumps(dict(result=str(args.output), reports=summary['reports'],
            complete=summary['complete'], invalid=summary['invalid'],
            observed_hz=summary['observed_hz'])), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
