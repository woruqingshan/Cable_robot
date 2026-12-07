"""Bounded bus-servo transactions and passive feedback for the vendor Board.

This module never opens a port or sends an actuator command. Host receipt time
is not a servo acquisition timestamp; the wire protocol has no request nonce.
"""

from collections import deque
import queue
import struct
import threading
import time

SERVO_IDS = (1, 2, 3, 4, 5, 10)
POSITION_COMMAND = 0x05
BUS_SERVO_FUNCTION = 0x05


class VendorBusTransactions:
    def __init__(self, board, timeout_s=0.1, clock_ns=time.monotonic_ns):
        if not 0.01 <= timeout_s <= 0.5:
            raise ValueError('feedback timeout must be 0.01..0.5 seconds')
        self.board, self.timeout_s, self.clock_ns = board, timeout_s, clock_ns
        self.lock = board.servo_read_lock
        self.condition = threading.Condition()
        self.pending = None
        self.uncertain_keys = set()
        self.events = deque(maxlen=128)
        self.crc_errors = 0

    def receive(self, payload, frame):
        """Invoked only after the vendor parser validates the outer CRC."""
        now = self.clock_ns()
        payload, frame = bytes(payload), bytes(frame)
        with self.condition:
            pending = self.pending
            key = tuple(payload[:2]) if len(payload) >= 2 else None
            if pending is None:
                self.events.append(dict(error='UNSOLICITED_OR_LATE_REPLY', key=key,
                                        rx_frame_hex=frame.hex(), received_at_ns=now))
                if key in self.uncertain_keys:
                    self.uncertain_keys.remove(key)
                return
            if 'payload' in pending or 'error' in pending:
                pending['events'].append(dict(error='DUPLICATE_REPLY',
                                              rx_frame_hex=frame.hex(), received_at_ns=now))
                return
            expected = pending['key']
            if now >= pending['deadline_ns']:
                pending['events'].append(dict(error='LATE_REPLY', rx_frame_hex=frame.hex(),
                                              received_at_ns=now))
                self.uncertain_keys.add(expected)
                self.condition.notify_all()
                return
            if key != expected:
                pending['events'].append(dict(error='REPLY_KEY_MISMATCH', actual_key=key,
                                              rx_frame_hex=frame.hex(), received_at_ns=now))
                self.condition.notify_all()
                return
            if key in self.uncertain_keys:
                self.uncertain_keys.remove(key)
                pending['events'].append(dict(error='UNCERTAIN_REPLY_DISCARDED',
                                              rx_frame_hex=frame.hex(), received_at_ns=now))
                pending['error'] = 'UNCERTAIN_REPLY_DISCARDED'
                self.condition.notify_all()
                return
            pending['payload'] = payload
            pending['rx_frame_hex'] = frame.hex()
            pending['response_received_at_ns'] = now
            self.condition.notify_all()

    def receive_crc_error(self, frame):
        now = self.clock_ns()
        with self.condition:
            self.crc_errors += 1
            event = dict(error='OUTER_CRC_ERROR', rx_frame_hex=bytes(frame).hex(),
                         received_at_ns=now)
            if self.pending is not None:
                self.pending['events'].append(event)
            else:
                self.events.append(event)
            self.condition.notify_all()

    def query(self, servo_id, command):
        started = self.clock_ns()
        deadline = started + int(self.timeout_s * 1e9)
        result = dict(servo_id=servo_id, command=command, raw_pulse=None,
                      read_started_at_ns=started, response_received_at_ns=None,
                      raw_payload_hex=None, tx_frame_hex=None, rx_frame_hex=None,
                      error=None, events=[], clock_domain='host_monotonic',
                      device_sample_time_ns=None, source_type='unknown',
                      outer_frame_validated=False, inner_association_verified=False)
        if getattr(self.board, 'receiver_error', None):
            result['error'] = 'RECEIVER_UNAVAILABLE'
            return result
        if not self.lock.acquire(timeout=self.timeout_s):
            result['error'] = 'READ_LOCK_TIMEOUT'
            return result
        key = (servo_id, command)
        try:
            if self.clock_ns() >= deadline:
                result['error'] = 'READ_LOCK_TIMEOUT'
                return result
            with self.condition:
                self.pending = dict(key=key, deadline_ns=deadline, events=[])
            try:
                # Uses the one vendor Board and its frame writer.
                self.board.buf_write(BUS_SERVO_FUNCTION, [command, servo_id])
            except Exception as exc:
                result['error'] = 'SEND_FAILED'
                result['events'].append(dict(error='SEND_FAILED', detail=type(exc).__name__))
                return result
            with self.condition:
                pending = self.pending
                result['tx_frame_hex'] = getattr(self.board, '_last_feedback_tx_hex', None)
                while 'payload' not in pending and 'error' not in pending:
                    remaining = (deadline - self.clock_ns()) / 1e9
                    if remaining <= 0:
                        break
                    self.condition.wait(timeout=remaining)
                result['events'] = list(pending['events'])
                result['response_received_at_ns'] = pending.get('response_received_at_ns')
                result['raw_payload_hex'] = pending.get('payload', b'').hex() or None
                result['rx_frame_hex'] = pending.get('rx_frame_hex')
                result['error'] = pending.get('error')
                if result['error'] is None and 'payload' not in pending:
                    result['error'] = 'READ_TIMEOUT'
                    self.uncertain_keys.add(key)
                elif result['error'] is None:
                    payload = pending['payload']
                    if len(payload) < 3:
                        result['error'] = 'INVALID_REPLY_LENGTH'
                    elif payload[2] != 0:
                        result['error'] = 'DEVICE_ERROR'
                    elif command == POSITION_COMMAND:
                        if len(payload) != 5:
                            result['error'] = 'INVALID_REPLY_LENGTH'
                        else:
                            pulse = struct.unpack('<BBbh', payload)[3]
                            if not 0 <= pulse <= 1000:
                                result['error'] = 'PULSE_OUT_OF_RANGE'
                            else:
                                result['raw_pulse'] = pulse
                    if result['error'] is None:
                        result['outer_frame_validated'] = True
                if result['error']:
                    self.events.append(dict(error=result['error'], key=key,
                                            read_started_at_ns=started,
                                            rx_frame_hex=result['rx_frame_hex'],
                                            events=result['events']))
            return result
        finally:
            with self.condition:
                self.pending = None
            self.lock.release()


class ContinuousVendorFeedback:
    """One bounded read worker; ordinary read errors never stop later cycles."""
    def __init__(self, transactions, hz=10., clock_ns=time.monotonic_ns):
        if not 1. <= hz <= 20.:
            raise ValueError('feedback rate must be 1..20 Hz')
        self.transactions, self.hz, self.clock_ns = transactions, float(hz), clock_ns
        self.period_ns = int(1e9 / hz)
        self.stop_event = threading.Event()
        self.thread = None
        self.output = queue.Queue(maxsize=20)
        self.lock = threading.Lock()
        self.latest = None
        self.last_valid = {}
        # Monotonic host epoch avoids replay of small sequence numbers after a
        # driver process restart during a still-running passive subscriber.
        self.sequence = clock_ns()
        self.stats = dict(cycles=0, complete=0, invalid=0, dropped=0)
        self.worker_error = None

    def tick(self):
        started = self.clock_ns()
        rows = []
        for servo_id in SERVO_IDS:
            row = self.transactions.query(servo_id, POSITION_COMMAND)
            row['canonical_observation_eligible'] = False
            rows.append(row)
        complete = all(row['error'] is None for row in rows)
        if complete and rows[-1]['response_received_at_ns'] - started > 500_000_000:
            complete = False
        report = dict(sequence=self.sequence, channels=rows, complete=complete,
                      source_type='unknown', canonical_observation_eligible=False,
                      physical_calibrated=False, device_sample_span_ns=None,
                      host_transaction_span_ns=(rows[-1]['response_received_at_ns'] - started)
                      if complete else None, requested_hz=self.hz,
                      batch_elapsed_ns=self.clock_ns() - started)
        with self.lock:
            self.latest = report
            for row in rows:
                if row['error'] is None:
                    self.last_valid[row['servo_id']] = dict(raw_pulse=row['raw_pulse'],
                        response_received_at_ns=row['response_received_at_ns'], sequence=self.sequence)
            self.stats['cycles'] += 1
            self.stats['complete' if complete else 'invalid'] += 1
            self.sequence += 1
        try:
            self.output.put_nowait(report)
        except queue.Full:
            try:
                self.output.get_nowait()
            except queue.Empty:
                pass
            try:
                self.output.put_nowait(report)
            except queue.Full:
                pass
            self.stats['dropped'] += 1
        return report

    def snapshot(self):
        with self.lock:
            report = self.latest
            last_valid = dict(self.last_valid)
            stats = dict(self.stats)
        now = self.clock_ns()
        valid = bool(report and report['complete'] and
                     all(now >= r['response_received_at_ns'] and
                         now - r['read_started_at_ns'] <= 500_000_000
                         for r in report['channels']))
        return dict(valid=valid, report=report if valid else None,
                    error=None if valid else 'CURRENT_GROUP_INVALID_OR_STALE',
                    last_valid=last_valid, stats=stats)

    def start(self):
        if self.thread is not None:
            raise RuntimeError('ALREADY_STARTED')
        self.thread = threading.Thread(target=self._run, name='vendor_real_feedback', daemon=True)
        self.thread.start()

    def _run(self):
        next_tick = self.clock_ns()
        try:
            while not self.stop_event.is_set():
                self.tick()
                next_tick += self.period_ns
                now = self.clock_ns()
                if next_tick < now:
                    next_tick += ((now - next_tick) // self.period_ns + 1) * self.period_ns
                self.stop_event.wait(max(0., (next_tick - self.clock_ns()) / 1e9))
        except Exception as exc:
            self.worker_error = type(exc).__name__

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=2.)
