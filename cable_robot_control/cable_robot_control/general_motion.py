"""Bounded manual position commands on the existing feedback driver's bus queue.

This module does not open a serial port, plan a trajectory, or close a position loop.
Its pulse bounds are software limits, not a physical collision certification.
"""
from collections import deque
from dataclasses import dataclass
import math
import secrets
import threading
import time
import uuid

IDS = (1, 2, 3, 4, 5, 10)
CONFIRMATION = 'I AUTHORIZE JETROVER MANUAL MOTION'


class MotionRejected(ValueError):
    pass


@dataclass(frozen=True)
class GeneralMotionLimits:
    pulse_bounds: dict
    max_delta: int
    max_total_delta: int
    max_speed: float
    min_duration_s: float
    max_duration_s: float
    target_tolerance: int
    stable_span: int
    stable_window_s: float
    settle_timeout_s: float
    max_session_s: float
    max_commands: int

    @classmethod
    def from_dict(cls, data):
        fields = set(cls.__dataclass_fields__)
        if not isinstance(data, dict) or set(data) != fields:
            raise MotionRejected('INVALID_LIMITS_FIELDS')
        bounds = data['pulse_bounds']
        if not isinstance(bounds, dict) or set(bounds) != {str(i) for i in IDS}:
            raise MotionRejected('SIX_SERVO_BOUNDS_REQUIRED')
        parsed = {}
        for key, pair in bounds.items():
            if (not isinstance(pair, list) or len(pair) != 2 or
                    any(type(v) is not int for v in pair) or not 0 <= pair[0] < pair[1] <= 1000):
                raise MotionRejected('INVALID_PULSE_BOUND')
            parsed[int(key)] = tuple(pair)
        for key in ('max_delta', 'max_total_delta', 'target_tolerance', 'stable_span', 'max_commands'):
            if type(data[key]) is not int or data[key] <= 0:
                raise MotionRejected('INVALID_LIMIT:' + key)
        for key in ('max_speed', 'min_duration_s', 'max_duration_s', 'stable_window_s',
                    'settle_timeout_s', 'max_session_s'):
            value = data[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise MotionRejected('INVALID_LIMIT:' + key)
        if (data['max_delta'] > 100 or data['max_total_delta'] > 200 or
                data['max_speed'] > 200 or not .1 <= data['min_duration_s'] < data['max_duration_s'] <= 8 or
                data['max_session_s'] > 600 or data['max_commands'] > 100 or
                not .5 <= data['stable_window_s'] <= 2 or
                not data['stable_window_s'] <= data['settle_timeout_s'] <= 5 or
                data['target_tolerance'] > 10 or data['stable_span'] > 5):
            raise MotionRejected('LIMITS_EXCEED_EXPERIMENT_CEILING')
        return cls(parsed, *(data[key] for key in cls.__dataclass_fields__ if key != 'pulse_bounds'))


class GeneralMotionController:
    """One active command; command acceptance, bus write and stability are distinct."""
    def __init__(self, *, collector, board, limits, evidence, clock_ns=time.monotonic_ns):
        self.collector, self.board = collector, board
        self.limits, self.evidence, self.clock_ns = limits, evidence, clock_ns
        self.writer = board._maintenance_writer
        self.lock = threading.RLock()
        self.token = None
        self.reference = None
        self.expires_ns = 0
        self.remaining = 0
        self.current = None
        self.last = None
        self.last_report = None
        self.samples = deque(maxlen=100)
        self.fault = None
        self.stop_pending = False

    def _feedback(self):
        snap = self.collector.snapshot()
        if not snap.get('valid') or self.board._bounded_bus_feedback.fault:
            raise MotionRejected('FRESH_SIX_CHANNEL_FEEDBACK_REQUIRED')
        rows = snap['report'].get('channels', [])
        if [row.get('servo_id') for row in rows] != list(IDS) or any(
                type(row.get('raw_pulse')) is not int or row.get('error') or
                not row.get('outer_frame_validated') for row in rows):
            raise MotionRejected('INVALID_SIX_CHANNEL_FEEDBACK')
        actual = {row['servo_id']: row['raw_pulse'] for row in rows}
        if any(not self.limits.pulse_bounds[i][0] <= actual[i] <= self.limits.pulse_bounds[i][1]
               for i in IDS):
            raise MotionRejected('CURRENT_PULSE_OUTSIDE_REVIEWED_BOUNDS')
        return actual, snap['report']

    def _authorized(self, token):
        if (not isinstance(token, str) or not self.token or
                not secrets.compare_digest(token, self.token) or
                self.clock_ns() >= self.expires_ns or self.remaining <= 0 or self.fault):
            raise MotionRejected('MOTION_AUTHORIZATION_REQUIRED')

    def authorize(self, reference, confirmation, ttl_s):
        with self.lock:
            if confirmation != CONFIRMATION or not isinstance(reference, str) or not reference.strip() or len(reference) > 160:
                raise MotionRejected('EXPLICIT_OPERATOR_AUTHORIZATION_REQUIRED')
            if type(ttl_s) not in (int, float) or not math.isfinite(ttl_s) or not 0 < ttl_s <= self.limits.max_session_s:
                raise MotionRejected('INVALID_AUTHORIZATION_TTL')
            if self.token or self.fault or self.current and self.current['state'] in ('ACCEPTED', 'SENT', 'STOP_QUEUED'):
                raise MotionRejected('SESSION_ALREADY_ACTIVE_OR_FAULTED')
            if self.writer.policy is not None or self.writer.general_policy.active:
                raise MotionRejected('REVIEWED_MOTION_MODE_ACTIVE')
            self._feedback()
            expiry = self.clock_ns() + int(ttl_s * 1e9)
            self.evidence(dict(event='AUTHORIZED', reference=reference, expires_monotonic_ns=expiry))
            self.token = secrets.token_hex(32)
            self.reference = reference
            self.expires_ns = expiry
            self.remaining = self.limits.max_commands
            self.writer.general_policy.enabled = True
            return dict(token=self.token, expires_monotonic_ns=self.expires_ns, remaining=self.remaining)

    def move(self, token, targets, duration_s):
        with self.lock:
            self._authorized(token)
            if self.current and self.current['state'] in ('ACCEPTED', 'SENT', 'STOP_QUEUED'):
                raise MotionRejected('MOTION_ALREADY_IN_PROGRESS')
            if not isinstance(targets, dict) or not targets:
                raise MotionRejected('TARGET_PULSES_REQUIRED')
            parsed = {}
            for key, value in targets.items():
                if str(key) not in {str(i) for i in IDS} or type(value) is not int:
                    raise MotionRejected('INVALID_SERVO_TARGET')
                servo_id = int(key)
                if servo_id in parsed:
                    raise MotionRejected('DUPLICATE_SERVO_ID')
                parsed[servo_id] = value
            if (type(duration_s) not in (int, float) or not math.isfinite(duration_s) or
                    not self.limits.min_duration_s <= duration_s <= self.limits.max_duration_s):
                raise MotionRejected('INVALID_DURATION')
            actual, report = self._feedback()
            total = 0
            for servo_id, target in parsed.items():
                low, high = self.limits.pulse_bounds[servo_id]
                delta = abs(target - actual[servo_id])
                if not low <= target <= high or delta > self.limits.max_delta or delta / duration_s > self.limits.max_speed:
                    raise MotionRejected('POSITION_LIMIT_OR_SPEED_EXCEEDED')
                total += delta
            if total == 0 or total > self.limits.max_total_delta:
                raise MotionRejected('ZERO_OR_EXCESSIVE_TOTAL_DELTA')
            command = dict(command_id=uuid.uuid4().hex, state='ACCEPTED', targets=parsed,
                           start_pulses=actual, duration_s=float(duration_s),
                           accepted_monotonic_ns=self.clock_ns(), sent_monotonic_ns=None,
                           settled_monotonic_ns=None, failure=None,
                           feedback_sequence=report.get('sequence'))
            self.evidence(dict(event='ACCEPTED', **command))
            self.current = command
            self.samples.clear()
            try:
                self.collector.submit(lambda: self._execute(command))
            except Exception as exc:
                command.update(state='REJECTED', failure='QUEUE_FAILED:' + type(exc).__name__)
                self._latch('QUEUE_FAILED', stop=False)
                raise MotionRejected('QUEUE_FAILED') from exc
            self.remaining -= 1
            return self._public_command(command)

    def _execute(self, command):
        with self.lock:
            if self.current is not command or command['state'] != 'ACCEPTED':
                return
            try:
                if not self.token or self.clock_ns() >= self.expires_ns:
                    raise MotionRejected('AUTHORIZATION_EXPIRED_BEFORE_SEND')
                actual, _ = self._feedback()
                if any(abs(actual[i] - command['start_pulses'][i]) > 3 for i in IDS):
                    raise MotionRejected('START_POSE_CHANGED_BEFORE_SEND')
                self.writer.general_policy.expect(command['targets'], command['duration_s'])
                self.board.bus_servo_set_position(command['duration_s'], sorted(command['targets'].items()))
                command.update(state='SENT', sent_monotonic_ns=self.clock_ns(),
                               tx_frame_hex=self.writer.last_motion_frame)
                self.evidence(dict(event='SENT', **command))
            except Exception as exc:
                self.writer.general_policy.pending = None
                command.update(state='FAILED', failure='SEND_FAILED:' + str(exc))
                self._latch(command['failure'], stop=True)
                raise

    def on_feedback(self, report):
        with self.lock:
            command = self.current
            if not command or command['state'] != 'SENT':
                self.last_report = report if report and report.get('complete') else None
                return
            if not report or not report.get('complete'):
                self._latch('FEEDBACK_INTERRUPTED', stop=True)
                return
            rows = report['channels']
            if [r.get('servo_id') for r in rows] != list(IDS):
                self._latch('FEEDBACK_CHANNEL_MISMATCH', stop=True)
                return
            now = max(r['response_received_at_ns'] for r in rows)
            pulses = {r['servo_id']: r['raw_pulse'] for r in rows}
            if self.last_report and self.last_report.get('complete'):
                before = {r['servo_id']: r for r in self.last_report['channels']}
                for row in rows:
                    old = before[row['servo_id']]
                    dt = (row['response_received_at_ns'] - old['response_received_at_ns']) / 1e9
                    delta = abs(row['raw_pulse'] - old['raw_pulse'])
                    if dt <= 0 or delta > max(20, 200 * dt):
                        self._latch('ABNORMAL_FEEDBACK_JUMP', stop=True)
                        return
                    if row['servo_id'] not in command['targets'] and delta > 10:
                        self._latch('UNCOMMANDED_ACTUATOR_CHANGED', stop=True)
                        return
            self.last_report = report
            if self.clock_ns() >= self.expires_ns:
                self._latch('AUTHORIZATION_EXPIRED_DURING_MOTION', stop=True)
                return
            sent_ns = command['sent_monotonic_ns']
            if now > sent_ns + int(command['duration_s'] * 1e9):
                self.samples.append((now, pulses))
                while self.samples and now - self.samples[0][0] > int(self.limits.stable_window_s * 1e9):
                    self.samples.popleft()
                if (len(self.samples) >= 10 and
                        now - self.samples[0][0] >= int(.8 * self.limits.stable_window_s * 1e9)):
                    stable = all(max(sample[1][i] for sample in self.samples) -
                                 min(sample[1][i] for sample in self.samples) <= self.limits.stable_span
                                 for i in IDS)
                    arrived = all(abs(pulses[i] - target) <= self.limits.target_tolerance
                                  for i, target in command['targets'].items())
                    if stable and arrived:
                        try:self.evidence(dict(event='STABLE', command_id=command['command_id'],
                                               actual_pulses=pulses, settled_monotonic_ns=now))
                        except Exception:
                            self._latch('MOTION_EVIDENCE_WRITE_FAILED', stop=True)
                            return
                        command.update(state='STABLE', settled_monotonic_ns=now,
                                       actual_pulses=pulses,
                                       target_error={i: pulses[i]-v for i, v in command['targets'].items()})
                        self.writer.general_policy.active = False
                        self.writer.motion_active = False
                        self.last = command
                        return
            if now >= sent_ns + int((command['duration_s'] + self.limits.settle_timeout_s) * 1e9):
                self._latch('SETTLE_TIMEOUT', stop=True)

    def poll(self):
        with self.lock:
            if self.current and self.current['state'] == 'ACCEPTED':
                if (not self.collector.snapshot().get('valid') or
                        self.clock_ns() >= self.expires_ns or
                        self.clock_ns() - self.current['accepted_monotonic_ns'] > 500_000_000):
                    self._latch('DISPATCH_TIMEOUT_OR_FEEDBACK_LOST', stop=False)
            elif self.current and self.current['state'] == 'SENT':
                if not self.collector.snapshot().get('valid'):
                    self._latch('FEEDBACK_STALE_DURING_MOTION', stop=True)
                elif self.clock_ns() >= self.expires_ns:
                    self._latch('AUTHORIZATION_EXPIRED_DURING_MOTION', stop=True)
                elif self.clock_ns() >= self.current['sent_monotonic_ns'] + int(
                        (self.current['duration_s'] + self.limits.settle_timeout_s) * 1e9):
                    self._latch('SETTLE_TIMEOUT', stop=True)
            elif self.token and (self.clock_ns() >= self.expires_ns or self.remaining <= 0):
                self._revoke('AUTHORIZATION_EXPIRED')

    def _revoke(self, reason):
        self.token = None
        self.reference = None
        self.expires_ns = 0
        self.writer.general_policy.enabled = False
        try:self.evidence(dict(event='REVOKED', reason=reason, monotonic_ns=self.clock_ns()))
        except Exception:print('GENERAL_MOTION_REVOKE_EVIDENCE_WRITE_FAILED', flush=True)

    def revoke(self, token):
        with self.lock:
            if (not isinstance(token,str) or not self.token or
                    not secrets.compare_digest(token,self.token)):
                raise MotionRejected('MOTION_AUTHORIZATION_REQUIRED')
            self._revoke('OPERATOR_REVOKED')
            if self.current and self.current['state'] in ('ACCEPTED', 'SENT'):
                self._queue_stop('OPERATOR_REVOKED')
            return self.status()

    def stop(self):
        """Local same-UID emergency stop needs no motion token."""
        with self.lock:
            self._revoke('STOP_REQUESTED')
            self._queue_stop('STOP_REQUESTED')
            return self.status()

    def _queue_stop(self, reason):
        command = self.current
        if command and command['state'] == 'ACCEPTED':
            command.update(state='CANCELLED', failure=reason)
            self.writer.general_policy.pending = None
            return
        if self.stop_pending or not self.writer.general_policy.active:
            return
        self.stop_pending = True
        if command:
            command.update(state='STOP_QUEUED', failure=reason)
        def execute():
            try:
                self.board.bus_servo_stop(list(IDS))
                with self.lock:
                    self.stop_pending = False
                    if command:command.update(state='STOP_SENT', stop_monotonic_ns=self.clock_ns())
                    try:self.evidence(dict(event='STOP_SENT', reason=reason,
                                           command_id=command['command_id'] if command else None,
                                           tx_frame_hex=self.writer.last_motion_frame))
                    except Exception:
                        self.fault = 'STOP_EVIDENCE_WRITE_FAILED_OPERATOR_REVIEW_REQUIRED'
                        print(self.fault,flush=True)
            except Exception as exc:
                with self.lock:
                    self.stop_pending = False
                    self.fault = 'STOP_NOT_CONFIRMED_OPERATOR_REQUIRED:' + str(exc)
                    if command:command.update(state='STOP_FAILED', failure=self.fault)
                    try:self.evidence(dict(event='STOP_FAILED', reason=self.fault))
                    except Exception:print(self.fault,flush=True)
                raise
        try:
            self.collector.submit(execute, stop=True)
        except Exception as exc:
            self.stop_pending = False
            self.fault = 'STOP_NOT_CONFIRMED_OPERATOR_REQUIRED:' + str(exc)
            if command:command.update(state='STOP_FAILED', failure=self.fault)
            try:self.evidence(dict(event='STOP_FAILED', reason=self.fault))
            except Exception:print(self.fault,flush=True)

    def _latch(self, reason, *, stop):
        if self.fault is not None:
            if stop:self._queue_stop(reason)
            return
        self.fault = reason
        if self.current and self.current['state'] in ('ACCEPTED', 'SENT'):
            self.current.update(state='FAILED', failure=reason)
        try:self.evidence(dict(event='FAULT', reason=reason,
                               command_id=self.current['command_id'] if self.current else None))
        except Exception:print('GENERAL_MOTION_FAULT_EVIDENCE_WRITE_FAILED',flush=True)
        try:self._revoke(reason)
        finally:
            if stop:self._queue_stop(reason)

    def fail(self, reason):
        with self.lock:
            self._latch(reason, stop=self.writer.general_policy.active)

    @staticmethod
    def _public_command(command):
        if command is None:return None
        return {k: v for k, v in command.items() if k != 'tx_frame_hex'}

    def status(self, command_id=None):
        with self.lock:
            command = self.current if command_id is None or self.current and self.current['command_id'] == command_id else None
            if command_id is not None and command is None:
                raise MotionRejected('UNKNOWN_COMMAND_ID')
            snap = self.collector.snapshot()
            pulses = None
            if snap.get('valid'):
                pulses = {r['servo_id']: r['raw_pulse'] for r in snap['report']['channels']}
            return dict(authorized=bool(self.token and self.clock_ns() < self.expires_ns and self.remaining > 0),
                        expires_monotonic_ns=self.expires_ns if self.token else None,
                        remaining=self.remaining, fault=self.fault or self.board._bounded_bus_feedback.fault,
                        feedback_valid=bool(snap.get('valid')), actual_pulses=pulses,
                        feedback_sequence=snap.get('report', {}).get('sequence'),
                        command=self._public_command(command))
