"""Uncalibrated experimental repetition on the existing SDK, never a trusted epoch."""
import copy
import math
import queue
import threading
import time
import struct
from .guarded_readback import ReadbackGate, ReadbackFault, PositionCapture, SERVO_IDS


class CompletedReplyError(ReadbackFault):
    completed_transaction = True


class ExperimentalReadbackGate(ReadbackGate):
    """Keep diagnostic polling alive while rejecting ambiguous individual samples."""
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.terminal_statuses = set()
        self.contract_reference = None
        self.last_rejection = None
        self.uncertain_ids = set()
        self.diagnostic_events = []

    def drain_diagnostic_events(self):
        with self.condition:
            events=self.diagnostic_events[:]
            self.diagnostic_events.clear()
            return events

    def fail(self, code):
        # A bad read is local to this transaction. Motion still needs a fresh
        # complete six-channel snapshot; no failed sample is promoted to one.
        with self.condition:
            if self.pending and code in ('READ_TIMEOUT', 'LATE_REPLY', 'DEVICE_ERROR',
                                         'SERVO_ID_MISMATCH', 'COMMAND_MISMATCH'):
                self.uncertain_ids.add(self.pending[0])
            self.transaction_error = ReadbackFault(code)
            self.condition.notify_all()

    def receive(self, data, *, crc_checked=False):
        with self.condition:
            now = self.clock_ns()
            if crc_checked and isinstance(data, (bytes, bytearray)) and len(data) == 5:
                actual_id, command, _, _ = struct.unpack('<BBbh', data)
                expected = self.pending[0] if self.pending else None
                if expected is None or actual_id != expected:
                    self.diagnostic_events.append(dict(event='UNMATCHED_REPLY', servo_id=actual_id,
                        expected_id=expected, payload_hex=bytes(data).hex(), received_monotonic_ns=now))
                    self.discarded += 1
                    if expected is not None:
                        self.uncertain_ids.add(expected)
                        self.transaction_error = ReadbackFault('SERVO_ID_MISMATCH')
                        self.condition.notify_all()
                    return
                if actual_id in self.uncertain_ids:
                    self.uncertain_ids.remove(actual_id)
                    self.diagnostic_events.append(dict(event='UNCERTAIN_REPLY_DISCARDED',
                        servo_id=actual_id, payload_hex=bytes(data).hex(), received_monotonic_ns=now))
                    self.discarded += 1
                    self.transaction_error = ReadbackFault('UNCERTAIN_REPLY_DISCARDED')
                    self.condition.notify_all()
                    return
            super().receive(data, crc_checked=crc_checked)

    def configure_terminal_statuses(self, statuses, contract_reference):
        if self.armed or any(type(x) is not int or x==0 or not -128<=x<=127 for x in statuses):
            raise ValueError('INVALID_TERMINAL_STATUS_POLICY')
        if statuses and not contract_reference:raise ValueError('TERMINAL_CONTRACT_REQUIRED')
        self.terminal_statuses=set(statuses);self.contract_reference=contract_reference

    def _reject_completed(self,code,data):
        i,cmd,status,pulse=struct.unpack('<BBbh',data)
        self.last_rejection=dict(servo_id=i,command=cmd,status=status,raw_pulse=pulse,
            payload_hex=bytes(data).hex(),received_monotonic_ns=self.clock_ns(),crc_checked=True,
            completed_outer_reply=True,terminal_contract=self.contract_reference,
            decision='INVALID_GROUP_CONTINUE')
        if code=='DEVICE_ERROR':self.uncertain_ids.add(i)
        self.transaction_error=CompletedReplyError(code);self.condition.notify_all()

    def arm_experiment(self, reference):
        with self.condition:
            if self.armed or self.fault or self.used:
                raise ReadbackFault('REARM_FORBIDDEN')
            if not isinstance(reference, str) or not reference.strip() or len(reference)>512:
                raise ReadbackFault('EXPERIMENT_REFERENCE_REQUIRED')
            self.evidence_reference = reference
            self.diagnostic_only = True
            self.diagnostic_ids = SERVO_IDS
            self.armed = True

    def arm(self, *args, **kwargs):
        raise ReadbackFault('EXPERIMENT_CANNOT_BECOME_TRUSTED')

    def _repeat_diagnostic_allowed(self):
        return self.armed and self.diagnostic_only and not self.fault

    def status(self):
        result = super().status()
        result.update(experimental_continuous_configured=self.armed,
            experimental_continuous_enabled=self.armed,
            continuous_readback_supported=True, trusted_continuous_feedback=False,
            inner_association_verified=False, uncertain_ids=sorted(self.uncertain_ids),
            diagnostic_events=list(self.diagnostic_events))
        return result


class ContinuousFeedbackCollector(PositionCapture):
    """Single sequential bus worker; fixed-rate schedule drops backlog, never bursts.

    Recording and ROS consumers receive nonblocking copies. Their failures do not
    recover/rearm the communication gate. No total query/runtime cap is imposed.
    """
    def __init__(self, board, *, hz=20., clock_ns=time.monotonic_ns):
        if type(hz) not in (int,float) or not math.isfinite(hz) or not 0<hz<=50:
            raise ValueError('INVALID_FEEDBACK_RATE')
        if not isinstance(board._bounded_bus_feedback, ExperimentalReadbackGate):
            raise ValueError('EXPERIMENT_GATE_REQUIRED')
        self.board, self.clock_ns = board, clock_ns
        self.on_cycle = None
        self.period_ns = int(1e9/hz)
        self.hz = hz
        self.stop_event = threading.Event()
        self.thread = None
        self.commands = queue.PriorityQueue(maxsize=16)
        self.output = queue.Queue(maxsize=1)
        self.lock = threading.Lock()
        self.latest = None
        self.sequence = 0
        self.next_tick = None
        self.on_record = None
        self.on_fault = None
        self.paused = False
        self.continue_on_error = True
        self.last_valid = {}
        self.consecutive_errors = 0
        self.stats = dict(cycles=0, skipped_periods=0, observer_drops=0,
            observer_errors=0, record_errors=0, command_errors=0)
        self._command_sequence = 0
        self.last_stop_result = None

    def submit(self, callback, *, stop=False):
        """Only the reviewed driver supplies callbacks; bus I/O never runs in ROS callbacks."""
        if stop:
            original=callback
            def callback():
                try:
                    result=original()
                    self.last_stop_result=dict(status='WRITE_COMPLETED_NOT_ACKNOWLEDGED',delivery_guaranteed=False)
                    return result
                except Exception as error:
                    self.last_stop_result=dict(status='FAILED_DELIVERY_NOT_GUARANTEED',error=str(error),delivery_guaranteed=False)
                    raise
        if stop and self.stop_event.is_set():
            lock=self.board._bounded_bus_feedback.lock
            if not lock.acquire(timeout=.1):raise ReadbackFault('STOP_LOCK_TIMEOUT')
            try:return callback()
            finally:lock.release()
        if self.stop_event.is_set() or (self.board._bounded_bus_feedback.fault and not stop):
            raise ReadbackFault('FEEDBACK_UNAVAILABLE')
        with self.lock:
            self._command_sequence += 1
            ticket = self._command_sequence
        self.commands.put_nowait((0 if stop else 1, ticket, callback))
        return ticket

    def _capture(self, servo_id):
        self._dispatch()
        return super()._capture(servo_id)

    def _dispatch(self):
        # Bound service time: at most one command at each transaction boundary.
        try:
            _, _, callback = self.commands.get_nowait()
        except queue.Empty:
            return
        try:
            with self.board._bounded_bus_feedback.lock:
                callback()
        except Exception:
            self.stats['command_errors'] += 1
            self.board._bounded_bus_feedback.fail('COMMAND_DISPATCH_FAILED')
        finally:
            self.commands.task_done()

    def snapshot(self):
        with self.lock:
            sample = copy.deepcopy(self.latest)
            last_valid = copy.deepcopy(self.last_valid)
        fault = self.board._bounded_bus_feedback.fault
        now = self.clock_ns()
        if (fault or not sample or not sample['complete']
                or now-sample['channels'][0]['read_started_at_ns']>500_000_000
                or now<sample['channels'][-1]['response_received_at_ns']):
            return dict(valid=False, error=fault or 'STALE_OR_MISSING_FEEDBACK',
                        last_fault_report=sample if fault else None,
                        last_valid=last_valid,
                        source_type='unknown', canonical_observation_eligible=False)
        return dict(valid=True, report=sample, source_type='unknown',
                    last_valid=last_valid, canonical_observation_eligible=False)

    def tick(self):
        now = self.clock_ns()
        if self.next_tick is None:
            self.next_tick = now
        if now < self.next_tick or self.stop_event.is_set():
            return None
        report = self._batch(SERVO_IDS, self.sequence)
        report['diagnostic_events'] = self.board._bounded_bus_feedback.drain_diagnostic_events()
        report.update(schedule_started_ns=now, scheduled_ns=self.next_tick,
            schedule_lateness_ns=max(0,now-self.next_tick), requested_hz=self.hz)
        self.sequence += 1
        self.stats['cycles'] += 1
        self.next_tick += self.period_ns
        finished = self.clock_ns()
        skipped = 0
        if finished > self.next_tick:
            skipped = (finished-self.next_tick+self.period_ns-1)//self.period_ns
            self.next_tick += skipped*self.period_ns
        self.stats['skipped_periods'] += skipped
        report['skipped_periods'] = skipped
        with self.lock:
            self.latest = copy.deepcopy(report)
            for row in report['channels']:
                if row['error'] is None and row.get('outer_frame_validated'):
                    self.last_valid[row['servo_id']] = dict(raw_pulse=row['raw_pulse'],
                        response_received_at_ns=row['response_received_at_ns'], sequence=report['sequence'])
        try:
            self.output.put_nowait(report)
        except queue.Full:
            try:self.output.get_nowait()
            except queue.Empty:pass
            self.output.put_nowait(report)
            self.stats['observer_drops'] += 1
        if self.on_record:
            try:
                self.on_record(copy.deepcopy(report))
            except Exception:
                self.stats['record_errors'] += 1
        self.consecutive_errors = self.consecutive_errors + 1 if not report['complete'] else 0
        if not report['complete'] or report['diagnostic_events'] or self.board._bounded_bus_feedback.fault:
            report['recovery_decision'] = 'NEXT_SCHEDULED_CYCLE'
            report['consecutive_errors'] = self.consecutive_errors
            if self.on_fault:
                try:self.on_fault(report)
                except Exception:self.stats['command_errors'] += 1
        return report

    def start(self):
        if self.thread is not None:
            raise RuntimeError('COLLECTOR_ALREADY_STARTED')
        self.thread = threading.Thread(target=self._run, name='feedback_bus', daemon=True)
        self.thread.start()

    def _run(self):
        try:
            while not self.stop_event.is_set():
                self.tick()
                delay = max(0, (self.next_tick-self.clock_ns())/1e9)
                self.stop_event.wait(delay)
        except Exception:
            self.board._bounded_bus_feedback.fail('COLLECTOR_WORKER_FAILED')
            self.stop_event.set()
            if self.on_fault:
                try:self.on_fault(None)
                except Exception:self.stats['command_errors'] += 1

    def stop(self):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=.5)
            if self.thread.is_alive():
                raise RuntimeError('COLLECTOR_STILL_RUNNING')
