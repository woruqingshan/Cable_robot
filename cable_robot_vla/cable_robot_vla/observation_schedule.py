"""One bounded attempt window per original observation slot; no actuator dependencies."""
from collections import Counter
from dataclasses import dataclass, field


@dataclass
class ObservationSlot:
    index: int
    opened_at: float
    deadline: float
    checks: int = 0
    last_reason: str | None = None
    rejections: Counter = field(default_factory=Counter)


class ObservationSchedule:
    def __init__(self, started_at, *, period_s=.5, wait_s=0., startup_s=2.):
        if period_s != .5 or not 0 <= wait_s <= .12:
            raise ValueError("preserve 0.5 s slots and at most 120 ms wait")
        self.next_at = started_at+startup_s
        self.wait_s = wait_s
        self.pending = None
        self.slots = []
        self.last_feedback = None
        self.last_wrist = None

    def current(self, now, *, allow_new=True):
        if self.pending is not None:
            return self.pending
        if not allow_new or now < self.next_at:
            return None
        self.pending = ObservationSlot(len(self.slots), now, now+self.wait_s)
        self.next_at = now+.5
        return self.pending

    def reject(self, reason, now, *, retryable=False):
        slot = self.pending
        if slot is None:
            raise ValueError("no scheduled candidate")
        slot.checks += 1
        slot.rejections[reason] += 1
        slot.last_reason = reason
        if retryable and now < slot.deadline:
            return False
        self.slots.append(dict(index=slot.index, opened_at=slot.opened_at,
            finished_at=now, wait_s=now-slot.opened_at, accepted=False,
            reason=reason, checks=slot.checks, intermediate_rejections=dict(slot.rejections)))
        self.pending = None
        return True

    def accept(self, ready_at, finished_at, *, feedback_sequence, wrist_source_ns):
        slot = self.pending
        if slot is None:
            raise ValueError("no scheduled candidate")
        if ready_at < slot.opened_at or finished_at < ready_at or (self.wait_s and ready_at > slot.deadline):
            raise ValueError("invalid or expired observation acceptance")
        if self.last_feedback is not None and feedback_sequence <= self.last_feedback:
            raise ValueError("feedback sequence already consumed")
        if self.wait_s and self.last_wrist is not None and wrist_source_ns <= self.last_wrist:
            raise ValueError("wrist frame already consumed")
        self.last_feedback, self.last_wrist = feedback_sequence, wrist_source_ns
        self.slots.append(dict(index=slot.index, opened_at=slot.opened_at,
            ready_at=ready_at, finished_at=finished_at,
            wait_s=ready_at-slot.opened_at, build_s=finished_at-ready_at,
            accepted=True, feedback_sequence=feedback_sequence, wrist_source_ns=wrist_source_ns,
            checks=slot.checks+1, intermediate_rejections=dict(slot.rejections)))
        self.pending = None

    def status(self):
        return dict(wait_budget_s=self.wait_s, period_s=.5, slots=self.slots)

def current_feedback(latest, now, last_consumed=-1):
    """Choose the newest received report; current invalid status always blocks it."""
    if "feedback" not in latest:
        raise ValueError("WAITING_FOR_FEEDBACK")
    status = latest["feedback"]
    received = latest.get("feedback_received")
    if received is None or not 0 <= now-received <= .5:
        raise ValueError("STALE_FEEDBACK_RECEIVE_AGE")
    if status.get("feedback", {}).get("valid") is not True:
        raise ValueError("FEEDBACK_INVALID_NO_QUERY_OR_INFERENCE")
    if status.get("motion_permission"):
        raise ValueError("FEEDBACK_INVALID_OR_MOTION_ENABLED")
    if status.get("gate", {}).get("error") or status.get("worker_error") or status.get("receiver_error"):
        raise ValueError("FEEDBACK_CURRENT_FAULT")
    candidates = []
    embedded = status.get("feedback", {}).get("report")
    if embedded is not None:
        candidates.append((embedded, received))
    if latest.get("raw_report") is not None:
        candidates.append((latest["raw_report"], latest.get("raw_received")))
    if not candidates:
        raise ValueError("WAITING_FOR_RAW_FEEDBACK")
    if any(type(report.get("sequence")) is not int for report, _ in candidates):
        raise ValueError("INVALID_FEEDBACK_SEQUENCE")
    report, received = max(candidates, key=lambda row: row[0]["sequence"])
    if received is None or not 0 <= now-received <= .5:
        raise ValueError("STALE_RAW_FEEDBACK_RECEIVE_AGE")
    if report.get("complete") is not True:
        raise ValueError("RAW_FEEDBACK_INVALID")
    if report["sequence"] <= last_consumed:
        raise ValueError("RAW_SEQUENCE_REUSED")
    return report, received
