"""Bounded nearest-neighbor camera pairing; source stamps are never rewritten."""
from collections import Counter, deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TimedFrame:
    value: object
    source_ns: int
    clock_domain: str
    received_at: float


class FrameBuffer:
    def __init__(self, maxlen=8):
        if not 1 <= maxlen <= 64:
            raise ValueError("bounded camera history required")
        self.frames = deque(maxlen=maxlen)
        self.last_source_ns = None
        self.rejections = Counter()

    def offer(self, frame):
        if (type(frame.source_ns) is not int or frame.source_ns < 0
                or not math.isfinite(frame.received_at) or not frame.clock_domain):
            raise ValueError("invalid frame timestamp")
        if self.last_source_ns is not None and frame.source_ns <= self.last_source_ns:
            reason = ("duplicate" if frame.source_ns == self.last_source_ns else "backward")
            self.rejections[reason] += 1
            self.frames.clear()
            return False
        self.last_source_ns = frame.source_ns
        self.frames.append(frame)
        return True

    def nearest_receive(self, received_at, *, now, max_age_s=.5):
        fresh = [f for f in list(self.frames) if 0 <= now-f.received_at <= max_age_s]
        return min(fresh, key=lambda f: abs(f.received_at-received_at)) if fresh else None


def pair_environment(wrist, environment_frames, *, now, basis="source_verified",
                     source_verified=False, max_skew_s=.05, max_age_s=.5,
                     now_source_ns=None):
    """Return (frame or None, evidence); host pairing is diagnostic, never physical sync."""
    if basis not in ("source_verified", "host_receive_diagnostic"):
        raise ValueError("unknown pairing basis")
    if not 0 <= max_skew_s <= .5 or not 0 < max_age_s <= .5:
        raise ValueError("invalid configured pairing window or age")
    evidence = {"pairing_basis": basis, "camera_time_semantics_verified": source_verified,
                "physical_synchronization_verified": False, "max_camera_skew_s": max_skew_s,
                "wrist_source_stamp_ns": wrist.source_ns,
                "wrist_receive_monotonic_s": wrist.received_at}
    def omit(reason):
        return None, {**evidence, "status": "omitted", "reason": reason}
    if not 0 <= now-wrist.received_at <= max_age_s:
        return omit("wrist_stale")
    rows = list(environment_frames)
    if not rows:
        return omit("environment_missing")
    # Age filtering happens before nearest selection, so an expired closest sample
    # cannot conceal an available fresh candidate.
    fresh = [f for f in rows if 0 <= now-f.received_at <= max_age_s]
    if not fresh:
        return omit("environment_stale")
    frame = min(fresh, key=lambda f: abs((f.source_ns-wrist.source_ns)/1e9)
                if basis == "source_verified" else abs(f.received_at-wrist.received_at))
    source_skew = abs(frame.source_ns-wrist.source_ns)/1e9
    receive_skew = abs(frame.received_at-wrist.received_at)
    evidence.update(environment_source_stamp_ns=frame.source_ns,
                    environment_receive_monotonic_s=frame.received_at,
                    environment_image_receive_age_s=now-frame.received_at,
                    camera_source_stamp_difference_s=source_skew,
                    camera_receive_pair_difference_s=receive_skew)
    if basis == "source_verified":
        if frame.clock_domain != wrist.clock_domain:
            return omit("camera_clock_domain_mismatch")
        if not source_verified:
            return omit("camera_time_semantics_unverified")
        if now_source_ns is not None and (now_source_ns-frame.source_ns)/1e9 > max_age_s:
            return omit("environment_stale")
        skew = source_skew
    else:
        if source_verified:
            raise ValueError("diagnostic receive pairing cannot claim verified source clocks")
        skew = receive_skew
    evidence["camera_to_camera_skew_s"] = skew
    if skew > max_skew_s:
        return omit("camera_skew_exceeded")
    return frame, {**evidence, "status": "paired",
                   "pairing_confidence": "source_clock_verified" if source_verified else "host_receipt_only"}

def validate_host_pair_evidence(evidence, wrist, environment, *, max_skew_s=.05, max_age_s=.5):
    """Validate explicit diagnostic receipts without certifying device acquisition clocks."""
    if (evidence.get("pairing_basis") != "host_receive_diagnostic"
            or evidence.get("camera_time_semantics_verified") is not False
            or evidence.get("physical_synchronization_verified") is not False
            or evidence.get("status") != "paired"):
        raise ValueError("HOST_RECEIVE_DIAGNOSTIC_EVIDENCE_REQUIRED")
    def number(name):
        value = evidence.get(name)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError("INVALID_HOST_PAIR_NUMBER")
        return value
    wr = number("wrist_receive_monotonic_s")
    er = number("environment_receive_monotonic_s")
    skew = abs(wr-er)
    age = number("environment_image_receive_age_s")
    wrist_age = number("image_receive_age_s")
    if (wr < 0 or er < 0 or not 0 <= age <= max_age_s or not 0 <= wrist_age <= max_age_s
            or skew > max_skew_s
            or abs(number("camera_receive_pair_difference_s")-skew) > 1e-8
            or abs(number("camera_to_camera_skew_s")-skew) > 1e-8
            or abs((wrist_age-age)-(er-wr)) > 1e-6):
        raise ValueError("INVALID_HOST_PAIR_TIMING")
    provenance = evidence.get("camera_provenance", {})
    for role, image, received in (("wrist_rgb", wrist, wr), ("environment_rgb", environment, er)):
        row = provenance.get(role, {})
        if (row.get("source_stamp_ns") != image.stamp.nanoseconds
                or row.get("sha256") != image.sha256 or row.get("receive_monotonic_s") != received):
            raise ValueError("CAMERA_PROVENANCE_MISMATCH")
    identities = [provenance[k].get("device_identity", {}).get("physical_device_id")
                  for k in ("wrist_rgb", "environment_rgb")]
    if identities[0] and identities[0] == identities[1]:
        raise ValueError("CAMERA_PHYSICAL_IDENTITY_ALIAS")
    return skew
