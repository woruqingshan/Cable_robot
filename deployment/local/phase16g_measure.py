"""Post-process a single supervised pilot. No control or authorization path."""
import numpy as np

from deployment.local.feedback_estimator import Shadow
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import pose_error


def measurement(tr, vision, sent, end, row):
    """Host monotonic time only. Device RGB and depth stamps compare to each other."""
    lo, hi = sent-1_600_000_000, end+1_600_000_000
    data = [x for x in vision if x.get("t") is not None and lo <= x["t"] <= hi]
    pulses = [x for x in data if x["kind"] == "pulse"]
    frames = [x for x in data if x["kind"] == "frame"]
    require(not any(x["kind"] == "error" for x in data), "recorder error")
    require(sent < end and pulses and frames, "missing synchronized samples")
    start = row["start"]
    target = row["pulse"] + start[5:]
    shadow = Shadow()
    trace = []
    for x in pulses:
        raw = x["row"]
        t = raw[2]
        phase = "static" if t < sent or raw[1] > end else "motion"
        estimate = shadow.step(raw, x["t"], phase, start=start, target=target)
        require(not estimate["latched"], "shadow fault: " + str(estimate["reasons"]))
        def fraction(stamp):
            return float(np.clip((stamp-sent)/(row["duration_s"]*1e9), 0, 1))
        def reference(stamp):
            return (start + np.subtract(target, start)*fraction(stamp)).tolist()
        item = dict(t=t, shadow=estimate, pulse_linear_reference=reference(t),
                    raw_fk_mm=(tr.fk(raw[3:])[:3, 3]*1000).tolist())
        if estimate["estimated"] is not None:
            center = t-round(estimate["delay_ms"]*1e6)
            item.update(estimate_ns=center, aligned_reference=reference(center),
                        estimated_fk_mm=(tr.fk(estimate["estimated"])[:3, 3]*1000).tolist())
        trace.append(item)
    valid = [x for x in frames if (x.get("point") or {}).get("xyz")
             and x["point"]["inliers"] >= 9 and abs(x["stamp"]-x["depth_stamp"]) <= 50_000_000
             and np.isfinite(x["point"]["xyz"]).all()]
    require(len(valid) >= 8 and valid[0]["t"] <= sent and valid[-1]["t"] >= end,
            "missing optical coverage")
    gaps = np.diff([x["t"] for x in valid])
    require(min(gaps) > 0 and max(gaps) <= 200_000_000
            and np.all(np.diff([x["stamp"] for x in valid]) > 0), "optical gap or clock reversal")

    def endpoint(left, right):
        part = [x for x in trace if left <= x["shadow"]["row"][1] and x["t"] <= right]
        require(len(part) >= 11 and all(part[-1]["shadow"]["valid"])
                and right-part[-1]["t"] <= 200_000_000, "unsupported static endpoint")
        p = part[-1]["shadow"]["estimated"]
        a, b = part[-5]["shadow"]["row"][1], part[-1]["t"]
        xyz = np.array([x["point"]["xyz"] for x in valid if a <= x["t"] <= b])
        require(len(xyz) >= 4, "insufficient paired optical endpoint")
        return dict(interval_ns=[a,b], median_pulse=p, frames=len(xyz),
                    housing_camera_mm=np.median(xyz, axis=0).tolist(),
                    scatter_mm=np.ptp(xyz, axis=0).tolist(),
                    base_fk_mm=(tr.fk(p)[:3, 3]*1000).tolist())

    a = endpoint(lo, sent-20_000_000)
    b = endpoint(end+1, hi)
    visual = np.subtract(b["housing_camera_mm"], a["housing_camera_mm"])
    fk = np.subtract(b["base_fk_mm"], a["base_fk_mm"])
    cmd = tr.fk(target)[:3, 3]*1000 - a["base_fk_mm"]
    return dict(before=a, after=b, trace=trace, input_base_mm=[0, 0, 8],
                quantized_base_mm=cmd.tolist(), feedback_base_mm=fk.tolist(),
                visual_camera_mm=visual.tolist(), valid_frames=len(valid), frames=len(frames),
                max_valid_gap_ms=float(max(gaps)/1e6),
                housing_distance_mm=float(np.linalg.norm(visual)),
                nominal_tcp_distance_mm=float(np.linalg.norm(fk)),
                quantized_distance_mm=float(np.linalg.norm(cmd)),
                target_minus_actual=np.subtract(target[:5], b["median_pulse"][:5]).tolist(),
                median_error_m_rad=pose_error(np.array(row["goal"]), tr.fk(b["median_pulse"])),
                physical_tcp="PHYSICAL_TCP_UNMEASURED")
