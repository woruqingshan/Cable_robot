"""Opt-in V15.1 pre-dispatch checks. No publishers or actuator dependencies."""
from concurrent.futures import ThreadPoolExecutor, wait
from copy import copy
import time

import numpy as np

from .settings import check


def configure(c):
    a, w = c["action"], c["workspace"]
    check(a["execution_horizon"] == 3 and a["gripper_mode"] == "hold",
          "strict H3 requires horizon 3 and hold")
    check(w["mode"] == "exploration" and w["chassis_margin_mm"] == 5,
          "strict H3 requires the V15 exploration profile with 5 mm chassis margin")
    c["experiment"].update(candidate_policy="stop", geometry_policy="stop")


def shoulder_variant(tr, p, q):
    """Narrow just the outbound side of J2 in a private solver, in radians."""
    alt = copy(tr)
    alt.ik = copy(tr.ik)
    limits = alt.ik.limits = tr.ik.limits.copy()
    start, end = tr.q(p)[1], tr.q(q)[1]
    side = int(end > start)
    mid = p.copy()
    mid[1] += int((int(q[1])-int(p[1])) / 2)
    limits[1, side] = tr.q(mid)[1]
    check(np.all(limits >= tr.ik.limits[:, :1]) and np.all(limits <= tr.ik.limits[:, 1:])
          and limits[1, 0] < limits[1, 1], "invalid shoulder bounds")
    return alt


def select_plan(tr, p, step, folder, build, review, save):
    """Keep the original pose request. Only a rejected, unsent path can branch."""
    q, plan = build(tr, folder/"ik.json")
    clearance = review(q)
    save(folder/"clearance.json", clearance)
    if clearance["clear"]:
        return q, plan
    witness = clearance["limiting_bound"]
    reason = f"chassis envelope {clearance}"
    if (witness["link"], witness["part"]) != ("link2", "back_shell_black_link") or p[1] == q[1]:
        raise ValueError(reason)
    try:
        alt = shoulder_variant(tr, p, q)
        target, other = build(alt, folder/"alternative_ik.json")
        delta = tr.fk(target)[:3, 3] - tr.fk(p)[:3, 3]
        check(delta @ step["mm"] > 0, "alternative has no forward progress along request")
        result = review(target)
        save(folder/"alternative_clearance.json", result)
        check(result["clear"], f"chassis envelope {result}")
    except ValueError as exc:
        raise ValueError(f"{reason} / alternative rejected: {exc}") from exc
    for key in ("ik", "clearance"):
        (folder/f"{key}.json").replace(folder/f"primary_{key}.json")
        (folder/f"alternative_{key}.json").replace(folder/f"{key}.json")
    other.update(ik_variant="bounded_j2", primary_pulse=q.tolist(),
                 primary_bound_mm=witness["bound_mm"])
    return target, other


def prepare(build, folder, rows, stream, anchor, guard, previous, tolerance, gap_ns, fresh_ns):
    """CPU work only in worker. ROS subscriptions and stop checks stay on main."""
    p = anchor(rows, time.monotonic_ns())
    with ThreadPoolExecutor(max_workers=1) as pool:
        for attempt in range(2):
            guard()
            dest = folder if not attempt else folder/"replan"
            if attempt:
                dest.mkdir()
            start = time.monotonic()
            future = pool.submit(build, p, dest)
            current = p
            # Leave time to poll ROS inside the existing 300 ms start window.
            initial_sequence = int(rows[-1][0])
            wait([future], timeout=fresh_ns/3e9)
            while not future.done() or time.monotonic_ns()-rows[-1][2] >= fresh_ns/2:
                guard()
                row = stream.next()
                check(0 < row[2]-rows[-1][2] <= gap_ns, "planning feedback gap")
                rows[:] = rows[1:] + [row]
                current = anchor(rows, time.monotonic_ns())
                check(max(abs(current-previous)) <= tolerance and max(abs(current-p)) <= tolerance,
                      "unexpected change during planning")
            q, plan = future.result()
            guard()
            if np.array_equal(current[:5], p[:5]):
                plan.update(planning_ms=(time.monotonic()-start)*1000, replans=attempt,
                            review_folder=dest.name, anchor_sequence=int(rows[-1][0]),
                            planning_first_sequence=initial_sequence, last_feedback=current.tolist())
                return p, q, plan
            # No dispatch occurred. Recompute everything once at the new pose.
            p = current
    raise ValueError("planning anchor changed twice")


def passed(s):
    n = s.get("total")
    return bool(s.get("strict_h3") and s.get("live") and s.get("phase") == "finished"
                and s.get("horizon") == 3 and n == 30
                and s.get("full_chunk") == s.get("decisions") == s.get("done") == n
                and s.get("completed_steps") == s.get("sent") == 3*n
                and not any(s.get(k) for k in ("partial_chunk", "rejected_chunk", "inference_only",
                    "geometry_stop", "operator_stop", "hardware_fault", "service_fault", "stale_start")))
