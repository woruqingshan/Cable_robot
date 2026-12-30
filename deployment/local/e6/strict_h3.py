"""Opt-in V15.3 pre-dispatch checks. No publishers or actuator dependencies."""
from concurrent.futures import ThreadPoolExecutor, wait
from copy import copy
import json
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
    """Match fresh feedback to fully reviewed plans for this unsent step only.

    guard enforces the original observation deadline, STOP and exclusive ownership.
    No retries after dispatch. No unreviewed change to an arm joint is accepted.
    """
    start = time.monotonic()
    approved = {}
    first_seq = int(rows[-1][0])
    first = np.asarray(rows[-1][3:]).copy()
    p = first
    with (folder/"anchors.jsonl").open("x") as log:
        def record(event, row, **details):
            x = np.asarray(row[3:])
            entry = dict(event=event, seq=int(row[0]), end_ns=int(row[2]),
                         measured=x.tolist(), planned=p.tolist(), delta=(x-p).tolist(),
                         from_first=(x-first).tolist(), from_previous=(x-previous).tolist(),
                         age_ms=(time.monotonic_ns()-row[2])/1e6, **details)
            print(json.dumps(entry), file=log, flush=True)

        def measured():
            x = anchor(rows, time.monotonic_ns())
            check(all(max(abs(x-ref)) <= tolerance for ref in (previous, first, p)),
                  "unexpected change during planning")
            return x

        def refresh():
            guard()
            row = stream.next()
            last = rows[-1][2]
            rows[:] = rows[1:] + [row]
            record("sample", row)
            check(0 < row[2]-last <= gap_ns, "planning feedback gap")
            return measured()

        try:
            record("initial", rows[-1], window=np.asarray(rows).tolist())
            current = measured()
            with ThreadPoolExecutor(max_workers=1) as pool:
                while True:
                    guard()
                    # Repeated 503 -> 502 -> 503 readings need two reviews, not
                    # a third solve. Keep the latest measured gripper for hold.
                    key = tuple(current[:5])
                    if key in approved:
                        q, plan, dest = approved[key]
                        p = current
                        plan.update(start=current.tolist(), last_feedback=current.tolist(),
                                    planning_ms=(time.monotonic()-start)*1000,
                                    replans=len(approved)-1, review_folder=dest.name,
                                    anchor_sequence=int(rows[-1][0]),
                                    planning_first_sequence=first_seq)
                        record("selected", rows[-1], folder=dest.name, reviews=len(approved))
                        return current, q, plan

                    p = current.copy()
                    n = len(approved)
                    dest = folder if not n else folder/("replan" if n == 1 else f"replan{n}")
                    if n:
                        dest.mkdir()
                    record("review", rows[-1], folder=dest.name)
                    future = pool.submit(build, p, dest)
                    wait([future], timeout=fresh_ns/3e9)
                    while not future.done() or time.monotonic_ns()-rows[-1][2] >= fresh_ns/2:
                        current = refresh()
                    q, plan = future.result()
                    approved[key] = q, plan, dest
        except BaseException as exc:
            record("failed", rows[-1], reason=str(exc), reviews=len(approved))
            raise


def passed(s):
    n = s.get("total")
    return bool(s.get("strict_h3") and s.get("live") and s.get("phase") == "finished"
                and s.get("horizon") == 3 and type(n) is int and n > 0
                and s.get("full_chunk") == s.get("decisions") == s.get("done") == n
                and s.get("completed_steps") == s.get("sent") == 3*n
                and not any(s.get(k) for k in ("partial_chunk", "rejected_chunk", "inference_only",
                    "geometry_stop", "operator_stop", "hardware_fault", "service_fault", "stale_start", "expired_chunk")))
