"""Audit completed Phase 1.1 logs offline. No ROS clients or publishers."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from deployment.local.phase1_adapter import ArmMap
from deployment.local.phase1_replay import recover
from deployment.local.phase1_supervised import CONFIG_FILE, digest, require
from deployment.local.phase1_trajectory import Trajectory, distances, pose_error
from workspace_analysis.robot.model import load_model
from workspace_analysis.retargeting.reference_ik import ReferencePoseIK
from workspace_analysis.retargeting.source_action import interpret_chunk


def write(path, value):
    path.write_text(json.dumps(value, allow_nan=False, indent=2)+"\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("dry", "live", "data", "history", "out"):
        parser.add_argument("--"+key, required=True, type=Path)
    args = parser.parse_args()
    plan = json.loads((args.dry/"plan.json").read_text())
    cases = json.loads((args.dry/"candidates.json").read_text())
    raw = (args.live/"events.jsonl").read_bytes()
    events = [json.loads(line) for line in raw.splitlines()]
    require(events[-1]["event"] == "complete", "not a completed run")
    require(next(r["plan_sha"] for r in events if r["event"] == "approved") == digest(plan),
            "wrong dry run")
    identity = plan["identity"]
    require(all(events[0][k] == v for k, v in identity.items()), "live identity mismatch")
    actions = {r["sequence"]:r["action"] for r in recover(args.history, args.data/"baseline.json")}
    require(digest(actions) == identity["actions"], "source mismatch")
    req = plan["request"]
    model = load_model("workspace_analysis/config/workspace.yaml")
    limits = (args.data/"limits.json").read_bytes()
    require(sha256(limits).hexdigest() == identity["limits"], "limits changed")
    tr = Trajectory(ArmMap(model, CONFIG_FILE, json.loads(limits)), ReferencePoseIK(model), req["rate"])
    args.out.mkdir(parents=True, exist_ok=True)
    summary = {k:v for k,v in identity.items() if k not in ("owner","boot")}
    summary.update(driver=identity["owner"][4], plan_sha=digest(plan), events_sha=sha256(raw).hexdigest(),
                   preview_initial=plan["initial"], request=req, stages={})
    trials = {}
    for key, case in cases.items():
        trials[key] = {k:v for k,v in case.items() if k != "steps"}
        trials[key]["native_10x7"] = actions[int(key)]["values"]
        trials[key]["quantized_preview"] = [s["pulse"] for s in case["steps"]]
    write(args.out/"candidates.json", trials)
    checks = [i for i,r in enumerate(events) if r["event"] == "validated"]
    require(len(checks) == events[-1]["commands"] == sum(map(len, plan["paths"].values())),
            "expected one command per step")
    samples = {r["sample"]["host_response_end_monotonic_ns"]:r["sample"]
               for r in events if r["event"] == "read"}
    require(all(s["valid"] and s["source_type"] == "vendor_sdk_get_state_service"
                and 0 < s["host_transaction_span_ns"] <= 500_000_000 for s in samples.values()),
            "invalid or stale measurement")
    summary.update(read_count=len(samples), max_transaction_ms=max(
        r["host_transaction_span_ns"] for r in samples.values())/1e6)
    steps, trace = [], []
    anchor = next(r["before_ns"] for r in events if r["event"] == "published")
    summary["first_publish_unix_ns"] = next(r["wall_ns"] for r in events if r["event"] == "published")
    prior = None
    for a,b in zip(checks, checks[1:]+[len(events)]):
        group = events[a:b]
        def event(kind):
            item, = [e for e in group if e["event"] == kind]
            return item
        v = group[0]
        stage, index, row = v["stage"], v["index"], v["plan"]
        template = plan["paths"][stage][index]
        before = event("published")["before_ns"]
        cmd = event("dispatch_intent")["command"]
        end = event("accepted_segment")
        start = np.array(row["start"])
        snap = samples[v["feedback_end_ns"]]
        require([snap["pulses"][str(j)] for j in (1,2,3,4,5,10)] == row["start"]
                and 0 <= before-v["feedback_end_ns"] <= 300_000_000, "wrong anchor")
        if stage == "T3":
            action = actions[req["sequence"]]
            require(template["native"] == action["values"][index], "native mismatch")
            goal = tr.vla_goal(start, interpret_chunk(action).deltas[index], prior)
            prior = goal[:3,:3]
        else:
            goal = tr.ik.tcp(np.array(template["witness_rad"]))
        np.testing.assert_allclose(goal, row["goal"], atol=1e-10, rtol=0)
        require(tr.solve(start, goal)["pulse"] == row["pulse"], "IK replay failed")
        require(cmd == {str(i+1):x for i,x in enumerate(row["pulse"]) if x != start[i]}, "wrong send")
        for kind in ("forwarded","echo"):
            require({str(j):p for j,p in event(kind)["positions"]} == cmd, "echo mismatch")
        cache = event("target_cache")
        require(all(cache["positions"][j] == x for j,x in cmd.items()), "target cache mismatch")
        measured = [r for r in group if r["event"] == "tracking"]
        target = np.array(row["pulse"])
        j = int(np.argmax(abs(target-start[:5])))
        first = None
        for r in measured:
            p = np.array(r["pulse"])
            t = r["received_ns"]
            if first is None and (p[j]-start[j])*np.sign(target[j]-start[j]) >= 2:
                first = (t-before)/1e6
            actual = tr.fk(p)
            trace.append(dict(stage=stage, step=index+1, t_ms=(t-anchor)/1e6,
                              read_ms=samples[t]["host_transaction_span_ns"]/1e6,
                              pulse=p.tolist(), rad=r["rad"], target_minus_actual_rad=r["error_rad"],
                              tcp_xyz_m=actual[:3,3].tolist(), tcp_R=actual[:3,:3].tolist(),
                              error_m_rad=pose_error(goal, actual)))
        require(measured[-1]["pulse"] == end["actual"], "settled sample mismatch")
        steps.append(dict(stage=stage, step=index+1, preview_pulse=template["pulse"],
                          source=template.get("native",template.get("witness_rad")),
                          measured_start=row["start"], start_rad=row["q0_rad"], fk0=row["fk0"],
                          goal=row["goal"], target_rad=row["target_rad"], target_pulse=row["pulse"],
                          command=cmd, duration_s=row["duration_s"], rounded_error=row["rounded_error"],
                          measured_pulse=end["actual"], measured_rad=end["measured_rad"],
                          target_minus_actual_pulse=measured[-1]["target_minus_actual"],
                          target_minus_actual_rad=measured[-1]["error_rad"], nominal_fk=end["measured_fk"],
                          state=end["state"], joint=end["joint_reached"], task=end["task_space_accepted"],
                          error_m_rad=end["measured_error_m_rad"], samples=len(measured),
                          start_read_ms=(v["feedback_end_ns"]-anchor)/1e6, publish_ms=(before-anchor)/1e6,
                          publish_duration_ms=(event("published")["sent_ns"]-before)/1e6,
                          echo_ms=(event("echo")["mono_ns"]-before)/1e6,
                          forwarded_ms=(event("forwarded")["mono_ns"]-before)/1e6,
                          cache_ms=(cache["mono_ns"]-before)/1e6, response_ms=first,
                          settled_ms=(measured[-1]["received_ns"]-anchor)/1e6))
    for stage in plan["paths"]:
        part = [s for s in steps if s["stage"] == stage]
        series = [part[0]["fk0"]] + [s["nominal_fk"] for s in part]
        stats = dict(completed=len(part), joint=sum(s["joint"] for s in part),
                     task=sum(s["task"] for s in part), tracking_frames=sum(s["samples"] for s in part),
                     elapsed_s=(part[-1]["settled_ms"]-part[0]["publish_ms"])/1000,
                     **distances(np.array(series)[:,:3,3]))
        for name in ("echo_ms", "forwarded_ms", "cache_ms", "response_ms", "publish_duration_ms"):
            values = [s[name] for s in part if s[name] is not None]
            stats[name+"_min_median_max"] = np.percentile(values,[0,50,100]).tolist() if values else None
        stats["max_error_m_rad"] = np.max([s["error_m_rad"] for s in part],axis=0).tolist()
        stats["mean_error_m_rad"] = np.mean([s["error_m_rad"] for s in part],axis=0).tolist()
        if stage == "T3":
            seq = req["sequence"]
            p0 = np.array(part[0]["measured_start"])
            ideal = tr.preview(p0, action=actions[seq])["offline_r2"]
            ideal["initial"] = p0.tolist()
            ideal["sequence"] = seq
            write(args.out/"r2_at_t3_start.json", ideal)
            stats["reanchored_transitions"] = sum(
                nxt["measured_start"][:5] != prev["target_pulse"]
                for prev,nxt in zip(part,part[1:]))
            if ideal["completed"] == len(part):
                stats["final_vs_ideal_goal_m_rad"] = pose_error(
                    np.array(ideal["targets"][-1]), np.array(part[-1]["nominal_fk"]))
        stats["first_non_joint_step"] = next((s["step"] for s in part if not s["joint"]), None)
        stats["first_non_task_step"] = next((s["step"] for s in part if not s["task"]), None)
        stats["first_aborted_step"] = None
        stats["actual_start_to_end_mm"] = ((np.array(series[-1])[:3,3]-
                                             np.array(series[0])[:3,3])*1000).tolist()

        summary["stages"][stage] = stats
    summary["elapsed_s"] = steps[-1]["settled_ms"]/1000
    write(args.out/"summary.json", summary)
    write(args.out/"steps.json", steps)
    with (args.out/"feedback.jsonl").open("w") as out:
        for sample in trace:
            print(json.dumps(sample,allow_nan=False,separators=(",",":")), file=out)
    print(summary["stages"])


if __name__ == "__main__":
    main()
