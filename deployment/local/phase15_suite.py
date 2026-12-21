"""Finite Phase 1.5 schedules. No ROS publishers. Execution stays in phase1_batch."""
import argparse
import json
from hashlib import sha256
from pathlib import Path

import numpy as np
from deployment.local.phase16g4_supervision import POLICY
from scipy.spatial.transform import Rotation

from deployment.local.analyze_phase15 import trials
from deployment.local.phase14_taskspace import margins, plan_case, request
from deployment.local.phase1_supervised import require, digest
from deployment.local.phase1_trajectory import review_path, pose_error, strict

Y = (0, 1, 0)
RELAXED = "position_only"
DIRECTIONS = ("+X", "-X", "+Y", "-Y", "+Z", "-Z", "+X+Y", "+X+Z", "+Y+Z", "+X+Y+Z")
ROTATIONS = ("toolZ/10", "toolZ/-10", "Y/10", "X/5", "X/-5")


def catalog():
    definitions = dict(trials())
    cases = {}
    for k, mm, n in (("P2", 10, 1), ("P3", 20, 1), ("S2", 20, 4),
                     ("S3", 20, 2), ("S1", 20, 10)):
        cases[k] = dict(request("A", Y, mm, mode=RELAXED, steps=n),
                        total_s=mm*.4, sampling="shared20")
    for mode in (RELAXED, "full_pose"):
        for d in DIRECTIONS:
            key = f"A/{mode}/{d}"
            cases[key] = dict(definitions[key], total_s=8, sampling="resolve", steps=4)
    for key, spec in definitions.items():
        if key.startswith("C/"):
            for n in (2, 4):
                cases[f"{key}/{n}"] = dict(spec, steps=n, total_s=8, sampling="resolve")
    for j, angle in enumerate((-10, 0, 5, 10, None), 1):
        spec = request("A", Y, 20, mode=RELAXED) if angle is None else definitions[f"D/{angle}"]
        for n in (4, 2, 10):
            cases[f"D{j}/{n}"] = dict(spec, steps=n, total_s=8, sampling="resolve")
    return cases


def proposal():
    return (["P2", "P3", "S2", "S3", "S1"] +
            [f"A/{RELAXED}/{d}" for d in DIRECTIONS] +
            [f"C/{d}/{n}" for d in ROTATIONS for n in ((2, 4) if d.startswith("tool") else (4,))] +
            [f"D{j}/{n}" for j in (4, 5) for n in (4, 2, 10)])


def paired(a, b, tr):
    return bool(max(abs(a-b)) <= 4 and strict(pose_error(tr.fk(a), tr.fk(b))))


def recovery(tr, current, anchor, region, seconds):
    """Fresh IK to this review's measured FK only. Never command a stored start."""
    goal = tr.fk(anchor)
    row = tr.solve(current, goal)
    target = np.array(row["pulse"])
    require(max(abs(target-anchor[:5])) <= 4, "return IK outside start neighbourhood")
    require(row["duration_s"] <= seconds, "return speed")
    review_path(tr, current, target, region)
    row.update(duration_s=seconds, margins=margins(tr, target))
    return dict(rows=[row], initial=current.tolist(), fk0=tr.fk(current).tolist(),
                desired=goal.tolist(), constraint="FULL_POSE", source="RECOVERY_FK",
                spec=dict(mode="full_pose", recovery=True, seconds=seconds),
                OFFLINE_IK_PASS=True, xyz_mm=extent(tr, current, [row]))


def extent(tr, p, rows):
    points = []
    for row in rows:
        v = np.array(row["pulse"])
        n = int(max(abs(v-p[:5])))
        points.extend(tr.fk(q)[:3, 3]*1000 for q in
                      np.rint(np.linspace(p[:5], v, n+1)).astype(int))
        p = v
    return np.stack([np.min(points, 0), np.max(points, 0)], axis=1).tolist()


def check_review(tr, path, old):
    require(len(path) == len(old) > 0, "reviewed length")
    for a, b in zip(path, old):
        require(a["duration_s"] == b["duration_s"] and
                max(abs(np.subtract(a["pulse"], b["pulse"]))) <= 4 and
                strict(pose_error(np.array(a["rounded_fk"]), np.array(b["rounded_fk"]))),
                "outside reviewed trajectory")


def plan_pair(tr, start, spec, region):
    c = plan_case(tr, start, spec, region)
    require(c["OFFLINE_IK_PASS"], str(c["rejection"]["error"]) if c["rejection"] else "IK")
    end = np.array(c["rows"][-1]["pulse"] + [int(start[5])])
    require(max(abs(end-start)) >= 3, "no distinguishable command")
    ret = recovery(tr, end, start, region, spec["total_s"])
    return c, ret

def pilot_cases():
    """Independent single stroke. Never prepend to the E series."""
    return {"G_pilot": dict(request("A", (0, 0, 1), 8, steps=1),
                            total_s=6, sampling="resolve")}


def visual_cases():
    """Fixed Phase 1.6-E, single stroke per review, no automatic recovery."""
    return {name:dict(request("D" if deg else "A", d, mm, deg=deg),
                      steps=1,total_s=6,sampling="resolve")
            for name,d,mm,deg in [
                ("E1",(0,0,1),10,0),
                ("E2",(1,0,0),20,0),
                ("E3",(1,0,0),40,0),
                ("E4a",(-1,0,0),20,0),
                ("E4b",(0,0,1),10,0),
                ("E5",(0,1,0),20,7)]}


def continuous_cases():
    """One supervised position command per task-space stroke. No recovery."""
    cases = {}
    for name, d, mm in (
        ("X+", (1,0,0), 18), ("Y-", (0,-1,0), 20),
        ("X-", (-1,0,0), 18), ("Y+", (0,1,0), 15),
        ("Z+", (0,0,1), 20), ("XY", (1,-1,0), 18),
        ("XYZ", (1,-1,1), 15)):
        cases[name] = request("A", d, mm, mode=RELAXED)
    cases["roll+"] = request("C", frame="tool", deg=10)
    cases["roll-"] = request("C", frame="tool", deg=-10)
    cases["baseX"] = request("C", axis=(1,0,0), deg=5)
    cases["coupled"] = request("D", Y, 20, deg=10)
    cases["free"] = request("A", Y, 20, mode=RELAXED)
    return {k:dict(v,steps=1,total_s=6,sampling="resolve") for k,v in cases.items()}


def chain_preview(tr, start, req):
    specs = continuous_cases()
    names = req["suite"]
    if names == ["G_pilot"]:
        require("reference" not in req, "pilot needs independent review")
        specs = pilot_cases()
    elif names and names[0] in visual_cases():
        specs = visual_cases()
        require(names == list(specs) or (names == list(specs)[-len(names):]
                and list(req.get("reference",{}))==names), "visual order or unreviewed suffix")
    elif not names or names!=list(specs)[-len(names):]:
        raise ValueError("chain order")
    elif names != list(specs) and names != list(specs)[1:]:
        require(list(req.get("reference",{}))==names, "missing reference for suffix")
    require(tr.rate == req["rate"] == 22, "chain order or speed")
    p = start.copy()
    cases = {}
    for k in req["suite"]:
        spec = specs[k]
        trial = plan_case(tr, p, spec, req["region"])
        require(trial["OFFLINE_IK_PASS"], f"{k} rejected {trial['rejection']}")
        if "reference" in req:
            fixed = req["reference"][k]
            chain_review(tr,p,trial,fixed)
            validate_tube(tr,p,trial["rows"][0],fixed[0],continuous=True)
        cases[k] = trial
        p[:5] = trial["rows"][-1]["pulse"]
    return {k:c["rows"] for k,c in cases.items()}, cases


def chain_boundary(tr, p, reference):
    # Absolute, batch-fixed corridor, independent of the local tracking verdict.
    pe, re = pose_error(tr.fk(p), tr.fk(np.asarray(reference)))
    require(max(abs(p[:5]-reference[:5])) <= POLICY.path_pulse and pe <= POLICY.path_m and re <= POLICY.path_rad,
            "outside approved continuous path")


def chain_review(tr, start, trial, old):
    require(len(old)==1 and len(trial["rows"])==1, "changed chain length")
    row, ref = trial["rows"][0], old[0]
    require(row["duration_s"] == ref["duration_s"], "chain timing")
    chain_boundary(tr, start, ref["start"])
    chain_boundary(tr, np.array(row["pulse"]), ref["pulse"])
    # New IK may track a small offset of the measured starting configuration.
    d = np.subtract(row["pulse"], start[:5])
    d0 = np.subtract(ref["pulse"], ref["start"][:5])
    require(max(abs(d-d0))<=4, "changed local pulse displacement")

def preview_suite(tr, start, req):
    if req.get("continuous") is True:
        return chain_preview(tr, start, req)
    names = req["suite"]
    require(tr.rate == req["rate"] == 22 and names and len(set(names)) == len(names)
            and [n for n in proposal() if n in names] == names, "unexpected suite order or speed")
    specs = catalog()
    cases = {}
    for name in names:
        c, ret = plan_pair(tr, start, specs[name], req["region"])
        cases[name] = c
        cases["return/"+name] = ret
    return {k: c["rows"] for k, c in cases.items()}, cases


def controller():
    """Bind the actual vendor Python child, not just the systemd launcher."""
    matches = []
    for proc in Path("/proc").glob("[0-9]*"):
        try:
            parts = (proc/"cmdline").read_bytes().split(b"\0")
            if len(parts) < 2 or not parts[1].endswith(b"/servo_controller/lib/servo_controller/servo_controller"):
                continue
            group = (proc/"cgroup").read_text().strip()
            require("/idc-p15-servo-" in group, "unexpected controller unit")
            matches.append([proc.name, (proc/"stat").read_text().split()[21], group,
                            sha256(b"\0".join(parts)).hexdigest()])
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
    require(len(matches) == 1, "controller identity")
    return matches[0]


def guard_controller(expected):
    proc = Path("/proc")/expected[0]
    require([proc.name, (proc/"stat").read_text().split()[21],
             (proc/"cgroup").read_text().strip(), sha256((proc/"cmdline").read_bytes()).hexdigest()]
            == expected, "controller changed")


def analyze_row(tr, row):
    floating = tr.ik.tcp(np.array(row["target_rad"]))
    return dict(pulse=row.get("pulse"), ik=row["ik_error"], goal=row["goal"],
                target_rad=row["target_rad"], quantization=pose_error(floating, np.array(row["rounded_fk"])),
                rounded=row["rounded_error"], fk=row["rounded_fk"],
                margin=row["margins"]["pulse_minus_plus"])


def screen(tr, p, config):
    from time import monotonic
    specs = catalog()
    entries = {}
    for key, spec in specs.items():
        t = monotonic()
        raw = dict(spec)
        raw.pop("total_s")
        if raw.pop("sampling") == "shared20":
            raw["steps"] = 20
        c = plan_case(tr, p, raw)
        eligible = key in config["select"]
        trial = plan_case(tr, p, spec)
        elapsed = monotonic()-t
        rows = trial["rows"] if trial["OFFLINE_IK_PASS"] else c["rows"]
        failure = c["rejection"] or trial["rejection"]
        candidate = failure["candidate"] if failure else {}
        item = dict(spec=spec, OFFLINE_IK_PASS=bool(c["OFFLINE_IK_PASS"] or
                    (failure and failure["step"] == raw["steps"] and "pulse" in candidate)),
                    QUANTIZED_PATH_PASS=trial["OFFLINE_IK_PASS"],
                    prefix=c["prefix"], reference_steps=raw["steps"],
                    rows=[analyze_row(tr, v) for v in rows], failure=failure,
                    selected=eligible, desired=c["desired"], planned=trial["commanded"],
                    sample_max=[v["max_sample_error_m_rad"] for v in trial["rows"]],
                    status="SKIPPED_INFEASIBLE")
        if trial["OFFLINE_IK_PASS"] and eligible:
            try:
                forward, back = plan_pair(tr, p, spec, config["region"])
                item.update(status="REVIEWABLE", xyz_mm=forward["xyz_mm"],
                            recovery=back["rows"][0]["pulse"], recovery_xyz_mm=back["xyz_mm"])
            except ValueError as exc:
                item["skip"] = str(exc)
        elif not eligible:
            item["skip"] = "offline comparator"
        entries[key] = item
        print(key, item["status"], item.get("skip",""), c["prefix"], round(elapsed,3), flush=True)
    names = [k for k in proposal() if entries[k]["status"] == "REVIEWABLE"]
    return entries, dict(kind="taskspace", suite=names, rate=22, region=config["region"])


def save(path, data):
    with path.open("x") as f:
        json.dump(data, f, allow_nan=False, separators=(",",":"))
        f.write("\n")


def collect_suite_start(stream, log, check):
    """Only at rest. One bracketed excursion may trigger one entirely new set."""
    import time
    from deployment.local.phase1_supervised import stable

    rows = []
    last = time.monotonic_ns()

    def take():
        nonlocal last
        check()
        p, last = stream.sample(last, log)
        rows.append(p)
        return p

    def accepted(block):
        return stable(block) and np.abs(np.diff(block, axis=0)).max() <= 3

    for _ in range(5):
        take()
    if not accepted(rows):
        b = np.median(rows, axis=0)
        e = abs(rows-b)
        i, j = np.where(e > 2)
        # Two-sided jitter can fail the range test without a single outlier.
        # Only one extra block, never substitute an average for raw feedback.
        if not len(i) and np.ptp(rows,axis=0).max() <= 3 and np.ptp(np.array(rows)[:,5]) <= 2:
            log("start_recheck",reason="narrow_scatter",baseline=b.tolist(),
                raw=np.asarray(rows).tolist())
        else:
            require(len(i)==1 and 0<i[0] and j[0]<5 and e.max()<=5, "unconfirmed start")
            index, joint = int(i[0]), int(j[0])
            if index==4:
                take()
            require(max(abs(rows[index-1]-b))<=2 and max(abs(rows[index+1]-b))<=2,
                    "unconfirmed start recovery")
            log("start_recheck",joint=joint+1,baseline=b.tolist(),raw=rows[index].tolist())
        fresh = [take() for _ in range(5)]
        require(accepted(fresh) and np.max(abs(fresh-b))<=2, "unstable fresh start")
    return rows[-1], last


def verify_runtime(identity, plan, review):
    import subprocess
    from deployment.local.phase1_supervised import CONFIG_FILE
    guard_controller(identity["controller"])
    names = plan["request"]["suite"]
    order = names if plan["request"].get("continuous") is True else [
        k for n in names for k in (n, "return/"+n)]
    require(json.loads(review.read_text()) == plan and list(plan["paths"]) == order,
            "review or order changed")
    require(subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip() == identity["git"]
            and sha256(Path(CONFIG_FILE).read_bytes()).hexdigest() == identity["config"],
            "configuration changed")
    for p in Path(__file__).parent.glob("phase1*.py"):
        require(sha256(p.read_bytes()).hexdigest() == identity["source"][p.name], "runtime changed")


def monitored_plan(build, stream, check):
    """Keep checking real samples while IK runs. Only called between motions."""
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(max_workers=1) as pool:
        job = pool.submit(build)
        while not job.done():
            check()
            stream.next()
        return job.result()


def validate_tube(tr, actual, row, old, *, continuous=False):
    # For linear pulse interpolation the coordinate-wise joint extrema of
    # the displacement from the reviewed line are bounded by its endpoints.
    require(max(abs(actual[:5]-old["start"][:5])) <= POLICY.path_pulse, "segment start outside review")
    for q, ref in zip(np.linspace(actual[:5], row["pulse"], 21),
                      np.linspace(old["start"][:5], old["pulse"], 21)):
        if continuous:
            chain_boundary(tr, np.rint(q).astype(int), np.rint(ref).astype(int))
            continue
        require(strict(pose_error(tr.fk(np.rint(q).astype(int)),
                                  tr.fk(np.rint(ref).astype(int)))), "outside reviewed FK tube")


def main():
    from deployment.local.analyze_phase12_drift import rig
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    parser.add_argument("health", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    cfg = json.loads(args.config.read_text())
    require(set(cfg["select"]) <= set(proposal()), "selection")
    health = json.loads(args.health.read_text())
    p = np.array(health["windows"][-1]["rows"][-1][3:])
    tr = rig()
    args.out.mkdir(exist_ok=False)
    entries, req = screen(tr, p, cfg)
    save(args.out/"offline.json", dict(initial=p.tolist(), margins=margins(tr,p),
         fk0=tr.fk(p).tolist(), health=digest(health), entries=entries))
    save(args.out/"request.json", req)


if __name__ == "__main__":
    main()
