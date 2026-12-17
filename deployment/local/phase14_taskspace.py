"""Phase 1.4 synthetic base_link translations and base/tool axis rotations."""
import itertools
import numpy as np
from scipy.spatial.transform import Rotation

from deployment.local.phase1_adapter import NAMES, URDF
from deployment.local.phase1_supervised import require
from deployment.local.phase1_trajectory import pose_error, review_path, strict


def request(group, direction=(0, 0, 0), mm=0, axis=(0, 0, 1), deg=0,
            frame="base_link", mode="full_pose", steps=10):
    return dict(group=group, direction=list(direction), mm=mm, axis=list(axis),
                deg=deg, frame=frame, mode=mode, steps=steps)


def references(start, group, direction, mm, axis, deg, frame, mode, steps):
    require(group in ("A", "C", "D") and type(steps) is int and steps > 0, "group/steps")
    require(mode in ("full_pose", "position_only") and frame in ("base_link", "tool"), "mode/frame")
    require(all(type(v) in (float,int) for v in [*direction,*axis,mm,deg]), "numbers")
    d, a = np.asarray(direction, float), np.asarray(axis, float)
    require(d.shape == a.shape == (3,) and np.isfinite([*d,*a,mm,deg]).all()
            and mm >= 0 and np.linalg.norm(a) > 0 and (not mm or np.linalg.norm(d)>0), "vectors")
    require((group=="A" and mm>0 and not deg) or
            (group=="C" and not mm and deg and mode=="full_pose") or
            (group=="D" and mm>0 and mode=="full_pose"), "action semantics")
    dp = d/np.linalg.norm(d)*mm/1000 if mm else np.zeros(3)
    w = np.deg2rad(deg)*a/np.linalg.norm(a)
    for i in range(1, steps+1):
        g = start.copy()
        g[:3,3] += dp*i/steps
        r = Rotation.from_rotvec(w*i/steps).as_matrix()
        g[:3,:3] = r @ start[:3,:3] if frame=="base_link" else start[:3,:3] @ r
        yield g


def margins(tr, p):
    q = tr.q(p)
    edge = tr.a.limits/tr.a.scale[:,None]+tr.a.init[:,None]
    lo = np.maximum(tr.a.low, np.ceil(edge.min(axis=1))).astype(int)
    hi = np.minimum(tr.a.high, np.floor(edge.max(axis=1))).astype(int)
    return dict(q_rad=q.tolist(), pulse_minus_plus=np.column_stack((p[:5]-lo,hi-p[:5])).tolist(),
                rad_minus_plus=np.abs(tr.a.limits-q[:,None]).tolist())


def metrics(x, goal, f):
    d = (goal[:3,3]-x[:3,3])*1000
    m = (f[:3,3]-x[:3,3])*1000
    rot = Rotation.from_matrix(f[:3,:3] @ x[:3,:3].T).as_rotvec()
    result = dict(desired_mm=d.tolist(), displacement_mm=m.tolist(),
                  rotation_base_deg=np.rad2deg(rot).tolist(), error_m_rad=pose_error(goal,f))
    if np.linalg.norm(d)>1e-9:
        u = d/np.linalg.norm(d)
        along = float(m@u)
        result.update(along_mm=along, lateral_mm=float(np.linalg.norm(m-u*along)),
                      fraction=along/np.linalg.norm(d), direction_deg=None if np.linalg.norm(m)<1e-9
                      else float(np.degrees(np.arccos(np.clip(along/np.linalg.norm(m),-1,1)))))
    return result


def solve_step(tr, p, g, relaxed, row):
    s = tr.ik.solve(g,tr.q(p),mode="position_only" if relaxed else "weighted_orientation")
    row.update(start=p.tolist(), goal=g.tolist(), target_rad=list(s.q_rad), urdf=URDF,
               ik_error=[s.position_residual_m,s.orientation_residual_rad])
    require(s.accepted, s.failure_reason or "IK rejected")
    target = tr.a.encode([s.q_rad], names=NAMES, units="absolute_rad", model_sha=URDF)[0]
    f = tr.fk(target)
    error = pose_error(g,f)
    duration = max(.8, float(max(abs(target-p[:5])))/tr.rate)
    row.update(pulse=target.tolist(), rounded_fk=f.tolist(), rounded_error=error,
               duration_s=duration, margins=margins(tr,target))
    require(error[0]<=.005 if relaxed else strict(error), "quantized residual")
    require(.02<=duration<=30, "duration")
    return target


def plan_case(tr, start, spec, region=None):
    if "total_s" in spec:
        from deployment.local.phase15_steps import timed_case
        return timed_case(tr,start,spec,region)
    x = tr.fk(start)
    p = start.copy()
    relaxed = spec["mode"]=="position_only"
    result = dict(spec=spec, source="SYNTHETIC_TASKSPACE_TEST",
                  constraint="POSITION_ONLY_RELAXED" if relaxed else "FULL_POSE",
                  initial=p.tolist(), fk0=x.tolist(), rows=[], rejection=None)
    goals = list(references(x,**spec))
    result["desired"] = goals[-1].tolist()
    samples = [x[:3,3]*1000]
    for i,g in enumerate(goals):
        row = {}
        try:
            t = solve_step(tr,p,g,relaxed,row)
            if region is not None:
                review_path(tr,p,t,region)
            for v in np.rint(np.linspace(p[:5],t,1+int(max(abs(t-p[:5]))))).astype(int):
                samples.append(tr.fk(v)[:3,3]*1000)
        except ValueError as exc:
            result["rejection"] = dict(step=i+1, error=str(exc), candidate=row)
            break
        result["rows"].append(row)
        p[:5] = t
    result["xyz_mm"] = np.array([np.min(samples,axis=0),np.max(samples,axis=0)]).T.tolist()
    result["prefix"] = len(result["rows"])
    result["OFFLINE_IK_PASS"] = result["prefix"] == len(goals)
    # For a rejected case the FK is only the end of its feasible prefix.
    result["commanded"] = metrics(x,goals[-1],tr.fk(p))
    return result


def suite(tr,p):
    dirs = [v for v in itertools.product((0,1,-1),repeat=3) if any(v)]
    cases = {}
    for mm,mode,d in itertools.product((20,30),("full_pose","position_only"),dirs):
        label = "".join(("+" if n>0 else "-")+k for n,k in zip(d,"XYZ") if n)
        cases[f"A/{mm}/{mode}/{label}"] = request("A",d,mm,mode=mode)
    for label,axis in zip(("X","Y","Z","toolZ"),((1,0,0),(0,1,0),(0,0,1),(0,0,1))):
        for deg in (-10,-5,5,10):
            cases[f"C/{label}/{deg}"] = request("C",axis=axis,deg=deg,
                                                frame="tool" if label=="toolZ" else "base_link")
    for deg in (-10,0,5,10):
        cases[f"D/{deg}"] = request("D",(0,1,0),20,deg=deg)
    return {name:plan_case(tr,p,spec) for name,spec in cases.items()}


def preview14(tr, start, req):
    require(req["cases"] and len({s["group"] for s in req["cases"]})==1, "one group per review")
    cases, paths = {}, {}
    p = start.copy()
    for i,spec in enumerate(req["cases"]):
        name = spec["group"]+str(i+1)
        case = plan_case(tr,p,spec,req["region"])
        require(case["OFFLINE_IK_PASS"], f"{name} rejected {case['rejection']}")
        cases[name] = case
        paths[name] = case["rows"]
        p[:5] = paths[name][-1]["pulse"]
    return paths,cases


def replan(tr, start, spec, region, reviewed):
    """New measured origin for every stroke. No motion outside the reviewed tube."""
    case = plan_case(tr,start,spec,region)
    require(case["OFFLINE_IK_PASS"] and len(reviewed)==len(case["rows"]), "incomplete replan")
    for old,new in zip(reviewed,case["rows"]):
        require(strict(pose_error(np.array(old["rounded_fk"]),np.array(new["rounded_fk"])))
                and max(abs(np.array(old["pulse"])-new["pulse"]))<=4, "replan outside review")
    return case


def assess14(actual, origin, row, goal, tr, initial, relaxed):
    from deployment.local.phase1_trajectory import classify
    f = tr.fk(actual)
    residual = pose_error(goal,f)
    commanded = np.array(row["rounded_fk"])
    # Relax only the synthetic position-only orientation goal. Still gate
    # deviations from the planned physical tool orientation.
    tracking = pose_error(commanded,f)
    verdict = classify(np.array(row["pulse"]),actual,initial,
                       [residual[0],tracking[1] if relaxed else residual[1]])
    verdict["full_pose_error_m_rad"] = residual
    verdict["full_pose_pass"] = strict(residual)
    verdict["position_pass"] = residual[0]<=.005
    verdict["command_tracking_m_rad"] = tracking
    delta = goal[:3,3]-origin[:3,3]
    rot = Rotation.from_matrix(goal[:3,:3] @ origin[:3,:3].T).as_rotvec()
    m = metrics(origin,goal,f)
    verdict["metrics"] = m
    if (np.linalg.norm(delta)>1e-9 and m["along_mm"] < -5) or (
            np.linalg.norm(rot)>1e-9 and np.dot(m["rotation_base_deg"],rot)/np.linalg.norm(rot)<-np.degrees(.10)):
        verdict["state"] = "FAILED"
    return verdict
