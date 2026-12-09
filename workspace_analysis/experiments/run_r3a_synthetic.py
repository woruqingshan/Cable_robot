"""R3-A synthetic-only comparison; never produces executable robot commands."""

import argparse
import csv
import hashlib
import json
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "workspace_analysis/src"))
sys.path.insert(0, str(ROOT / "workspace_analysis/tests"))

from test_r2_retargeting import SyntheticFiveDoF, synthetic_fk  # explicit isolated test fixture
from workspace_analysis.retargeting.horizon_ik import HorizonIKConfig, solve_horizon
from workspace_analysis.retargeting.reference_ik import IKConfig, ReferencePoseIK
from workspace_analysis.retargeting.task_constraints import TaskGeometry, measure_task


def cases():
    zero = np.zeros(5)
    ramp = np.linspace(0.1, 1., 10)
    reachable = [synthetic_fk(r * np.array([.08, -.03, .02, .06, -.04])) for r in ramp]
    unreachable = [np.eye(4) for _ in ramp]
    for t, r in zip(unreachable, ramp):
        t[0, 3] = .30 * r
    roll = [np.eye(4) for _ in ramp]
    for t, r in zip(roll, ramp):
        t[:3, :3] = Rotation.from_euler("z", .3*r).as_matrix()
    near_limit = [synthetic_fk([.17+.025*r, .01, 0, 0, 0]) for r in ramp]
    zigzag = [synthetic_fk([.08 if i % 2 else -.08, 0, 0, 0, 0]) for i in range(10)]
    lateral = [synthetic_fk([.03, 0, 0, 0, 0]) for _ in ramp]
    return {"zero": [synthetic_fk(zero)]*10, "reachable": reachable,
            "unreachable": unreachable, "orientation_conflict": roll,
            "near_limit": near_limit, "zigzag": zigzag,
            "task_lateral_conflict": lateral}


def sequential(ik, goals, mode, geometry):
    """Frozen R2 ReferencePoseIK on identical fixed targets, with no early stop."""
    q_prev = np.zeros(5)
    steps, elapsed, nfev = [], 0., 0
    for index, target in enumerate(goals):
        answer = ik.solve(target, q_prev, mode=mode)
        q_prev = np.asarray(answer.q_rad)
        elapsed += answer.elapsed_s
        nfev += answer.nfev
        steps.append({"index": index, "q_rad": list(answer.q_rad),
                      "position_residual_m": answer.position_residual_m,
                      "orientation_residual_rad": answer.orientation_residual_rad,
                      "task_metrics": measure_task(answer.fk_T_base_tcp, target, geometry),
                      "strict_pose_pass": answer.position_residual_m <= .005 and
                          answer.orientation_residual_rad <= .10,
                      "task_pass": None})
    return {"steps": steps, "elapsed_s": elapsed, "nfev": nfev,
            "solver_success": None, "method": "R2 ReferencePoseIK sequential fixed-reference"}


def summarize(case_name, mode_name, result, geometry):
    steps = result["steps"]
    q = np.asarray([s["q_rad"] for s in steps])
    dq = np.diff(np.vstack((np.zeros((1, 5)), q)), axis=0)
    d2 = np.diff(np.vstack((np.zeros((1, 5)), dq)), axis=0)
    metrics = [s["task_metrics"] for s in steps]
    pos = np.asarray([s["position_residual_m"] for s in steps])
    rot = np.asarray([s["orientation_residual_rad"] for s in steps])
    margins = np.minimum(q+.2, .2-q)
    task_pass = [m["task_constraints_pass"] and p <= .005
                 for m, p in zip(metrics, pos)]
    return {"case": case_name, "mode": mode_name, "input_source": "SYNTHETIC_ONLY",
            "joint_trajectory_shape": [10, 5], "offline_only": True,
            "hardware_validated": False,
            "q_candidate_rad": q.tolist(),
            "position_residual_by_step_m": pos.tolist(),
            "orientation_residual_by_step_rad": rot.tolist(),
            "axis_by_step_rad": [m["axis_angle_rad"] for m in metrics],
            "lateral_by_step_m": [m["lateral_error_m"] for m in metrics],
            "task_violations_by_step": [m["violations"] for m in metrics],
            "strict_complete": bool(np.all(pos <= .005) and np.all(rot <= .10)),
            "strict_passed_steps": int(np.sum((pos <= .005) & (rot <= .10))),
            "first_strict_failure_index": next((i for i, (p, r) in enumerate(zip(pos, rot))
                                                  if p > .005 or r > .10), None),
            "task_complete": bool(all(task_pass)), "task_passed_steps": int(sum(task_pass)),
            "first_task_failure_index": next((i for i, passed in enumerate(task_pass)
                                                if not passed), None),
            "position_rms_m": float(np.sqrt(np.mean(pos**2))),
            "position_max_m": float(np.max(pos)),
            "orientation_rms_rad": float(np.sqrt(np.mean(rot**2))),
            "orientation_max_rad": float(np.max(rot)),
            "axis_max_rad": float(max(m["axis_angle_rad"] for m in metrics)),
            "lateral_max_m": float(max(m["lateral_error_m"] for m in metrics)),
            "latch_max_rad": float(max(m["latch_angle_rad"] for m in metrics)),
            "joint_step_max_rad_per_index": float(np.max(np.abs(dq))),
            "joint_second_difference_max_rad_per_index2": float(np.max(np.abs(d2))),
            "min_joint_margin_rad": float(np.min(margins)),
            "nfev": result["nfev"], "elapsed_s": result["elapsed_s"],
            "solver_success": result["solver_success"],
            "workspace": "NOT_CHECKED", "collision": "NOT_CHECKED"}


def run():
    ik = ReferencePoseIK(SyntheticFiveDoF(), fk=synthetic_fk,
                         config=IKConfig(position_tolerance_m=.005,
                                         orientation_tolerance_rad=.10,
                                         position_weight=1., orientation_weight=.02,
                                         continuity_weight=.001, max_nfev=150))
    geometry = TaskGeometry(T_base_port=tuple(tuple(float(x) for x in row)
                                            for row in np.eye(4)))
    rows = []
    configs = {
        "R3_horizon_weighted": HorizonIKConfig(),
        "R3_horizon_position_only": HorizonIKConfig(objective_mode="position_only"),
        "R3_task_constrained": HorizonIKConfig(objective_mode="task_constrained"),
        "R3_no_smoothness": HorizonIKConfig(smoothness_weight=0.),
        "R3_no_continuity": HorizonIKConfig(continuity_weight=0.),
        "R3_task_relaxation_zero": HorizonIKConfig(objective_mode="task_constrained"),
    }
    for case_name, goals in cases().items():
        for mode_name, r2_mode in (("R2_weighted", "weighted_orientation"),
                                   ("R2_position_only", "position_only")):
            rows.append(summarize(case_name, mode_name,
                                  sequential(ik, goals, r2_mode, geometry), geometry))
        for mode_name, config in configs.items():
            if mode_name == "R3_task_relaxation_zero":
                g = TaskGeometry(T_base_port=geometry.T_base_port,
                                 orientation_relaxation_rad=1e-6)
            else:
                g = geometry
            result = solve_horizon(ik, goals, np.zeros(5), config=config,
                                   task_geometry=g)
            rows.append(summarize(case_name, mode_name, result, g))
    return rows, {"source": "SYNTHETIC_ONLY", "fixture": "test_r2_retargeting.SyntheticFiveDoF",
                  "target_hashes_sha256": {
                      name: hashlib.sha256(json.dumps([t.tolist() for t in goals],
                                                      separators=(",", ":"), allow_nan=False).encode()).hexdigest()
                      for name, goals in cases().items()},
                  "joint_limits_rad": [[-.2, .2]]*5,
                  "evaluation_thresholds": {"position_m": .005, "orientation_rad": .10},
                  "r2_ik_config": asdict(ik.config),
                  "task_geometry": asdict(geometry), "case_count": len(cases()),
                  "mode_count": 8, "r2e_41_replay": "DEFERRED_DATA_UNAVAILABLE",
                  "vendor_model": "NOT_RUN", "physical_motion": "NOT_RUN",
                  "timing": "wall-clock exploratory; not a stable benchmark"}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True)
    args = parser.parse_args()
    out = Path(args.output_dir)
    out.mkdir(parents=True, exist_ok=True)
    rows, metadata = run()
    (out / "synthetic_results.json").write_text(json.dumps(
        {"metadata": metadata, "rows": rows}, indent=2, ensure_ascii=False) + "\n")
    with (out / "synthetic_metrics.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader(); writer.writerows(rows)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5), constrained_layout=True)
    named = ["R2_weighted", "R2_position_only", "R3_horizon_weighted",
             "R3_horizon_position_only", "R3_task_constrained"]
    subset = [r for r in rows if r["mode"] in named]
    xs = np.arange(len(cases()))
    for i, mode in enumerate(named):
        data = [next(r for r in subset if r["case"] == case and r["mode"] == mode)
                for case in cases()]
        ax[0].bar(xs+(i-2)*.15, [r["strict_passed_steps"] for r in data], .15, label=mode)
        ax[1].bar(xs+(i-2)*.15, [r["position_rms_m"]*1000 for r in data], .15)
    for a in ax:
        a.set_xticks(xs, list(cases()), rotation=35, ha="right")
        a.grid(axis="y", alpha=.3)
    ax[0].set_title("Synthetic 10-step strict pose checks (fixed thresholds)")
    ax[0].set_ylabel("steps passing position and orientation")
    ax[1].set_title("Synthetic FK position residual")
    ax[1].set_ylabel("RMS, mm")
    fig.legend(*ax[0].get_legend_handles_labels(), loc="outside upper center", ncol=3)
    fig.savefig(out / "synthetic_comparison.svg")
    plt.close(fig)
    svg = out / "synthetic_comparison.svg"
    svg.write_text("\n".join(line.rstrip() for line in svg.read_text().splitlines()) + "\n")
    print(json.dumps({"output": str(out), "rows": len(rows), "metadata": metadata},
                     ensure_ascii=False))


if __name__ == "__main__":
    main()
