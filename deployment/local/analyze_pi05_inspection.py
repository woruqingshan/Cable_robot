"""Summarize live π₀.₅ inspection runs without decoding or executing native actions."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import statistics


def distribution(values):
    if not values:
        return None
    ordered = sorted(values)
    return {"mean": statistics.mean(ordered), "p50": ordered[math.ceil(len(ordered) * .5) - 1],
            "p95": ordered[math.ceil(len(ordered) * .95) - 1], "max": ordered[-1]}


def analyze_run(path):
    path = Path(path)
    metrics = json.loads((path / "metrics.json").read_text())
    observations = [json.loads(file.read_text()) for file in sorted(path.glob("observation_*.json"))]
    response_path = path / "inference_responses.jsonl"
    responses = [json.loads(line) for line in response_path.read_text().splitlines()] if response_path.exists() else []
    request_ids = [row["request_id"] for row in observations]
    if len(request_ids) != len(set(request_ids)) or len(observations) != len(metrics["observations"]):
        raise ValueError("observation count or request identity mismatch")
    if metrics["responses"] != len(responses) or len(responses) > len(observations):
        raise ValueError("response count inconsistent with recorded observations")
    for row in observations:
        report = row["feedback_report"]
        channels = report["channels"]
        if (row.get("capture_mode", "live") != "live" or row.get("model_id") != "pi05_base_research_inspection_v1"
                or report.get("complete") is not True or [x["servo_id"] for x in channels] != [1, 2, 3, 4, 5, 10]
                or row["conversion_evidence"].get("physical_calibrated") is not False
                or row.get("execution_enabled", False) is not False):
            raise ValueError("recorded observation violates live diagnostic provenance")
    known = set(request_ids)
    response_ids = [row["request_id"] for row in responses]
    if len(response_ids) != len(set(response_ids)) or any(value not in known for value in response_ids):
        raise ValueError("response request identity mismatch")
    for row in responses:
        if (row["shape"] != [50, 32] or row["native_action_space"] != "pi05_base_diagnostic_native_v1"
                or row["policy"]["policy_type"] != "pi05_base" or row["semantics"] != "unknown"
                or row["synthetic"] is not False or (row.get("horizon") or {}).get("generated") != 50
                or (row.get("horizon") or {}).get("transmitted") != 50
                or len(row["values"]) != 50 or any(len(step) != 32 for step in row["values"])
                or not all(math.isfinite(value) for step in row["values"] for value in step)):
            raise ValueError("π₀.₅ native action is incomplete or not diagnostic")
    errors = Counter(next((key for key in ("observation_error", "inference_error", "sensor_error") if key in row), "other")
                     for row in metrics["errors"])
    polling_hz = None
    if len(observations) >= 2:
        a, b = observations[0]["feedback_report"], observations[-1]["feedback_report"]
        elapsed = (b["channels"][0]["read_started_at_ns"] - a["channels"][0]["read_started_at_ns"]) / 1e9
        if elapsed > 0:
            polling_hz = (b["sequence"] - a["sequence"]) / elapsed
    duration = metrics["duration_s"]
    return {"run": path.name, "duration_s": duration, "observation_count": len(observations),
            "request_count": len(observations), "success_count": len(responses),
            "success_rate": len(responses) / len(observations) if observations else None,
            "rejections": dict(errors), "rtt_s": distribution([row["round_trip_s"] for row in responses]),
            "pi05_adapter_inference_s": distribution([row["inference_duration_s"] for row in responses]),
            "throughput_hz": len(responses) / duration if duration > 0 else None,
            "camera_rgb_receive_hz": metrics["camera"]["streams"]["rgb"]["receive_hz"],
            "camera_depth_receive_hz": metrics["camera"]["streams"]["depth"]["receive_hz"],
            "feedback_status_hz": metrics["feedback_status_hz"], "feedback_polling_hz": polling_hz,
            "final_feedback_valid": (metrics.get("final_feedback") or {}).get("feedback", {}).get("valid"),
            "final_motion_permission": (metrics.get("final_feedback") or {}).get("motion_permission"),
            "native_action_shape": [50, 32], "all_native_values_finite": True,
            "request_response_ids_verified": True, "execution_enabled": False,
            "physical_calibrated": False}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    result = {"runs": [analyze_run(path) for path in args.runs]}
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
