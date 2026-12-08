"""Loopback-only LIBERO GPU HTTP probe; offline recorded/synthetic images, no robot."""

import argparse
import base64
from copy import deepcopy
from hashlib import sha256
from io import BytesIO
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from uuid import uuid4

import httpx
import numpy as np
from PIL import Image

from vla_protocol import codec
from vla_protocol.action import PolicyActionChunk
from vla_protocol.observation import identity_fields
from vla_protocol.research import ResearchObservation
from vla_protocol.profiles import RuntimeLimits
from deployment.local.test_support import observation as canonical_observation


ROOT = Path(__file__).resolve().parents[2]
SAMPLE = ROOT / "docs/real_operation/experiments/stage1_e2e_20261124/observation_samples/real_observation.json"
LIMITS = RuntimeLimits(max_horizon=64, request_timeout_s=120)


def _prepared(mode, sequence, session):
    data = json.loads(SAMPLE.read_text())
    data["request_id"] = uuid4().hex
    data["session_id"] = session
    data["observation_seq"] = sequence
    data["images"][0]["camera_id"] = "wrist_rgb"
    data["timing_evidence"]["camera_time_semantics_verified"] = mode == "dual_offline_fixture"
    if mode == "dual_offline_fixture":
        external = deepcopy(data["images"][0])
        external["camera_id"] = "environment_rgb"
        external["frame_id"] = "synthetic_external_test_frame"
        external["stamp"]["nanoseconds"] += 10_000_000
        with Image.open(BytesIO(base64.b64decode(external["data_base64"]))) as image:
            pixels = 255 - np.asarray(image.convert("RGB"))
            buffer = BytesIO()
            Image.fromarray(pixels).save(buffer, format="PNG")
        raw = buffer.getvalue()
        external["data_base64"] = base64.b64encode(raw).decode()
        external["sha256"] = sha256(raw).hexdigest()
        data["images"].append(external)
        data["timing_evidence"]["environment_image_receive_age_s"] = .1
    return ResearchObservation.model_validate(data)


def run(config, output):
    host, port = "127.0.0.1", 8006
    with socket.socket() as sock:
        if sock.connect_ex((host, port)) == 0:
            raise RuntimeError("port 8006 already occupied; refusing to change existing service")
    output.parent.mkdir(parents=True, exist_ok=True)
    log_path = output.with_suffix(".server.log")
    env = os.environ.copy()
    env["PYTHONPATH"] = f"{ROOT}/vla_server/src:{ROOT}/vla_protocol/src:{ROOT}/cable_robot_vla:{ROOT}"
    env["XLA_PYTHON_CLIENT_PREALLOCATE"] = "false"
    env["OMP_NUM_THREADS"] = "4"
    process = None
    with log_path.open("w") as log:
        try:
            process = subprocess.Popen([sys.executable, "-m", "vla_server.app", "--config", str(config)],
                                       cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT)
            with httpx.Client(timeout=120, trust_env=False) as client:
                deadline = time.monotonic() + 190
                while True:
                    if process.poll() is not None:
                        raise RuntimeError("server exited during startup; inspect server log")
                    try:
                        health = client.get(f"http://{host}:{port}/health").json()
                        if health["status"] == "ready":
                            break
                        if health.get("startup_error"):
                            raise RuntimeError("LIBERO startup failed: " + str(health["startup_error"]))
                    except (httpx.ConnectError, httpx.ReadTimeout):
                        pass
                    if time.monotonic() > deadline:
                        raise RuntimeError("LIBERO readiness deadline exceeded")
                    time.sleep(.5)
                session = uuid4().hex
                runs = {}
                for sequence, mode in enumerate(("duplicated_single_wrist", "dual_offline_fixture")):
                    observation = _prepared(mode, sequence, session)
                    started = time.perf_counter()
                    response = client.post(f"http://{host}:{port}/v1/inspect", content=codec.dumps(observation, LIMITS),
                                           headers={"Content-Type": "application/json"})
                    if response.status_code != 200:
                        raise RuntimeError(f"{mode}: HTTP {response.status_code}: {response.text[:1000]}")
                    action = codec.loads(response.content, PolicyActionChunk, LIMITS)
                    if identity_fields(action) != identity_fields(observation):
                        raise RuntimeError("request/response identity mismatch")
                    values = np.asarray(action.values)
                    if values.shape != (10, 7) or not np.isfinite(values).all():
                        raise RuntimeError("LIBERO output shape/finite check failed")
                    expected_camera_mode = "distinct_dual_camera" if mode == "dual_offline_fixture" else mode
                    if action.research_metadata["camera"]["camera_mode"] != expected_camera_mode:
                        raise RuntimeError("camera provenance differs from probe input")
                    runs[mode] = {"http_rtt_s": time.perf_counter() - started, "policy_duration_s": action.inference_duration_s,
                        "request_id": observation.request_id, "image_sha256": [image.sha256 for image in observation.images],
                        "response_bytes": len(response.content), "action": action.model_dump(mode="json")}
                denied = client.post(f"http://{host}:{port}/v1/infer", content=codec.dumps(canonical_observation()),
                    headers={"Content-Type": "application/json"})
                if denied.status_code != 422 or denied.json().get("code") != "DIAGNOSTIC_ONLY":
                    raise RuntimeError("execution endpoint did not fail closed")
                final_health = client.get(f"http://{host}:{port}/health").json()
            result = {"scope": "offline_only/research_inspection", "robot_connected": False,
                "source_image_note": "wrist is historical recorded D405 sample; external image is synthetic inverted PNG",
                "server_log": str(log_path), "health_before": health, "health_after": final_health,
                "infer_rejection": denied.json(), "runs": runs}
            output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
            return {"output": str(output), "server_log": str(log_path),
                "model_loaded": final_health["model_loaded"], "gpu_model_ready": final_health["gpu_model_ready"],
                "genuine_inference_verified": final_health["genuine_inference_verified"],
                "inference": {name: {"shape": data["action"]["shape"], "http_rtt_s": data["http_rtt_s"],
                    "policy_duration_s": data["policy_duration_s"], "camera_mode": data["action"]["research_metadata"]["camera"]["camera_mode"]}
                    for name, data in runs.items()}, "infer_rejection": denied.json().get("code")}
        finally:
            if process is not None and process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(run(args.config.resolve(), args.output.resolve()), indent=2))
