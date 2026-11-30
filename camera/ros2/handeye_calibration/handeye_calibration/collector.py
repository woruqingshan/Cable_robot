"""Passive, terminal-driven hand-eye capture. This module never opens the RRC port."""
import argparse
from collections import deque
from datetime import datetime, timezone
from hashlib import sha256
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import re
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from cable_robot_vla.robot_state_provider import RobotStateProvider
from workspace_analysis.robot.fk import ForwardKinematics
from workspace_analysis.robot.model import load_model, model_from_xml

from .core import BoardSpec, detect_checkerboard, intrinsics_from_info


IDS = (1, 2, 3, 4, 5, 10)
IMAGE_TOPIC = "/d405/wrist/color/image_rect_raw"
INFO_TOPIC = "/d405/wrist/color/camera_info"
DEPTH_TOPIC = "/d405/wrist/depth/image_rect_raw"
RAW_TOPIC = "/idc_vla/real/raw_feedback"
STATUS_TOPIC = "/idc_vla/real/feedback/status"


def stamp_ns(message):
    return int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)


def camera_info_dict(message):
    return {"width": message.width, "height": message.height,
            "distortion_model": message.distortion_model, "d": list(message.d),
            "k": list(message.k), "r": list(message.r), "p": list(message.p),
            "frame_id": message.header.frame_id, "stamp_ns": stamp_ns(message)}


def check_feedback(status, reports, now_ns, *, window_ns=1_000_000_000,
                   max_pulse_span=3, max_age_ns=500_000_000):
    """Require a recent complete diagnostic stream with stable raw pulses."""
    if status is None or status["received_ns"] + max_age_ns < now_ns:
        raise ValueError("research feedback status missing or stale")
    data = status["data"]
    if data.get("collector_state") != "RUNNING" or data.get("motion_error"):
        raise ValueError("research feedback collector stopped, paused or faulted")
    if data.get("gate", {}).get("error"):
        raise ValueError(f"research feedback gate fault: {data['gate']['error']}")
    if not data.get("feedback", {}).get("valid"):
        raise ValueError(f"research feedback invalid: {data.get('feedback', {}).get('error')}")
    if data.get("source_type") != "unknown" or data.get("physical_calibrated") is not False:
        raise ValueError("unexpected feedback provenance or calibration claim")
    fresh = [entry for entry in reports if now_ns - window_ns <= entry["received_ns"] <= now_ns]
    if len(fresh) < 10 or fresh[0]["received_ns"] > now_ns - int(0.8 * window_ns):
        raise ValueError("need at least 0.8 s and 10 recent feedback groups for stability")
    if fresh[-1]["received_ns"] + max_age_ns < now_ns:
        raise ValueError("latest feedback report is stale")
    sequences, pulses = [], []
    for entry in fresh:
        report = entry["data"]
        if (report.get("complete") is not True or report.get("source_type") != "unknown"
                or report.get("canonical_observation_eligible") is not False
                or report.get("motion_monitor_error")):
            raise ValueError("incomplete or invalid research feedback group")
        channels = report.get("channels", [])
        if [row.get("servo_id") for row in channels] != list(IDS):
            raise ValueError("six-channel servo order differs from contract")
        if any(row.get("error") or not row.get("outer_frame_validated")
               or row.get("source_type") != "unknown" for row in channels):
            raise ValueError("feedback channel failed diagnostic checks")
        sequences.append(report.get("sequence"))
        pulses.append([row["raw_pulse"] for row in channels])
    if any(type(value) is not int for value in sequences) or any(
            b <= a for a, b in zip(sequences, sequences[1:])):
        raise ValueError("feedback sequence replay or non-monotonic sequence")
    spread = (np.max(pulses, axis=0) - np.min(pulses, axis=0)).tolist()
    if max(spread) > max_pulse_span:
        raise ValueError(f"arm not stationary: pulse spans {spread} > {max_pulse_span}")
    return fresh[-1]["data"], {"window_s": window_ns / 1e9,
                               "group_count": len(fresh), "pulse_spans": spread,
                               "first_sequence": sequences[0], "last_sequence": sequences[-1]}


class CaptureNode(Node):
    def __init__(self, *, with_depth=False):
        super().__init__("handeye_read_only_capture")
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.rgb = None
        self.depth = None
        self.info = None
        self.status = None
        self.reports = deque(maxlen=100)
        self.create_subscription(Image, IMAGE_TOPIC, self._rgb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, INFO_TOPIC, self._info, qos_profile_sensor_data)
        if with_depth:
            self.create_subscription(Image, DEPTH_TOPIC, self._depth, qos_profile_sensor_data)
        self.create_subscription(String, RAW_TOPIC, self._raw, 10)
        self.create_subscription(String, STATUS_TOPIC, self._status, 10)

    def _rgb(self, msg):
        if msg.encoding != "rgb8":
            self.get_logger().warning(f"ignoring unsupported RGB encoding {msg.encoding}")
            return
        try:
            data = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8").copy()
            with self.lock:
                self.rgb = {"data": data, "frame_id": msg.header.frame_id,
                            "stamp_ns": stamp_ns(msg), "received_ns": time.monotonic_ns()}
        except Exception as exc:
            self.get_logger().warning(f"RGB decode failed: {exc}")

    def _depth(self, msg):
        if msg.encoding != "16UC1":
            self.get_logger().warning(f"ignoring unsupported depth encoding {msg.encoding}")
            return
        try:
            data = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough").copy()
            with self.lock:
                self.depth = {"data": data, "frame_id": msg.header.frame_id,
                              "stamp_ns": stamp_ns(msg), "received_ns": time.monotonic_ns()}
        except Exception as exc:
            self.get_logger().warning(f"depth decode failed: {exc}")

    def _info(self, msg):
        with self.lock:
            self.info = {"data": camera_info_dict(msg), "received_ns": time.monotonic_ns()}

    def _raw(self, msg):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.reports.append({"data": data, "received_ns": time.monotonic_ns()})
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f"feedback report JSON rejected: {exc}")

    def _status(self, msg):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.status = {"data": data, "received_ns": time.monotonic_ns()}
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f"feedback status JSON rejected: {exc}")

    def snapshot(self):
        with self.lock:
            return {"rgb": self.rgb, "depth": self.depth, "info": self.info,
                    "status": self.status, "reports": list(self.reports)}


def start_preview(node, port):
    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == "/snapshot.jpg":
                image = node.snapshot()["rgb"]
                if image is None:
                    self.send_error(503, "waiting for D405 RGB")
                    return
                ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(image["data"], cv2.COLOR_RGB2BGR))
                if not ok:
                    self.send_error(500, "JPEG encode failed")
                    return
                payload, content_type = jpeg.tobytes(), "image/jpeg"
            elif self.path == "/":
                payload = (b'<html><body><p>JetRover D405 live diagnostic preview</p>'
                           b'<img src="/snapshot.jpg" style="max-width:100%" />'
                           b'<script>setInterval(()=>document.querySelector("img").src="/snapshot.jpg?t="+Date.now(),500)</script>'
                           b'</body></html>')
                content_type = "text/html; charset=utf-8"
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


def prompt(name, default, parse):
    while True:
        raw = input(f"{name} [{default}]: ").strip()
        try:
            return parse(raw if raw else str(default))
        except (ValueError, TypeError) as exc:
            print(f"Invalid {name}: {exc}")


def session_name(value):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", value):
        raise ValueError("session name must be 1-64 ASCII letters, digits, _ or -")
    return value


def make_model(repo, camera_link):
    full = load_model(repo / "workspace_analysis/config/workspace.yaml")
    model = model_from_xml(full.urdf_xml, base_frame=full.base_frame, ee_frame=camera_link,
                           joint_order=("joint1", "joint2", "joint3", "joint4"),
                           source_path=full.source_path, source_hashes=full.source_hashes,
                           xacro_environment=full.xacro_environment)
    return model, ForwardKinematics(model)


def capture(node, root, manifest, board, fk, provider, *, with_depth=False):
    now = time.monotonic_ns()
    snap = node.snapshot()
    rgb, info = snap["rgb"], snap["info"]
    if rgb is None or now - rgb["received_ns"] > 500_000_000:
        raise ValueError("D405 RGB image missing or older than 0.5 s")
    if info is None or now - info["received_ns"] > 2_000_000_000:
        raise ValueError("D405 CameraInfo missing or older than 2 s")
    if rgb["frame_id"] != info["data"]["frame_id"]:
        raise ValueError("RGB and CameraInfo optical frame mismatch")
    if abs(rgb["stamp_ns"] - info["data"]["stamp_ns"]) > 2_000_000_000:
        raise ValueError("RGB and CameraInfo timestamps differ by over 2 s")
    report, stability = check_feedback(snap["status"], snap["reports"], now)
    feedback_received_ns = snap["reports"][-1]["received_ns"]
    image_feedback_skew_ns = abs(rgb["received_ns"] - feedback_received_ns)
    if image_feedback_skew_ns > 100_000_000:
        raise ValueError(f"RGB/feedback receive skew {image_feedback_skew_ns / 1e6:.1f} ms exceeds 100 ms")
    intrinsics = intrinsics_from_info(info["data"], rectified=True)
    detected = detect_checkerboard(rgb["data"], board, intrinsics,
                                   max_reprojection_px=manifest["quality"]["max_reprojection_px"])
    expected_phase = manifest.get("first_corner_phase")
    if expected_phase and detected["origin_square_phase"] != expected_phase:
        raise ValueError("checkerboard corner numbering flipped 180 degrees")
    provider.offer_diagnostic_report(report)
    converted = provider.read_converted_feedback()
    if converted.get("validity") == "unavailable" or converted.get("physical_calibrated") is not False:
        raise ValueError(f"nominal conversion unavailable: {converted.get('error')}")
    pose = fk.pose(converted["positions"][:4], auxiliary_positions={
        "joint5": converted["positions"][4], "r_joint": converted["positions"][5]})
    depth = snap["depth"] if with_depth else None
    if with_depth and (depth is None or now - depth["received_ns"] > 500_000_000
                       or abs(depth["stamp_ns"] - rgb["stamp_ns"]) > 150_000_000):
        raise ValueError("requested depth image missing, stale or >150 ms from RGB")
    sample_id = f"sample_{len(list((root / 'samples').glob('sample_*'))) + 1:04d}"
    target = root / "samples" / sample_id
    if target.exists():
        raise ValueError(f"sample directory already exists: {target}")
    temp = root / "samples" / (sample_id + ".partial")
    temp.mkdir(parents=False, exist_ok=False)
    try:
        ok, encoded = cv2.imencode(".png", cv2.cvtColor(rgb["data"], cv2.COLOR_RGB2BGR))
        if not ok:
            raise ValueError("RGB PNG encode failed")
        rgb_bytes = encoded.tobytes()
        (temp / "rgb.png").write_bytes(rgb_bytes)
        depth_file = None
        if depth is not None:
            ok, encoded = cv2.imencode(".png", depth["data"])
            if not ok:
                raise ValueError("depth PNG encode failed")
            depth_file = "depth.png"
            (temp / depth_file).write_bytes(encoded.tobytes())
        sample = {"schema_version": 1, "sample_id": sample_id,
                  "base_frame": manifest["base_frame"], "camera_link": manifest["camera_link"],
                  "camera_optical_frame_id": rgb["frame_id"],
                  "rgb_png": "rgb.png", "rgb_sha256": sha256(rgb_bytes).hexdigest(),
                  "depth_png": depth_file, "depth_unit": "unknown" if depth_file else None,
                  "camera_info": info["data"], "intrinsics_source": intrinsics["intrinsics_source"],
                  "rgb_stamp_ns": rgb["stamp_ns"], "rgb_received_monotonic_ns": rgb["received_ns"],
                  "depth_stamp_ns": depth["stamp_ns"] if depth is not None else None,
                  "feedback_report": report, "feedback_status": snap["status"]["data"],
                  "feedback_received_monotonic_ns": feedback_received_ns,
                  "image_feedback_receive_skew_ns": image_feedback_skew_ns,
                  "raw_pulses": converted["raw_pulses"],
                  "nominal_joint_rad": converted["positions"],
                  "conversion": {k: converted[k] for k in ("configuration_sha256", "calibration_basis",
                                "source_type", "source_intervals", "unknown_physical_properties")},
                  "physical_joint_calibration": False, "T_base_hand": pose.transform.tolist(),
                  "T_camera_target": detected["T_camera_target"],
                  "checkerboard_corners_px": detected["corners_px"],
                  "reprojection_rms_px": detected["reprojection_rms_px"],
                  "quality": {"accepted": True, "stability": stability,
                              "reprojection_max_px": detected["reprojection_max_px"],
                              "detector": detected["detector"],
                              "origin_square_phase": detected["origin_square_phase"],
                              "contrast_gray": detected["contrast_gray"],
                              "image_feedback_receive_skew_ns": image_feedback_skew_ns},
                  "capture_utc": datetime.now(timezone.utc).isoformat(),
                  "interpretation": "nominal FK from diagnostic raw feedback; no physical joint calibration"}
        (temp / "sample.json").write_text(json.dumps(sample, indent=2, allow_nan=False) + "\n")
        temp.rename(target)
    except Exception:
        import shutil
        shutil.rmtree(temp)
        raise
    if expected_phase is None:
        manifest["first_corner_phase"] = detected["origin_square_phase"]
        manifest["camera_optical_frame_id"] = rgb["frame_id"]
        (root / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    return sample_id, detected["reprojection_rms_px"]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--corners-x", type=int)
    parser.add_argument("--corners-y", type=int)
    parser.add_argument("--square-mm", type=float)
    parser.add_argument("--camera-link")
    parser.add_argument("--session")
    parser.add_argument("--data-root", type=Path)
    parser.add_argument("--servo-config", type=Path, default=Path(
        "/home/ubuntu/ros2_ws/src/driver/servo_controller/config/servo_controller.yaml"))
    parser.add_argument("--max-reprojection-px", type=float, default=1.5)
    parser.add_argument("--preview-port", type=int, default=8765)
    parser.add_argument("--with-depth", action="store_true")
    parser.add_argument("--non-interactive", action="store_true")
    args = parser.parse_args(argv)
    def choice(value, label, default, parse):
        if value is not None:
            return parse(value)
        if args.non_interactive:
            return parse(default)
        return prompt(label, default, parse)
    board = BoardSpec(choice(args.corners_x, "horizontal internal corners", 9, int),
                      choice(args.corners_y, "vertical internal corners", 6, int),
                      choice(args.square_mm, "measured square side (mm)", 10.0, float))
    link = choice(args.camera_link, "actual camera mounting link", "link4", str)
    if link != "link4":
        raise ValueError("this reviewed setup requires the confirmed link4 mount")
    name = choice(args.session, "session name", "handeye_session_001", session_name)
    data_root = choice(args.data_root, "data directory", "/home/ubuntu/zsy_projects/data/calibration", Path)
    if not np.isfinite(args.max_reprojection_px) or not 0 < args.max_reprojection_px <= 5:
        raise ValueError("max reprojection error must be in (0, 5] px")
    if not 1024 <= args.preview_port <= 65535:
        raise ValueError("preview port must be in [1024, 65535]")
    root = data_root.expanduser().resolve() / name
    if root.exists():
        raise ValueError(f"session already exists; choose a new name: {root}")
    repo = Path(__file__).resolve().parents[4]
    model, fk = make_model(repo, link)
    configuration = args.servo_config.expanduser().resolve()
    if not configuration.is_file():
        raise ValueError(f"vendor servo configuration missing: {configuration}")
    provider = RobotStateProvider()
    provider.configure_raw_conversion(configuration)
    root.mkdir(parents=True)
    (root / "samples").mkdir()
    (root / "expanded_urdf.urdf").write_text(model.urdf_xml)
    (root / "servo_configuration.yaml").write_bytes(configuration.read_bytes())
    manifest = {"schema_version": 1, "session_name": name, "created_utc": datetime.now(timezone.utc).isoformat(),
                "board": board.as_dict(), "camera_link": link, "base_frame": model.base_frame,
                "camera_optical_frame_id": None,
                "physical_joint_calibration": False,
                "urdf_sha256": sha256(model.urdf_xml.encode()).hexdigest(),
                "model_metadata": model.metadata(), "servo_configuration_sha256": provider.conversion.configuration_sha256,
                "quality": {"max_reprojection_px": args.max_reprojection_px,
                            "minimum_stability_s": 0.8, "max_pulse_span": 3,
                            "max_image_feedback_receive_skew_ms": 100},
                "sources": {"rgb": IMAGE_TOPIC, "camera_info": INFO_TOPIC,
                            "depth": DEPTH_TOPIC if args.with_depth else None,
                            "raw_feedback": RAW_TOPIC, "feedback_status": STATUS_TOPIC},
                "robot_execution_authorized": False}
    (root / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    rclpy.init()
    node = CaptureNode(with_depth=args.with_depth)
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    preview = start_preview(node, args.preview_port)
    print(f"Session: {root}\nPreview: http://127.0.0.1:{args.preview_port}/")
    print("Read-only collector. C + Enter captures; Q + Enter quits. Motion is controlled separately by the reviewed operator.")
    try:
        while True:
            command = input("[C]apture / [Q]uit > ").strip().upper()
            if command == "Q":
                break
            if command != "C":
                print("Enter C or Q")
                continue
            try:
                sample_id, rms = capture(node, root, manifest, board, fk, provider, with_depth=args.with_depth)
                print(f"Saved {sample_id}; reprojection RMS {rms:.3f} px")
            except Exception as exc:
                print(f"REJECTED; no valid sample recorded: {exc}")
    finally:
        preview.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
