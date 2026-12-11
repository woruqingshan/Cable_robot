"""Research camera payloads and pairing shared with strict R1.7 collection."""
import base64
from hashlib import sha256
from vla_protocol.camera_pairing import TimedFrame, pair_environment
from vla_protocol.png import encode_rgb
from .real_observation import rgb_message


def image_payload(frame, camera_id):
    message = rgb_message(frame.value)
    raw = encode_rgb(message.width, message.height, message.data)
    return dict(camera_id=camera_id, frame_id=message.header.frame_id,
                stamp=dict(nanoseconds=frame.source_ns, clock_domain=frame.clock_domain),
                width=message.width, height=message.height, codec="png", pixel_encoding="rgb8",
                sha256=sha256(raw).hexdigest(), data_base64=base64.b64encode(raw).decode())


def research_images(wrist, environment_frames, *, now, basis, source_verified=False,
                    max_skew_s=.05, wrist_camera_id="wrist_rgb", identities=None):
    frame, evidence = pair_environment(wrist, environment_frames, now=now, basis=basis,
                                      source_verified=source_verified, max_skew_s=max_skew_s)
    images = [image_payload(wrist, wrist_camera_id)]
    provenance = {wrist_camera_id: {"source_stamp_ns": wrist.source_ns,
                                  "receive_monotonic_s": wrist.received_at,
                                  "sha256": images[0]["sha256"],
                                  "device_identity": (identities or {}).get(wrist_camera_id, {})}}
    if frame is not None:
        images.append(image_payload(frame, "environment_rgb"))
        provenance["environment_rgb"] = {
            "source_stamp_ns": frame.source_ns, "receive_monotonic_s": frame.received_at,
            "sha256": images[1]["sha256"],
            "device_identity": (identities or {}).get("environment_rgb", {})}
    evidence["camera_provenance"] = provenance
    return images, evidence
