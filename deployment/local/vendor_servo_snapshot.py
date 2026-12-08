"""Read six actual Pulse values through the *running* vendor RRC owner.

This service invokes Board.bus_servo_read_position; it does not open /dev/rrc,
send a position command, or claim device-side timestamps / physical calibration.
"""

import argparse
from hashlib import sha256
import json
from pathlib import Path
from time import monotonic, monotonic_ns, time_ns


IDS = (1, 2, 3, 4, 5, 10)
SERVICE = "/ros_robot_controller/bus_servo/get_state"
VENDOR_SOURCE = Path("/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_node.py")


def validate_reply(response, started_ns, ended_ns):
    if not response.success or len(response.state) != len(IDS):
        raise ValueError("INCOMPLETE_VENDOR_SERVICE_REPLY")
    pulses = {}
    for servo_id, state in zip(IDS, response.state):
        if len(state.position) != 1 or type(state.position[0]) is not int or not 0 <= state.position[0] <= 1000:
            raise ValueError(f"INVALID_ACTUAL_POSITION_ID_{servo_id}")
        pulses[str(servo_id)] = int(state.position[0])
    return {"source_type": "vendor_sdk_get_state_service", "service": SERVICE,
            "sdk_method": "Board.bus_servo_read_position", "servo_ids": list(IDS),
            "pulses": pulses, "host_request_start_monotonic_ns": started_ns,
            "host_response_end_monotonic_ns": ended_ns,
            "host_transaction_span_ns": ended_ns - started_ns,
            "device_sample_time_ns": None, "per_servo_receive_time_ns": None,
            "raw_tx_rx_available": False, "physical_calibrated": False,
            "valid": True}


def query_once(node, client, *, deadline_s=3.0):
    import rclpy
    from ros_robot_controller_msgs.msg import GetBusServoCmd
    from ros_robot_controller_msgs.srv import GetBusServoState
    request = GetBusServoState.Request()
    request.cmd = [GetBusServoCmd(id=servo_id, get_position=1) for servo_id in IDS]
    start_wall_ns = time_ns()
    started_ns = monotonic_ns()
    future = client.call_async(request)
    deadline = monotonic() + deadline_s
    while not future.done() and monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=min(.05, max(0, deadline - monotonic())))
    ended_ns = monotonic_ns()
    if not future.done():
        raise TimeoutError("VENDOR_SERVICE_TIMEOUT")
    result = future.result()
    if result is None:
        raise ValueError("VENDOR_SERVICE_EMPTY_RESPONSE")
    data = validate_reply(result, started_ns, ended_ns)
    data["host_request_start_wall_ns"] = start_wall_ns
    data["host_response_end_wall_ns"] = time_ns()
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timeout-s", type=float, default=3.0)
    args = parser.parse_args()
    if not 0 < args.timeout_s <= 10:
        parser.error("timeout must be in (0,10] seconds")
    source = VENDOR_SOURCE.read_bytes()
    if b"self.board.bus_servo_read_position(i.id)" not in source:
        raise RuntimeError("RUNNING_VENDOR_SOURCE_IDENTITY_NOT_ESTABLISHED")
    import rclpy
    from ros_robot_controller_msgs.srv import GetBusServoState
    rclpy.init()
    node = rclpy.create_node("idc_vendor_servo_snapshot")
    try:
        client = node.create_client(GetBusServoState, SERVICE)
        if not client.wait_for_service(timeout_sec=args.timeout_s):
            raise TimeoutError("VENDOR_SERVICE_UNAVAILABLE")
        data = query_once(node, client, deadline_s=args.timeout_s)
        data["vendor_node_source_sha256"] = sha256(source).hexdigest()
        data["vendor_node_source_path"] = str(VENDOR_SOURCE)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(data, indent=2) + "\n")
        print(json.dumps({"valid": data["valid"], "pulses": data["pulses"],
                          "span_ms": data["host_transaction_span_ns"] / 1e6}))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
