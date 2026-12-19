"""Build an isolated ros_robot_controller candidate from the audited vendor package.

Never edits the vendor source, install tree, service, or serial device.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

NODE_SHA = '4d37d84c6eff0629f5f73ddca2b140cc0af555175fe3f68f8a3359123a716627'
SDK_SHA = 'c4dd48f3176a5dce1e8331846691ce995c0b3c2f79341cfc6c9e89dce1418a89'
HERE = Path(__file__).resolve().parent


def replace_once(text, before, after):
    if text.count(before) != 1:
        raise ValueError('vendor source anchor changed: ' + before[:80])
    return text.replace(before, after)


def patch_sdk(text, *, vin_alias=False):
    if vin_alias:
        # Vendor node get_voltage calls read_voltage; SDK names command 0x07 read_vin.
        anchor = '    def bus_servo_read_vin(self, servo_id):\n'
        text = replace_once(text, anchor,
            '    def bus_servo_read_voltage(self, servo_id):\n'
            '        return self.bus_servo_read_vin(servo_id)\n\n' + anchor)
    text = replace_once(text, '        self.servo_read_lock = threading.Lock()\n',
        '        self.servo_read_lock = threading.Lock()\n'
        '        self.write_lock = threading.Lock()\n'
        '        self.feedback_transactions = None\n'
        '        self.receiver_error = None\n'
        '        self._last_feedback_tx_hex = None\n')
    text = replace_once(text,
        '    def packet_report_serial_servo(self, data):\n        try:\n',
        '    def packet_report_serial_servo(self, data):\n'
        '        if self.feedback_transactions is not None:\n'
        '            self.feedback_transactions.receive(data, self._current_crc_frame)\n'
        '            return\n'
        '        try:\n')
    text = replace_once(text,
        '        self.port.write(buf)\n',
        '        with self.write_lock:\n'
        '            if int(func) == 5 and len(data) == 2 and data[0] == 5:\n'
        '                self._last_feedback_tx_hex = bytes(buf).hex()\n'
        '            written = self.port.write(buf)\n'
        '            if written != len(buf):\n'
        '                raise IOError("SHORT_SERIAL_WRITE")\n')
    text = replace_once(text,
        '    def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):\n'
        '        with self.servo_read_lock:\n',
        '    def bus_servo_read_and_unpack(self, servo_id, cmd, unpack):\n'
        '        if self.feedback_transactions is not None:\n'
        '            result = self.feedback_transactions.query(servo_id, cmd)\n'
        '            if result["error"] is not None:\n'
        '                return None\n'
        '            try:\n'
        '                response_id, response_cmd, success, *info = struct.unpack(\n'
        '                    unpack, bytes.fromhex(result["raw_payload_hex"]))\n'
        '            except (ValueError, struct.error):\n'
        '                return None\n'
        '            return info if success == 0 and (response_id, response_cmd) == (servo_id, cmd) else None\n'
        '        with self.servo_read_lock:\n')
    text = replace_once(text,
        '                recv_data = self.port.read()\n',
        '                try:\n'
        '                    recv_data = self.port.read()\n'
        '                except Exception as error:\n'
        '                    self.receiver_error = type(error).__name__\n'
        '                    return\n')
    text = replace_once(text,
        '                                if func in self.parsers:\n'
        '                                    self.parsers[func](data)\n'
        '                            else:\n'
        '                                print("校验失败")\n',
        '                                if func in self.parsers:\n'
        '                                    self._current_crc_frame = bytes([0xAA, 0x55] + self.frame + [dat])\n'
        '                                    self.parsers[func](data)\n'
        '                            else:\n'
        '                                if (self.feedback_transactions is not None and self.frame\n'
        '                                        and self.frame[0] == int(PacketFunction.PACKET_FUNC_BUS_SERVO)):\n'
        '                                    self.feedback_transactions.receive_crc_error(\n'
        '                                        bytes([0xAA, 0x55] + self.frame + [dat]))\n'
        '                                else:\n'
        '                                    print("校验失败")\n')
    return text


def patch_node(text):
    text = replace_once(text, 'import math\n', 'import json\nimport math\nimport os\nimport queue\n')
    text = replace_once(text, 'from std_msgs.msg import UInt16, Bool\n',
        'from std_msgs.msg import UInt16, Bool, String\n')
    text = replace_once(text, 'from ros_robot_controller.ros_robot_controller_sdk import Board\n',
        'from ros_robot_controller.ros_robot_controller_sdk import Board\n'
        'from ros_robot_controller.vendor_feedback import VendorBusTransactions, ContinuousVendorFeedback, SERVO_IDS\n')
    text = replace_once(text, '        self.board.enable_reception()\n',
        '        self.board.enable_reception()\n'
        "        self.read_only_trial = os.environ.get('IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL', '0') == '1'\n")
    subscriptions = (
        "        self.create_subscription(LedState, '~/set_led', self.set_led_state, 5)\n"
        "        self.create_subscription(BuzzerState, '~/set_buzzer', self.set_buzzer_state, 5)\n"
        "        self.create_subscription(OLEDState, '~/set_oled', self.set_oled_state, 5)\n"
        "        self.create_subscription(MotorsState, '~/set_motor', self.set_motor_state, 10)\n"
        "        self.create_subscription(Bool, '~/enable_reception', self.enable_reception, 1)\n"
        "        self.create_subscription(SetBusServoState, '~/bus_servo/set_state', self.set_bus_servo_state, 10)\n"
        "        self.create_subscription(ServosPosition, '~/bus_servo/set_position', self.set_bus_servo_position, 10)\n"
        "        self.create_subscription(SetPWMServoState, '~/pwm_servo/set_state', self.set_pwm_servo_state, 10)\n"
    )
    text = replace_once(text, subscriptions,
        '        if not self.read_only_trial:\n' +
        ''.join('    ' + line for line in subscriptions.splitlines(keepends=True)))
    text = replace_once(text,
        '        self.board.pwm_servo_set_offset(1, 0)\n'
        '        self.board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])\n',
        '        if not self.read_only_trial:\n'
        '            self.board.pwm_servo_set_offset(1, 0)\n'
        '            self.board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])\n')
    text = replace_once(text,
        "        self.get_logger().info('\\033[1;32m%s\\033[0m' % 'start')\n",
        "        self.get_logger().info('\\033[1;32m%s\\033[0m' % 'start')\n"
        '        self.real_feedback = None\n'
        "        enabled = self.declare_parameter('real_feedback_enabled',\n"
        "            os.environ.get('IDC_VENDOR_FEEDBACK_ENABLED', '0') == '1').value\n"
        '        if enabled:\n'
        "            hz = float(self.declare_parameter('real_feedback_hz',\n"
        "                float(os.environ.get('IDC_VENDOR_FEEDBACK_HZ', '10'))).value)\n"
        "            timeout_s = float(self.declare_parameter('real_feedback_timeout_s',\n"
        "                float(os.environ.get('IDC_VENDOR_FEEDBACK_TIMEOUT_S', '0.1'))).value)\n"
        '            transactions = VendorBusTransactions(self.board, timeout_s=timeout_s)\n'
        '            self.board.port.write_timeout = min(timeout_s, 0.1)\n'
        '            self.board.feedback_transactions = transactions\n'
        '            self.real_feedback = ContinuousVendorFeedback(transactions, hz=hz)\n'
        "            self.raw_feedback_pub = self.create_publisher(String, '/idc_vla/real/raw_feedback', 10)\n"
        "            self.feedback_status_pub = self.create_publisher(String, '/idc_vla/real/feedback/status', 10)\n"
        "            self.pulse_state_pub = self.create_publisher(String, '/idc_vla/real/feedback/pulse_state', 10)\n"
        '            self.feedback_last_status_ns = 0\n'
        '            self.create_timer(0.02, self.publish_real_feedback)\n'
        '            self.real_feedback.start()\n')
    text = replace_once(text, '    def get_node_state(self, request, response):\n',
        '    def publish_real_feedback(self):\n'
        '        collector = self.real_feedback\n'
        '        if collector is None:\n'
        '            return\n'
        '        while True:\n'
        '            try:\n'
        '                report = collector.output.get_nowait()\n'
        '            except queue.Empty:\n'
        '                break\n'
        '            self.raw_feedback_pub.publish(String(data=json.dumps(report)))\n'
        '            snap = collector.snapshot()\n'
        '            rows = report["channels"]\n'
        '            valid = (report["complete"] and report["batch_elapsed_ns"] <= 500_000_000\n'
        '                and time.monotonic_ns() - rows[0]["read_started_at_ns"] <= 500_000_000)\n'
        '            pulse_state = dict(valid=valid, servo_ids=list(SERVO_IDS),\n'
        '                raw_pulses=[r["raw_pulse"] for r in rows] if valid else None,\n'
        '                host_response_received_at_ns=[r["response_received_at_ns"] for r in rows] if valid else None,\n'
        '                last_valid_pulses=[snap["last_valid"].get(i, {}).get("raw_pulse") for i in SERVO_IDS],\n'
        '                last_valid_response_received_at_ns=[snap["last_valid"].get(i, {}).get("response_received_at_ns") for i in SERVO_IDS],\n'
        '                current_channel_valid=[r["error"] is None for r in rows], sequence=report["sequence"],\n'
        '                source_type="unknown", physical_calibrated=False, gate_error=None, motion_fault=None)\n'
        '            self.pulse_state_pub.publish(String(data=json.dumps(pulse_state)))\n'
        '        now = time.monotonic_ns()\n'
        '        if now - self.feedback_last_status_ns >= 100_000_000:\n'
        '            self.feedback_last_status_ns = now\n'
        '            snap = collector.snapshot()\n'
        '            status = dict(collector_state="RUNNING" if collector.thread.is_alive() else "STOPPED",\n'
        '                feedback=dict(valid=snap["valid"], error=snap["error"]),\n'
        '                gate=dict(error=None, protocol_request_nonce=False),\n'
        '                motion_permission=None, authorization_model="vendor_original", motion_error=None,\n'
        '                source_type="unknown", physical_calibrated=False,\n'
        '                collector=snap["stats"], worker_error=collector.worker_error,\n'
        '                receiver_error=self.board.receiver_error,\n'
        '                recent_communication_events=list(collector.transactions.events)[-5:])\n'
        '            self.feedback_status_pub.publish(String(data=json.dumps(status)))\n'
        '\n'
        '    def get_node_state(self, request, response):\n')
    text = replace_once(text, "    finally:\n        print('shutdown finish')\n",
        "    finally:\n        if node.real_feedback is not None:\n            node.real_feedback.stop()\n        print('shutdown finish')\n")
    text = replace_once(text,
        '        node.board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])\n',
        '        if not node.read_only_trial:\n'
        '            node.board.set_motor_speed([[1, 0], [2, 0], [3, 0], [4, 0]])\n')
    return text


def build(vendor_package, output_src, *, vin_alias=False):
    vendor_package, output_src = Path(vendor_package), Path(output_src)
    pkg = output_src / 'ros_robot_controller'
    if pkg.exists():
        raise FileExistsError(pkg)
    source = vendor_package / 'ros_robot_controller'
    node = source / 'ros_robot_controller_node.py'
    sdk = source / 'ros_robot_controller_sdk.py'
    if hashlib.sha256(node.read_bytes()).hexdigest() != NODE_SHA:
        raise ValueError('vendor node SHA mismatch')
    if hashlib.sha256(sdk.read_bytes()).hexdigest() != SDK_SHA:
        raise ValueError('vendor SDK SHA mismatch')
    output_src.mkdir(parents=True, exist_ok=True)
    baseline = output_src.parent / 'baseline'
    baseline.mkdir()
    baseline_files = {
        'ros_robot_controller_node.py': node,
        'ros_robot_controller_sdk.py': sdk,
        'ros_robot_controller.launch.py': vendor_package / 'launch' / 'ros_robot_controller.launch.py',
    }
    servo_config = vendor_package.parent / 'servo_controller' / 'config' / 'servo_controller.yaml'
    if servo_config.is_file():
        baseline_files['servo_controller.yaml'] = servo_config
    baseline_hashes = {}
    for name, original in baseline_files.items():
        shutil.copyfile(original, baseline / name)
        baseline_hashes[name] = hashlib.sha256((baseline / name).read_bytes()).hexdigest()
    shutil.copytree(vendor_package, pkg, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'))
    target = pkg / 'ros_robot_controller'
    (target / 'ros_robot_controller_node.py').write_text(patch_node(node.read_text()))
    (target / 'ros_robot_controller_sdk.py').write_text(patch_sdk(sdk.read_text(), vin_alias=vin_alias))
    shutil.copyfile(HERE / 'vendor_feedback.py', target / 'vendor_feedback.py')
    hashes = {}
    for name in ('ros_robot_controller_node.py', 'ros_robot_controller_sdk.py', 'vendor_feedback.py'):
        hashes[name] = hashlib.sha256((target / name).read_bytes()).hexdigest()
    manifest = dict(original_node_sha256=NODE_SHA, original_sdk_sha256=SDK_SHA,
                    candidate_files=hashes, feedback_default_enabled=False,
                    baseline_files=baseline_hashes, vendor_package=str(vendor_package))
    (output_src.parent / 'candidate_manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return manifest


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--vendor-package', required=True)
    parser.add_argument('--output-src', required=True)
    parser.add_argument('--vin-alias', action='store_true',
                        help='Build an isolated voltage diagnostic candidate')
    args = parser.parse_args()
    print(json.dumps(build(args.vendor_package, args.output_src, vin_alias=args.vin_alias), indent=2))


if __name__ == '__main__':
    main()
