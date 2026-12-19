"""Offline regression checks against the exact audited vendor source."""
import ast
import importlib.util
import os
from pathlib import Path
import queue
import struct
import sys
import tempfile
import threading
import time
import types
import unittest

from build_candidate import NODE_SHA, SDK_SHA, patch_node, patch_sdk
from vendor_feedback import VendorBusTransactions


def source():
    root = os.environ.get('JETROVER_VENDOR_SOURCE_ROOT')
    if not root:
        raise unittest.SkipTest('vendor source required for exact-source checks')
    return Path(root)


def function_source(tree, cls, method):
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == cls:
            for item in node.body:
                if isinstance(item, ast.FunctionDef) and item.name == method:
                    return ast.dump(item, include_attributes=False)
    raise AssertionError((cls, method))


def test_baseline_hash_and_vendor_control_unchanged():
    import hashlib
    root = source()
    node = (root / 'ros_robot_controller_node.py').read_bytes()
    sdk = (root / 'ros_robot_controller_sdk.py').read_bytes()
    assert hashlib.sha256(node).hexdigest() == NODE_SHA
    assert hashlib.sha256(sdk).hexdigest() == SDK_SHA
    old_node, new_node = ast.parse(node), ast.parse(patch_node(node.decode()))
    old_sdk, new_sdk = ast.parse(sdk), ast.parse(patch_sdk(sdk.decode()))
    for method in ('set_bus_servo_position', 'set_bus_servo_state', 'set_motor_state',
                   'set_pwm_servo_state', 'get_bus_servo_state'):
        assert function_source(old_node, 'RosRobotController', method) == function_source(
            new_node, 'RosRobotController', method)
    for method in ('bus_servo_set_position', 'bus_servo_stop', 'bus_servo_enable_torque',
                   'set_motor_speed', 'pwm_servo_set_position'):
        assert function_source(old_sdk, 'Board', method) == function_source(new_sdk, 'Board', method)


def test_read_only_trial_has_no_actuator_subscribers_or_startup_writes():
    patched = patch_node((source() / 'ros_robot_controller_node.py').read_text())
    assert "self.read_only_trial = os.environ.get('IDC_VENDOR_FEEDBACK_READ_ONLY_TRIAL'" in patched
    assert ('if not self.read_only_trial:\n'
            '            self.board.pwm_servo_set_offset(1, 0)\n'
            '            self.board.set_motor_speed(') in patched
    assert ('if not self.read_only_trial:\n'
            "            self.create_subscription(LedState, '~/set_led'") in patched
    assert ('if not node.read_only_trial:\n'
            '            node.board.set_motor_speed(') in patched


def test_patched_sdk_reads_and_preserves_control_frame():
    root = source()
    class FakeSerial:
        def __init__(self, *args, **kwargs):
            self.rx = queue.Queue()
            self.writes = []
            self.write_timeout = None
            self.rts = self.dtr = False
            self.active = 0
            self.overlap = False
            self.guard = threading.Lock()
            self.corrupt_next_reply = False

        def setPort(self, device):
            self.device = device

        def open(self):
            pass

        def close(self):
            pass

        def read(self):
            try:
                return bytes([self.rx.get(timeout=0.1)])
            except queue.Empty:
                return b''

        def write(self, data):
            with self.guard:
                self.active += 1
                self.overlap |= self.active > 1
            try:
                time.sleep(0.0005)
                frame = bytes(data)
                self.writes.append(frame)
                if frame[2] == 5 and frame[4] == 5 and len(frame) == 7:
                    servo_id = frame[5]
                    payload = struct.pack('<BBbh', servo_id, 5, 0, 500 + servo_id)
                    reply = bytes([0xAA, 0x55, 5, len(payload)]) + payload
                    reply += bytes([module.checksum_crc8(reply[2:])])
                    if self.corrupt_next_reply:
                        reply = reply[:-1] + bytes([reply[-1] ^ 0xFF])
                        self.corrupt_next_reply = False
                    for byte in reply:
                        self.rx.put(byte)
                return len(frame)
            finally:
                with self.guard:
                    self.active -= 1

    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'patched_sdk.py'
        path.write_text(patch_sdk((root / 'ros_robot_controller_sdk.py').read_text()))
        previous = sys.modules.get('serial')
        sys.modules['serial'] = types.SimpleNamespace(Serial=FakeSerial)
        try:
            spec = importlib.util.spec_from_file_location('patched_sdk', path)
            module = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(module)
            board = module.Board()
            board.enable_reception()
            assert board.feedback_transactions is None
            board.bus_servo_set_position(2.0, [[1, 520]])
            assert len(board.port.writes) == 1
            tx = VendorBusTransactions(board, timeout_s=0.1)
            board.feedback_transactions = tx
            assert board.bus_servo_read_position(1) == [501]
            board.bus_servo_set_position(2.0, [[1, 520]])
            command = board.port.writes[-1]
            expected = bytes([0xAA, 0x55, 5, 7, 1, 0xD0, 0x07, 1, 1, 8, 2])
            assert command[:-1] == expected
            assert command[-1] == module.checksum_crc8(command[2:-1])
            assert len(board.port.writes) == 3
            board.port.corrupt_next_reply = True
            assert board.bus_servo_read_position(3) is None
            assert tx.crc_errors == 1
            assert board.bus_servo_read_position(3) is None  # uncertain reply quarantine
            assert board.bus_servo_read_position(3) == [503]
            results = []
            threads = [threading.Thread(target=lambda servo_id=i: results.append(
                board.bus_servo_read_position(servo_id))) for i in (1, 2)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join(timeout=2)
                assert not thread.is_alive()
            assert sorted(result[0] for result in results) == [501, 502]
            writers = [threading.Thread(target=lambda: [board.set_motor_speed([[1, 0]])
                for _ in range(10)]) for _ in range(2)]
            for thread in writers:
                thread.start()
            for thread in writers:
                thread.join(timeout=2)
                assert not thread.is_alive()
            assert board.port.overlap is False
        finally:
            if previous is None:
                sys.modules.pop('serial', None)
            else:
                sys.modules['serial'] = previous


def test_voltage_alias_opt_in():
    text = (source() / "ros_robot_controller_sdk.py").read_text()
    stock = patch_sdk(text)
    patched = patch_sdk(text, vin_alias=True)
    assert "def bus_servo_read_voltage(" not in stock
    assert patched.replace(
        "    def bus_servo_read_voltage(self, servo_id):\n"
        "        return self.bus_servo_read_vin(servo_id)\n\n","") == stock
    tree = ast.parse(patched)
    board = next(x for x in tree.body if isinstance(x,ast.ClassDef) and x.name=="Board")
    namespace = {}
    for method in board.body:
        if isinstance(method,ast.FunctionDef) and method.name in ("bus_servo_read_voltage","bus_servo_read_vin"):
            exec(compile(ast.Module(body=[method],type_ignores=[]),"sdk","exec"),namespace)
    mock = types.SimpleNamespace(bus_servo_read_and_unpack=lambda *args:args)
    mock.bus_servo_read_vin = lambda sid: namespace["bus_servo_read_vin"](mock,sid)
    assert namespace["bus_servo_read_voltage"](mock,4)==(4,7,"<BBbH")
