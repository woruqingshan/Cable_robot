import struct
import threading
import os
import time
import unittest

from vendor_feedback import ContinuousVendorFeedback, VendorBusTransactions, SERVO_IDS


class FakeBoard:
    def __init__(self):
        self.servo_read_lock = threading.Lock()
        self.feedback_transactions = None
        self.on_query = None
        self.queries = []
        self._last_feedback_tx_hex = None
        self.receiver_error = None

    def buf_write(self, function, data):
        assert function == 5
        command, servo_id = data
        self.queries.append(servo_id)
        self._last_feedback_tx_hex = f'aa55050205{servo_id:02x}00'
        if self.on_query:
            self.on_query(servo_id, command)


def reply(tx, servo_id, pulse=500, command=5, status=0):
    payload = struct.pack('<BBbh', servo_id, command, status, pulse)
    tx.receive(payload, b'\xaa\x55\x05\x05' + payload + b'\x00')


def fixture(timeout_s=0.01):
    board = FakeBoard()
    tx = VendorBusTransactions(board, timeout_s=timeout_s)
    board.feedback_transactions = tx
    return board, tx


def test_complete_group_and_contract():
    board, tx = fixture()
    board.on_query = lambda servo_id, command: reply(tx, servo_id, 500 + servo_id)
    collector = ContinuousVendorFeedback(tx, hz=10)
    report = collector.tick()
    assert report['complete'] is True
    assert [r['servo_id'] for r in report['channels']] == list(SERVO_IDS)
    assert [r['raw_pulse'] for r in report['channels']] == [501, 502, 503, 504, 505, 510]
    assert all(r['outer_frame_validated'] and r['source_type'] == 'unknown' for r in report['channels'])
    assert collector.snapshot()['valid'] is True


def test_single_timeout_does_not_stop_other_ids_or_next_cycle():
    board, tx = fixture()
    board.on_query = lambda servo_id, command: None if servo_id == 3 else reply(tx, servo_id)
    collector = ContinuousVendorFeedback(tx, hz=10)
    report = collector.tick()
    assert report['complete'] is False
    assert report['channels'][2]['error'] == 'READ_TIMEOUT'
    assert board.queries == list(SERVO_IDS)
    assert collector.stop_event.is_set() is False
    board.on_query = lambda servo_id, command: reply(tx, servo_id)
    second = collector.tick()
    assert second['channels'][2]['error'] == 'UNCERTAIN_REPLY_DISCARDED'
    assert 3 not in collector.last_valid
    assert collector.tick()['complete'] is True
    assert collector.snapshot()['valid'] is True


def test_repeated_timeouts_keep_collecting_without_old_value_promotion():
    board, tx = fixture()
    board.on_query = lambda servo_id, command: reply(tx, servo_id)
    collector = ContinuousVendorFeedback(tx, hz=10)
    assert collector.tick()['complete']
    prior = collector.last_valid[2].copy()
    board.on_query = lambda servo_id, command: None if servo_id == 2 else reply(tx, servo_id)
    for _ in range(4):
        report = collector.tick()
        assert report['complete'] is False
        assert collector.stop_event.is_set() is False
        assert report['channels'][1]['raw_pulse'] is None
        assert report['channels'][3]['raw_pulse'] == 500
        assert collector.last_valid[2] == prior
    assert collector.stats['cycles'] == 5
    assert collector.snapshot()['valid'] is False


def test_wrong_reply_and_crc_are_recorded_but_not_accepted():
    board, tx = fixture()
    def wrong(servo_id, command):
        reply(tx, 10 if servo_id == 1 else servo_id)
        if servo_id == 1:
            tx.receive_crc_error(b'\xaa\x55\x05\x05\x01\x00')
    board.on_query = wrong
    result = tx.query(1, 5)
    assert result['error'] == 'READ_TIMEOUT'
    assert any(e['error'] == 'REPLY_KEY_MISMATCH' for e in result['events'])
    assert any(e['error'] == 'OUTER_CRC_ERROR' for e in result['events'])
    assert tx.crc_errors == 1


def test_unbounded_repeat_does_not_latch_collector():
    board, tx = fixture()
    board.on_query = lambda servo_id, command: None
    collector = ContinuousVendorFeedback(tx, hz=10)
    first_sequence = collector.sequence
    for _ in range(5):
        assert collector.tick()['complete'] is False
    assert collector.sequence == first_sequence + 5
    assert len(board.queries) == 30
    assert not collector.stop_event.is_set()


def test_slow_ros_consumer_drops_old_reports_without_stopping_collection():
    board, tx = fixture()
    board.on_query = lambda servo_id, command: reply(tx, servo_id)
    collector = ContinuousVendorFeedback(tx, hz=10)
    for _ in range(25):
        assert collector.tick()['complete'] is True
    assert collector.output.qsize() == 20
    assert collector.stats['dropped'] == 5
    assert collector.stop_event.is_set() is False


def test_send_failure_is_bounded_and_later_round_can_recover():
    board, tx = fixture()
    def fail(servo_id, command):
        raise OSError('serial unavailable')
    board.on_query = fail
    collector = ContinuousVendorFeedback(tx, hz=10)
    report = collector.tick()
    assert all(r['error'] == 'SEND_FAILED' for r in report['channels'])
    board.on_query = lambda servo_id, command: reply(tx, servo_id)
    assert collector.tick()['complete'] is True


def test_other_bus_read_uses_same_lock_and_matches_command():
    board, tx = fixture()
    board.on_query = lambda servo_id, command: reply(tx, servo_id, pulse=200, command=command)
    result = tx.query(1, 0x07)
    assert result['error'] is None
    assert result['raw_pulse'] is None


def test_receiver_failure_rejects_new_queries_without_sending():
    board, tx = fixture()
    board.receiver_error = 'SerialException'
    result = tx.query(1, 5)
    assert result['error'] == 'RECEIVER_UNAVAILABLE'
    assert board.queries == []


def test_existing_state_provider_and_handeye_contract():
    config = os.environ.get('JETROVER_VENDOR_CONFIG')
    if not config:
        raise unittest.SkipTest('vendor configuration not supplied')
    from cable_robot_vla.robot_state_provider import RobotStateProvider
    from handeye_calibration.collector import check_feedback
    board, tx = fixture()
    board.on_query = lambda servo_id, command: reply(tx, servo_id, 500)
    collector = ContinuousVendorFeedback(tx, hz=10)
    reports = [collector.tick() for _ in range(10)]
    provider = RobotStateProvider()
    provider.configure_raw_conversion(config)
    converted = provider.offer_diagnostic_report(reports[-1])
    assert converted['raw_pulses'] == [500] * 6
    now = time.monotonic_ns()
    history = [dict(data=report, received_ns=now - 900_000_000 + index * 100_000_000)
               for index, report in enumerate(reports)]
    status = dict(data=dict(collector_state='RUNNING', motion_error=None,
                            gate=dict(error=None), feedback=dict(valid=True),
                            source_type='unknown', physical_calibrated=False),
                  received_ns=now)
    selected, quality = check_feedback(status, history, now)
    assert selected['sequence'] == reports[-1]['sequence']
    assert quality['group_count'] == 10
