"""Pure software transport and fault tests; no ROS device or serial port."""
import json
from pathlib import Path
import socket
import struct
from types import SimpleNamespace

import pytest

from cable_robot_control.feedback_motion import UnifiedFrameWriter
from cable_robot_control.general_motion import (
    CONFIRMATION, GeneralMotionController, GeneralMotionLimits, MotionRejected)
from cable_robot_control.motion_socket import MotionApiServer, request
from cable_robot_control.teach_commands import parse_jog, parse_set_command, parse_step
from cable_robot_control import teach_research_cli


class Clock:
    ns = 1_000_000_000
    def __call__(self):return self.ns
    def advance(self, seconds):self.ns += int(seconds * 1e9)


class Port:
    write_timeout = .01
    def __init__(self):self.frames=[];self.fail_stop=False
    def write(self, data):
        if self.fail_stop and data[4] == 3:return 0
        self.frames.append(bytes(data))
        return len(data)


def frame(payload):
    body = bytes([5, len(payload)]) + payload
    return b'\xaa\x55' + body + bytes([sum(body) % 256])


class Board:
    def __init__(self):
        self.port = Port()
        self._maintenance_writer = UnifiedFrameWriter(self.port, lambda b: sum(b) % 256)
        self._bounded_bus_feedback = SimpleNamespace(fault=None)
    def bus_servo_set_position(self, duration, positions):
        payload = bytes([1]) + struct.pack('<HB', int(duration * 1000), len(positions))
        payload += b''.join(struct.pack('<BH', i, p) for i, p in positions)
        self._maintenance_writer.write(frame(payload))
    def bus_servo_stop(self, ids):
        self._maintenance_writer.write(frame(bytes([3, len(ids), *ids])))


class Collector:
    def __init__(self, clock, pulses):
        self.clock=clock;self.pulses=dict(pulses);self.valid=True;self.queue=[];self.sequence=0
    def snapshot(self):
        return dict(valid=self.valid,report=self.report()) if self.valid else dict(valid=False,error='FAULT')
    def report(self):
        return dict(complete=True,sequence=self.sequence,
                    channels=[dict(servo_id=i,raw_pulse=self.pulses[i],error=None,
                                   outer_frame_validated=True,response_received_at_ns=self.clock())
                              for i in (1,2,3,4,5,10)])
    def submit(self, callback, *, stop=False):
        self.queue.insert(0,callback) if stop else self.queue.append(callback)
    def dispatch(self):self.queue.pop(0)()


@pytest.fixture
def rig(tmp_path):
    limits=GeneralMotionLimits.from_dict(json.loads((Path(__file__).parents[1]/'config/general_motion.example.json').read_text()))
    clock=Clock();board=Board()
    collector=Collector(clock,{1:500,2:760,3:20,4:220,5:500,10:500})
    evidence=[]
    motion=GeneralMotionController(collector=collector,board=board,limits=limits,
                                   evidence=evidence.append,clock_ns=clock)
    return clock,board,collector,motion,evidence


def authorize(motion):
    return motion.authorize('operator onsite fixture',CONFIRMATION,20)['token']


def test_authorization_and_hardware_range_reject_without_bus_write(rig):
    _,board,collector,motion,_=rig
    with pytest.raises(MotionRejected,match='AUTHORIZATION'):
        motion.authorize('operator', 'wrong',20)
    collector.valid=False
    with pytest.raises(MotionRejected,match='FEEDBACK'):
        authorize(motion)
    collector.valid=True
    token=authorize(motion)
    for targets,duration in [({'1':1001},.4),({'1':-1},.4),({'1':510},.01),
                             ({'9':510},.4),({'1':True},.4)]:
        with pytest.raises(MotionRejected):motion.move(token,targets,duration)
    assert not board.port.frames
    with pytest.raises(MotionRejected,match='AUTHORIZATION'):
        motion.move('not-token',{'1':510},.4)


def test_accept_send_report_and_real_feedback_error(rig):
    clock,board,collector,motion,evidence=rig
    token=authorize(motion)
    accepted=motion.move(token,{'1':520},2.0)
    assert accepted['state']=='ACCEPTED' and not board.port.frames
    collector.dispatch()
    assert motion.status()['command']['state']=='SENT'
    assert board.port.frames[0][4]==1
    clock.advance(2.05);collector.pulses[1]=516;collector.sequence+=1
    motion.on_feedback(collector.report())
    result=motion.status()
    assert result['command']['state']=='REPORTED'
    assert result['actual_pulses'][1]==516
    assert result['command']['target_error']=={1:-4}
    assert [row['event'] for row in evidence if row['event'] in ('ACCEPTED','SENT','FEEDBACK_REPORTED')]==[
        'ACCEPTED','SENT','FEEDBACK_REPORTED']
    assert len(board.port.frames)==1
    assert motion.move(token,{'2':765},.4)['state']=='ACCEPTED'


def test_20_pulse_jog_and_six_servo_set_use_existing_position_frame(rig):
    clock,board,collector,motion,_=rig
    token=authorize(motion)
    assert parse_step('STEP 20')==20
    motion.move(token,{'1':520},2.0);collector.dispatch()
    assert board.port.frames[0].hex()=='aa55050701d00701010802f0'
    clock.advance(2.05);motion.on_feedback(collector.report())
    assert motion.status()['command']['state']=='REPORTED'
    targets={str(i):p for i,p in {1:503,2:764,3:15,4:219,5:500,10:499}.items()}
    assert motion.move(token,targets,2.0)['state']=='ACCEPTED'
    collector.dispatch()
    assert board.port.frames[1][4]==1 and board.port.frames[1][7]==6


def test_unreached_target_reports_difference_without_fault_or_stop(rig):
    clock,board,collector,motion,_=rig
    token=authorize(motion)
    motion.move(token,{'1':520},2.0);collector.dispatch()
    clock.advance(2.05);collector.sequence+=1
    motion.on_feedback(collector.report())
    status=motion.status()
    assert status['command']['state']=='REPORTED'
    assert status['command']['target_error']=={1:-20}
    assert status['fault'] is None
    assert status['authorized'] is True
    assert len(board.port.frames)==1
    motion.stop();collector.dispatch()
    assert board.port.frames[-1][4]==3


def test_505_frame_matches_historical_position_command_format(rig):
    _,board,collector,motion,_=rig
    token=authorize(motion)
    motion.move(token,{'1':505},1.0);collector.dispatch()
    # The fake port uses a sum checksum; the deployed SDK uses CRC8.
    assert board.port.frames[0][:-1].hex()=='aa55050701e8030101f901'
    deployed=bytes.fromhex('aa55050701e8030101f9017c')
    assert deployed[:-1]==board.port.frames[0][:-1]
    historical=bytes.fromhex('aa55051001a00f0401f70102fc02030f0004db0080')
    assert historical[:3]==board.port.frames[0][:3]
    assert historical[4]==board.port.frames[0][4]==1
    assert historical[5:7]==(4000).to_bytes(2,'little')
    assert board.port.frames[0][5:7]==(1000).to_bytes(2,'little')
    assert historical[7]==4 and board.port.frames[0][7]==1


def test_fault_injection_stops_and_latches(rig):
    clock,board,collector,motion,evidence=rig
    token=authorize(motion)
    motion.move(token,{'1':510},.4);collector.dispatch()
    clock.advance(.05);motion.on_feedback(collector.report())
    collector.valid=False;motion.poll()
    assert motion.status()['fault']=='FEEDBACK_STALE_DURING_MOTION'
    assert motion.status()['command']['state']=='STOP_QUEUED'
    collector.dispatch()
    assert board.port.frames[-1][4]==3
    assert motion.status()['command']['state']=='STOP_SENT'
    with pytest.raises(MotionRejected,match='AUTHORIZATION'):
        motion.move(token,{'1':510},.4)
    with pytest.raises(MotionRejected,match='FAULT'):
        authorize(motion)
    assert any(row['event']=='FAULT' for row in evidence)


def test_operator_stop_revokes_and_sends_only_stop_frame(rig):
    _,board,collector,motion,_=rig
    token=authorize(motion)
    motion.move(token,{'1':510},.4);collector.dispatch()
    result=motion.stop()
    assert result['authorized'] is False
    assert result['command']['state']=='STOP_QUEUED'
    collector.dispatch()
    assert [frame[4] for frame in board.port.frames]==[1,3]
    assert motion.status()['command']['state']=='STOP_SENT'
    with pytest.raises(MotionRejected):motion.move(token,{'1':515},.4)


def test_stale_feedback_and_failed_stop_block_further_motion(rig):
    _,board,collector,motion,_=rig
    token=authorize(motion)
    motion.move(token,{'1':510},.4);collector.dispatch()
    board.port.fail_stop=True
    collector.valid=False;motion.poll()
    assert motion.status()['command']['state']=='STOP_QUEUED'
    with pytest.raises(Exception):collector.dispatch()
    assert motion.status()['command']['state']=='STOP_FAILED'
    assert 'STOP_NOT_CONFIRMED' in motion.status()['fault'] or motion.status()['fault']=='FEEDBACK_STALE_DURING_MOTION'
    with pytest.raises(MotionRejected):motion.move(token,{'1':505},.4)


def test_expiry_before_serial_send_never_writes(rig):
    clock,board,collector,motion,_=rig
    token=motion.authorize('operator',CONFIRMATION,1)['token']
    motion.move(token,{'1':510},.4)
    clock.advance(1.1)
    with pytest.raises(MotionRejected):collector.dispatch()
    assert not board.port.frames
    assert motion.status()['command']['state']=='FAILED'


def test_uncertain_delivery_attempts_stop_and_latches(rig):
    _,board,collector,motion,_=rig
    token=authorize(motion)
    original=board.bus_servo_set_position
    def write_then_fail(duration,positions):
        original(duration,positions)
        raise OSError('simulated post-write failure')
    board.bus_servo_set_position=write_then_fail
    motion.move(token,{'1':510},.4)
    with pytest.raises(OSError):collector.dispatch()
    assert board.port.frames[0][4]==1
    assert motion.status()['command']['state']=='STOP_QUEUED'
    collector.dispatch()
    assert board.port.frames[-1][4]==3
    assert motion.status()['command']['state']=='STOP_SENT'
    assert motion.status()['fault']


def test_accepted_command_expires_without_late_send(rig):
    clock,board,collector,motion,_=rig
    token=authorize(motion)
    motion.move(token,{'1':510},.4)
    clock.advance(.6);motion.poll()
    assert motion.status()['command']['state']=='FAILED'
    collector.dispatch()
    assert not board.port.frames


def test_limits_config_cannot_expand_hardware_range():
    source=json.loads((Path(__file__).parents[1]/'config/general_motion.example.json').read_text())
    source['pulse_bounds']['1']=[0,1001]
    with pytest.raises(MotionRejected,match='PULSE_BOUND'):
        GeneralMotionLimits.from_dict(source)


@pytest.mark.skipif(not hasattr(socket, 'SO_PEERCRED'), reason='Linux peer credentials required')
def test_same_uid_unix_socket_api_and_shared_teach_parser(tmp_path,rig):
    _,_,_,motion,_=rig
    directory=tmp_path/'private';directory.mkdir(mode=0o700)
    server=MotionApiServer(directory/'driver.sock',motion);server.start()
    try:
        assert request(server.path,'status')['authorized'] is False
        with pytest.raises(MotionRejected):request(server.path,'authorize',reference='x',confirmation='wrong',ttl_s=10)
        token=request(server.path,'authorize',reference='operator',confirmation=CONFIRMATION,ttl_s=10)['token']
        assert request(server.path,'status')['authorized'] is True
        assert parse_set_command('SET 1 500 2 760 3 20 4 220 5 500 10 500')[10]==500
        assert parse_jog('G-')==(10,-1)
        with pytest.raises(RuntimeError,match='duplicate'):
            parse_set_command('SET 1 500 1 501 3 20 4 220 5 500 10 500')
        assert request(server.path,'revoke',token=token)['authorized'] is False
    finally:server.close()
    assert not server.path.exists()


def test_shared_teach_parser_rejects_duplicate_and_invalid_values():
    assert parse_set_command('SET 1 500 2 760 3 20 4 220 5 500 10 500')[10]==500
    assert parse_jog('G-')==(10,-1)
    with pytest.raises(RuntimeError,match='duplicate'):
        parse_set_command('SET 1 500 1 501 3 20 4 220 5 500 10 500')


def test_teach_cli_refuses_missing_driver_before_prompt(monkeypatch, capsys, tmp_path):
    missing = Path('/tmp') / (tmp_path.name + '.sock')
    monkeypatch.setattr(teach_research_cli, 'input',
                        lambda prompt: pytest.fail('must not prompt without backend'), raising=False)
    assert teach_research_cli.run(missing) == 2
    output = capsys.readouterr().out
    assert 'DRIVER_NOT_RUNNING' in output
    assert 'Driver: READY' not in output


def test_teach_cli_shows_real_feedback_readiness(monkeypatch, capsys, tmp_path):
    actual = {str(i): 500 for i in (1, 2, 3, 4, 5, 10)}
    monkeypatch.setattr(teach_research_cli, 'request',
                        lambda path, operation, **payload: dict(feedback_valid=True, actual_pulses=actual))
    monkeypatch.setattr(teach_research_cli, 'input', lambda prompt: 'Q', raising=False)
    assert teach_research_cli.run(tmp_path / 'driver.sock') is None
    output = capsys.readouterr().out
    assert 'Driver: READY' in output
    assert 'Real feedback: VALID' in output
    assert 'Actual pulses:' in output


def test_teach_cli_reports_unreached_target_without_stop(monkeypatch, capsys):
    calls=[]
    states=iter(('SENT','REPORTED'))
    def fake_request(path, operation, **payload):
        calls.append(operation)
        assert operation=='status'
        return dict(command=dict(state=next(states),targets={'1':520},failure=None),
                    actual_pulses={'1':500,'2':760,'3':20,'4':220,'5':500,'10':500})
    monkeypatch.setattr(teach_research_cli,'request',fake_request)
    result=teach_research_cli.wait_for_command('/unused','command-id',1)
    assert result['command']['state']=='REPORTED'
    assert calls==['status','status']
    assert 'target minus actual: {\'1\': 20}' in capsys.readouterr().out
