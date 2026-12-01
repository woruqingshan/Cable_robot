"""Manual Teach syntax for the research driver's local, authorized Motion API."""
import argparse
import json
from pathlib import Path
import time

from .general_motion import CONFIRMATION, IDS, MotionRejected
from .motion_socket import request
from .teach_commands import parse_duration, parse_jog, parse_set_command, parse_step

DEFAULT_SOCKET = Path('/home/ubuntu/zsy_projects/runtime/motion_api/driver.sock')
TERMINAL = {'REPORTED', 'FAILED', 'STOP_SENT', 'STOP_FAILED', 'CANCELLED', 'REJECTED'}


def wait_for_command(path, command_id, timeout_s):
    deadline = time.monotonic() + timeout_s
    last_state = None
    while time.monotonic() < deadline:
        result = request(path, 'status', command_id=command_id)
        command = result['command']
        if command['state'] != last_state:
            last_state = command['state']
            print(f"{command_id}: {last_state}")
        if last_state in TERMINAL:
            actual = result['actual_pulses']
            print('actual six Pulse:', actual)
            print('target minus actual:', {key: target - actual[key]
                  for key, target in command['targets'].items()} if actual else None)
            if command.get('failure'):print('reason:', command['failure'])
            return result
        time.sleep(.1)
    print('Local wait timed out; requesting STOP.')
    request(path, 'stop')
    return request(path, 'status', command_id=command_id)


def run(path, *, wait_timeout_s=15):
    try:
        startup = request(path, 'status')
    except (FileNotFoundError, ConnectionRefusedError):
        print(f'DRIVER_NOT_RUNNING: Motion API socket unavailable: {path}')
        return 2
    except (OSError, MotionRejected, ValueError) as exc:
        print(f'DRIVER_NOT_READY: Motion API status failed: {exc}')
        return 2
    token = None
    step = 10
    duration = .4
    print('JetRover Motion Console')
    print('Driver: READY')
    print('Real feedback:', 'VALID' if startup['feedback_valid'] else 'INVALID')
    print('Joints:', list(IDS))
    print('Actual pulses:', startup['actual_pulses'])
    print('Research Teach CLI. Default: NO MOTION AUTHORIZATION.')
    print('AUTH, SET 1 p1 2 p2 3 p3 4 p4 5 p5 10 p10, 1+/1-..5+/5-, G+/G-, STEP n, DUR s, P, STOP, Q')
    print('P reads real six-Pulse feedback; SET and Jog report actual Pulse and target difference after DUR.')
    try:
        while True:
            line = input('teach-real> ').strip().upper()
            if not line:continue
            if line == 'Q':break
            try:
                if line == 'AUTH':
                    reference = input('on-site authorization reference> ').strip()
                    confirmation = input('type exactly "' + CONFIRMATION + '" > ').strip()
                    result = request(path, 'authorize', reference=reference,
                                     confirmation=confirmation, ttl_s=120)
                    token = result['token']
                    print('AUTHORIZED until monotonic ns', result['expires_monotonic_ns'],
                          'remaining commands', result['remaining'])
                elif line == 'STOP':
                    token = None
                    print(json.dumps(request(path, 'stop'), indent=2))
                elif line == 'P':
                    status = request(path, 'status')
                    print('feedback valid:', status['feedback_valid'], 'six actual Pulse:', status['actual_pulses'])
                    command = status['command']
                    if command and status['actual_pulses']:
                        print('target minus actual:', {key: target - status['actual_pulses'][key]
                              for key, target in command['targets'].items()})
                    print('fault:', status['fault'], 'command:', command)
                elif line.startswith('STEP '):
                    step = parse_step(line)
                    print('STEP', step)
                elif line.startswith('DUR '):
                    duration = parse_duration(line)
                    print('DUR', duration)
                elif line.startswith('SET '):
                    if not token:raise MotionRejected('AUTH_REQUIRED_BEFORE_SET')
                    targets = parse_set_command(line)
                    command = request(path, 'move', token=token,
                                      targets={str(i): targets[i] for i in IDS}, duration_s=duration)
                    print('ACCEPTED:', command['command_id'])
                    wait_for_command(path, command['command_id'], wait_timeout_s)
                elif (jog := parse_jog(line)):
                    if not token:raise MotionRejected('AUTH_REQUIRED_BEFORE_JOG')
                    status = request(path, 'status')
                    if not status['feedback_valid'] or not status['actual_pulses']:
                        raise MotionRejected('FRESH_REAL_FEEDBACK_REQUIRED_FOR_JOG')
                    servo_id, sign = jog
                    target = status['actual_pulses'][str(servo_id)] + sign * step
                    command = request(path, 'move', token=token,
                                      targets={str(servo_id): target}, duration_s=duration)
                    print('ACCEPTED:', command['command_id'])
                    wait_for_command(path, command['command_id'], wait_timeout_s)
                else:
                    print('Unknown command. Use AUTH, SET, Jog, STEP, DUR, P, STOP or Q.')
            except (MotionRejected, OSError, ValueError) as exc:
                print('REJECTED:', exc)
    finally:
        if token:
            try:request(path, 'revoke', token=token)
            except (MotionRejected, OSError):
                print('Could not confirm revocation; inspect driver status and use STOP.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--socket', type=Path, default=DEFAULT_SOCKET)
    parser.add_argument('--wait-timeout-s', type=float, default=15.)
    args = parser.parse_args(argv)
    if not 1 <= args.wait_timeout_s <= 30:
        parser.error('wait timeout must be 1..30 s')
    return run(args.socket, wait_timeout_s=args.wait_timeout_s)


if __name__ == '__main__':raise SystemExit(main())
