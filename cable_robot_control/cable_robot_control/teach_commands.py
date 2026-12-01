"""Shared keyboard command parsing for vendor Teach and research motion CLI."""
import re

SERVO_IDS = (1, 2, 3, 4, 5, 10)
JOG_PATTERN = re.compile(r'([1-5]|G)([+-])')


def parse_set_command(command, *, pulse_min=0, pulse_max=1000):
    parts = command.split()[1:]
    if len(parts) != 12:
        raise RuntimeError('Usage: SET 1 500 2 765 3 15 4 220 5 500 10 500')
    pulses = {}
    try:
        for index in range(0, len(parts), 2):
            servo_id = int(parts[index])
            pulse = int(parts[index + 1])
            if servo_id in pulses:
                raise RuntimeError(f'SET contains duplicate servo id: {servo_id}')
            pulses[servo_id] = pulse
    except ValueError as exc:
        raise RuntimeError('SET expects numeric id/pulse pairs') from exc
    missing = sorted(set(SERVO_IDS) - set(pulses))
    if missing:
        raise RuntimeError(f'SET requires complete 1-5 and gripper pulses; missing id(s): {missing}')
    extra = sorted(set(pulses) - set(SERVO_IDS))
    if extra:
        raise RuntimeError(f'SET contains illegal servo id(s): {extra}')
    for servo_id, pulse in pulses.items():
        if pulse < pulse_min or pulse > pulse_max:
            raise RuntimeError(f'servo {servo_id} pulse {pulse} outside {pulse_min}..{pulse_max}')
    return pulses


def parse_jog(command):
    match = JOG_PATTERN.fullmatch(command)
    if not match:
        return None
    target, direction = match.groups()
    return (10 if target == 'G' else int(target), 1 if direction == '+' else -1)


def parse_step(command):
    try:step = int(command.split(maxsplit=1)[1])
    except (IndexError, ValueError) as exc:raise RuntimeError('Usage: STEP 10') from exc
    if not 1 <= step <= 1000:
        raise RuntimeError('Jog step must be in 1..1000 pulse.')
    return step


def parse_duration(command):
    try:duration = float(command.split(maxsplit=1)[1])
    except (IndexError, ValueError) as exc:raise RuntimeError('Usage: DUR 0.4') from exc
    if not .02 <= duration <= 5.0:
        raise RuntimeError('Jog duration must be in 0.02..5.0 seconds.')
    return duration
