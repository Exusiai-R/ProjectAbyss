#!/usr/bin/env python3
import argparse
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import yaml


HEADER_RX = bytes([0xA5, 0x5A])
HEADER_TX = (0x5A, 0xA5)
TAIL_TX = 0xBB
PACK_FMT = '<BB9HBB'
NEUTRAL_PWM = 1500
MOTOR_COUNT = 6
EXTRA_PWM_COUNT = 3
PWM_KEYS = ('m1', 'm2', 'm3', 'm4', 'm5', 'm6')
EXTRA_KEYS = ('extra1', 'extra2', 'extra3')


@dataclass(frozen=True)
class PwmCommand:
    pwm: tuple
    extra_pwm: tuple
    claw_state: int


def build_pwm_packet(pwm_values, extra_pwm_values=None, claw_state=0):
    pwm_values = list(pwm_values)
    if len(pwm_values) != MOTOR_COUNT:
        raise ValueError('pwm_values must contain exactly 6 values')
    if extra_pwm_values is None:
        extra_pwm_values = [NEUTRAL_PWM] * EXTRA_PWM_COUNT
    extra_pwm_values = list(extra_pwm_values)
    if len(extra_pwm_values) != EXTRA_PWM_COUNT:
        raise ValueError('extra_pwm_values must contain exactly 3 values')

    values = pwm_values + extra_pwm_values
    for value in values:
        if not 0 <= int(value) <= 65535:
            raise ValueError('PWM values must fit uint16')
    if not 0 <= int(claw_state) <= 255:
        raise ValueError('claw_state must fit uint8')

    return struct.pack(
        PACK_FMT,
        HEADER_TX[0],
        HEADER_TX[1],
        *[int(value) for value in values],
        int(claw_state),
        TAIL_TX,
    )


def default_config_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('abyss_thruster_test')) / 'config' / 'pwm_sequence.yaml'
    except Exception:
        return Path(__file__).resolve().parents[1] / 'config' / 'pwm_sequence.yaml'


def as_int(value, field):
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{field} must be an integer') from exc


def as_float(value, field):
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{field} must be a number') from exc


def normalize_pwm_values(raw, keys, count, neutral, field):
    if raw is None:
        return [neutral] * count
    if isinstance(raw, dict):
        values = [neutral] * count
        for index, key in enumerate(keys):
            if key in raw:
                values[index] = as_int(raw[key], f'{field}.{key}')
        return values
    if isinstance(raw, (list, tuple)):
        if len(raw) != count:
            raise ValueError(f'{field} must contain exactly {count} values')
        return [as_int(value, f'{field}[{index}]') for index, value in enumerate(raw)]
    raise ValueError(f'{field} must be a list or mapping')


def validate_range(values, low, high, field):
    for index, value in enumerate(values):
        if value < low or value > high:
            raise ValueError(f'{field}[{index}]={value} is outside {low}..{high}')


def load_pwm_config(path):
    path = Path(path)
    with path.open('r', encoding='utf-8') as stream:
        data = yaml.safe_load(stream) or {}
    if not isinstance(data, dict):
        raise ValueError('YAML root must be a mapping')

    neutral = as_int(data.get('neutral_pwm', NEUTRAL_PWM), 'neutral_pwm')
    horizontal_neutral = as_int(
        data.get('horizontal_neutral_pwm', neutral),
        'horizontal_neutral_pwm',
    )
    motor_pwm_min = as_int(data.get('motor_pwm_min', 1000), 'motor_pwm_min')
    motor_pwm_max = as_int(data.get('motor_pwm_max', 2000), 'motor_pwm_max')
    extra_pwm_min = as_int(data.get('extra_pwm_min', 500), 'extra_pwm_min')
    extra_pwm_max = as_int(data.get('extra_pwm_max', 2500), 'extra_pwm_max')
    send_rate_hz = as_float(data.get('send_rate_hz', 20.0), 'send_rate_hz')
    neutral_count = as_int(data.get('neutral_count', 10), 'neutral_count')
    neutral_delay = as_float(data.get('neutral_delay', 0.02), 'neutral_delay')
    require_arm = bool(data.get('require_arm', True))

    if motor_pwm_min > neutral or motor_pwm_max < neutral:
        raise ValueError('motor PWM range must contain neutral_pwm')
    if horizontal_neutral < motor_pwm_min or horizontal_neutral > motor_pwm_max:
        raise ValueError('horizontal_neutral_pwm must be within motor PWM range')
    if extra_pwm_min > neutral or extra_pwm_max < neutral:
        raise ValueError('extra PWM range must contain neutral_pwm')
    if send_rate_hz <= 0.0:
        raise ValueError('send_rate_hz must be > 0')

    pwm = normalize_pwm_values(data.get('pwm'), PWM_KEYS, MOTOR_COUNT, neutral, 'pwm')
    extra_pwm = normalize_pwm_values(data.get('extra_pwm'), EXTRA_KEYS, EXTRA_PWM_COUNT, neutral, 'extra_pwm')
    validate_range(pwm, motor_pwm_min, motor_pwm_max, 'pwm')
    validate_range(extra_pwm, extra_pwm_min, extra_pwm_max, 'extra_pwm')

    return {
        'bind_host': str(data.get('bind_host', '0.0.0.0')),
        'port': as_int(data.get('port', 8888), 'port'),
        'heartbeat_timeout': data.get('heartbeat_timeout', None),
        'neutral_pwm': neutral,
        'horizontal_neutral_pwm': horizontal_neutral,
        'neutral_count': max(1, neutral_count),
        'neutral_delay': max(0.0, neutral_delay),
        'send_rate_hz': send_rate_hz,
        'require_arm': require_arm,
        'command': PwmCommand(
            pwm=tuple(pwm),
            extra_pwm=tuple(extra_pwm),
            claw_state=as_int(data.get('claw_state', 0), 'claw_state'),
        ),
    }


class ThrusterUdpLink:
    def __init__(self, host, port, dry_run=False):
        self.host = host
        self.port = int(port)
        self.dry_run = dry_run
        self.sock = None
        self.target_addr = None

    def open(self):
        if self.dry_run:
            print('[dry-run] UDP socket disabled.')
            return

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind((self.host, self.port))
        except OSError as exc:
            self.sock.close()
            self.sock = None
            raise RuntimeError(
                f'Cannot bind UDP {self.host}:{self.port}. '
                'Stop abyss_udp_driver or any process using this port first.'
            ) from exc
        self.sock.settimeout(0.5)

    def close(self):
        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def wait_for_heartbeat(self, timeout=None):
        if self.dry_run:
            self.target_addr = ('dry-run', self.port)
            print('[dry-run] Pretending lower controller is locked.')
            return self.target_addr

        print('Waiting for lower-controller telemetry frame 0xA5 0x5A...')
        start = time.monotonic()
        while True:
            if timeout is not None and time.monotonic() - start > timeout:
                raise TimeoutError('Timed out waiting for lower-controller telemetry.')
            try:
                data, addr = self.sock.recvfrom(1024)
            except socket.timeout:
                continue
            if len(data) >= 2 and data[:2] == HEADER_RX:
                self.target_addr = addr
                print(f'Locked lower controller at {addr[0]}:{addr[1]}')
                return addr

    def send_pwm(self, command):
        packet = build_pwm_packet(command.pwm, command.extra_pwm, command.claw_state)
        if self.dry_run:
            _ = packet
            return True
        if self.target_addr is None:
            raise RuntimeError('No lower-controller address locked yet.')
        self.sock.sendto(packet, self.target_addr)
        return True


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description='Send one YAML-defined PWM command to the lower controller.')
    parser.add_argument('--config', default=str(default_config_path()), help='YAML PWM file.')
    parser.add_argument('--dry-run', action='store_true', help='Print the PWM command and exit.')
    parser.add_argument('--yes', action='store_true', help='Skip ARM prompt when YAML require_arm is true.')
    parser.add_argument('--bind-host', default=None, help='Override YAML bind_host.')
    parser.add_argument('--port', type=int, default=None, help='Override YAML port.')
    parser.add_argument('--heartbeat-timeout', type=float, default=None, help='Override YAML heartbeat timeout.')
    return parser.parse_args(argv)


def neutral_command(horizontal_neutral, neutral):
    return PwmCommand(
        pwm=tuple([horizontal_neutral, horizontal_neutral, neutral, neutral, neutral, neutral]),
        extra_pwm=tuple([neutral] * EXTRA_PWM_COUNT),
        claw_state=0,
    )


def send_neutral_burst(link, horizontal_neutral, neutral, count, delay):
    command = neutral_command(horizontal_neutral, neutral)
    for _ in range(max(1, int(count))):
        link.send_pwm(command)
        if not getattr(link, 'dry_run', False):
            time.sleep(max(0.0, delay))


def require_arm_if_needed(config, skip_prompt):
    if not config['require_arm'] or skip_prompt:
        return
    answer = input('Type ARM to send PWM from YAML: ').strip()
    if answer != 'ARM':
        raise RuntimeError('ARM not confirmed; canceled.')


def send_command_loop(link, command, send_rate_hz):
    if getattr(link, 'dry_run', False):
        link.send_pwm(command)
        print(f'[dry-run] pwm={list(command.pwm)} extra={list(command.extra_pwm)} claw={command.claw_state}')
        return

    interval = 1.0 / send_rate_hz
    while True:
        link.send_pwm(command)
        time.sleep(interval)


def main(argv=None):
    args = parse_args(argv)
    try:
        config = load_pwm_config(args.config)
        if args.bind_host is not None:
            config['bind_host'] = args.bind_host
        if args.port is not None:
            config['port'] = args.port
        if args.heartbeat_timeout is not None:
            config['heartbeat_timeout'] = args.heartbeat_timeout

        link = ThrusterUdpLink(config['bind_host'], config['port'], dry_run=args.dry_run)
        try:
            link.open()
            link.wait_for_heartbeat(config['heartbeat_timeout'])
            command = config['command']
            print(f'Loaded PWM from {args.config}: pwm={list(command.pwm)} extra={list(command.extra_pwm)}')
            require_arm_if_needed(config, args.yes)
            print('Sending PWM continuously. Press Ctrl+C to stop and return neutral.')
            send_command_loop(link, command, config['send_rate_hz'])
        except KeyboardInterrupt:
            print('\nInterrupted. Sending neutral PWM burst...')
        finally:
            try:
                send_neutral_burst(
                    link,
                    config['horizontal_neutral_pwm'],
                    config['neutral_pwm'],
                    config['neutral_count'],
                    config['neutral_delay'],
                )
            except Exception as exc:
                print(f'Neutral burst failed during shutdown: {exc}', file=sys.stderr)
            link.close()
    except Exception as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == '__main__':
    main()
