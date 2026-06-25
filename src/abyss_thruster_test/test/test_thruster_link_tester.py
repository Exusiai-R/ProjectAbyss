import struct

import pytest
import yaml

from abyss_thruster_test.thruster_link_tester import (
    NEUTRAL_PWM,
    PACK_FMT,
    PwmCommand,
    build_pwm_packet,
    load_pwm_config,
    normalize_pwm_values,
    send_command_loop,
    send_neutral_burst,
)


def write_yaml(tmp_path, data):
    path = tmp_path / 'pwm.yaml'
    path.write_text(yaml.safe_dump(data), encoding='utf-8')
    return path


def test_pwm_packet_shape_and_order():
    pwm_values = [1501, 1502, 1503, 1504, 1505, 1506]
    packet = build_pwm_packet(pwm_values, extra_pwm_values=[1507, 1508, 1509], claw_state=3)

    assert len(packet) == struct.calcsize(PACK_FMT)
    unpacked = struct.unpack(PACK_FMT, packet)
    assert unpacked[:2] == (0x5A, 0xA5)
    assert unpacked[2:11] == tuple(pwm_values + [1507, 1508, 1509])
    assert unpacked[11:] == (3, 0xBB)


def test_normalize_pwm_accepts_list_and_mapping():
    assert normalize_pwm_values(None, ('a', 'b'), 2, 1500, 'pwm') == [1500, 1500]
    assert normalize_pwm_values([1400, 1600], ('a', 'b'), 2, 1500, 'pwm') == [1400, 1600]
    assert normalize_pwm_values({'b': 1700}, ('a', 'b'), 2, 1500, 'pwm') == [1500, 1700]


def test_load_pwm_config_parses_root_pwm(tmp_path):
    path = write_yaml(tmp_path, {
        'neutral_pwm': 1500,
        'send_rate_hz': 10.0,
        'require_arm': False,
        'pwm': {'m3': 1700, 'm6': 1300},
        'extra_pwm': {'extra2': 2100},
        'claw_state': 1,
    })

    config = load_pwm_config(path)

    assert config['send_rate_hz'] == 10.0
    assert config['require_arm'] is False
    assert config['command'] == PwmCommand(
        pwm=(1500, 1500, 1700, 1500, 1500, 1300),
        extra_pwm=(1500, 2100, 1500),
        claw_state=1,
    )


def test_load_pwm_config_rejects_out_of_range_pwm(tmp_path):
    path = write_yaml(tmp_path, {
        'motor_pwm_min': 1000,
        'motor_pwm_max': 2000,
        'pwm': [1500, 1500, 2500, 1500, 1500, 1500],
    })

    with pytest.raises(ValueError, match='outside 1000..2000'):
        load_pwm_config(path)


class FakeLink:
    dry_run = True

    def __init__(self):
        self.sent = []

    def send_pwm(self, command):
        self.sent.append(command)


def test_send_neutral_burst_uses_neutral_for_all_channels():
    link = FakeLink()

    send_neutral_burst(link, NEUTRAL_PWM, NEUTRAL_PWM, count=3, delay=0.0)

    assert link.sent == [
        PwmCommand((1500, 1500, 1500, 1500, 1500, 1500), (1500, 1500, 1500), 0),
        PwmCommand((1500, 1500, 1500, 1500, 1500, 1500), (1500, 1500, 1500), 0),
        PwmCommand((1500, 1500, 1500, 1500, 1500, 1500), (1500, 1500, 1500), 0),
    ]


def test_send_command_loop_dry_run_sends_once(capsys):
    link = FakeLink()
    command = PwmCommand(
        pwm=(1500, 1500, 1600, 1600, 1600, 1600),
        extra_pwm=(1500, 1500, 1500),
        claw_state=0,
    )

    send_command_loop(link, command, send_rate_hz=20.0)

    assert link.sent == [command]
    assert 'dry-run' in capsys.readouterr().out
