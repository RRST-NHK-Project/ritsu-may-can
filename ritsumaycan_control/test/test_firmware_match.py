"""robot.yaml とファームの config.hpp で、二重に書いている値が食い違っていないか。"""
import os
import re

import yaml
from conftest import FIRMWARE, ROBOT_YAML


def _config_hpp():
    with open(os.path.join(FIRMWARE, 'src', 'config.hpp'), encoding='utf-8') as f:
        return f.read()


def _define(src, name):
    return float(re.search(rf'^#define {name} ([\d.]+)f?\b', src, re.M).group(1))


def test_device_id_and_motors():
    src = _config_hpp()
    with open(ROBOT_YAML, encoding='utf-8') as f:
        y = yaml.safe_load(f)
    assert y['device_id'] == _define(src, 'DEVICE_ID')
    table = re.search(r'#define DAMIAO_MOTORS \{.*?^\}', src, re.S | re.M).group(0)
    fw = [float(v) for v in re.findall(r'\{0x\w+, 0x\w+, ([\d.]+)f\}', table)]
    assert {a['motor']: a['fw_max_vel'] for a in y['damiao'].values()} == dict(enumerate(fw, 1))


def test_servo_and_duty_are_inside_firmware_limits():
    src = _config_hpp()
    with open(ROBOT_YAML, encoding='utf-8') as f:
        y = yaml.safe_load(f)
    lo, hi = _define(src, 'SERVO_MIN_DEG'), _define(src, 'SERVO_MAX_DEG')
    assert all(lo <= v <= hi for v in y['servo']['positions'].values())
    assert all(d['duty'] * 10 <= _define(src, 'MD_MAX_DUTY') for d in y['dc'].values())
