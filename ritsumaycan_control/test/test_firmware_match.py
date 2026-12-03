"""robot.yaml とファームの config.hpp で、二重に書いている値が食い違っていないか。"""
import os
import re

from conftest import FIRMWARE, shipped


def _source(name='config.hpp'):
    with open(os.path.join(FIRMWARE, 'src', name), encoding='utf-8') as f:
        return f.read()


def _table(name):
    return re.search(rf'#define {name} \{{.*?^\}}', _source(), re.S | re.M).group(0)


def test_device_id_and_motors():
    y = shipped()
    assert y['device_id'] == int(re.search(r'^#define DEVICE_ID (\d+)', _source(), re.M).group(1))
    fw = [float(v) for v in re.findall(r'\{0x\w+, 0x\w+, ([\d.]+)f\}', _table('DAMIAO_MOTORS'))]
    assert {a['damiao']: a['fw_max_vel'] for a in y['axes'].values() if 'damiao' in a} == dict(enumerate(fw, 1))


def test_servos():
    rows = re.findall(r'\{\d+,\s*(true|false),\s*\d+,\s*\d+,\s*(\d+),\s*\d+\}', _table('STS_SERVOS'))
    fw = {i: (m == 'true', int(v)) for i, (m, v) in enumerate(rows, 1)}
    assert fw == {a['servo']: (a.get('multi_turn', False), a['fw_max_vel'])
                  for a in shipped()['axes'].values() if 'servo' in a}


def test_fault_codes_are_listed_in_slots():
    from ritsumaycan_control.slots import SERVO_FAULTS
    names = re.findall(r'^\s+(STS_\w+)(?: = 0)?,', _source('sts_task.hpp'), re.M)
    assert names[0] == 'STS_OK' and set(SERVO_FAULTS) == set(range(1, len(names)))
