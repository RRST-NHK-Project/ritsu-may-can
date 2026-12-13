"""robot.yaml とファームの config.hpp で、二重に書いている値が食い違っていないか。"""
import os
import re

from conftest import FIRMWARE, shipped


def _source(name='config.hpp'):
    with open(os.path.join(FIRMWARE, 'src', name), encoding='utf-8') as f:
        return f.read()


def _table(name):
    return re.search(rf'#define {name} \{{.*?^\}}', _source(), re.S | re.M).group(0)


def _define(name):
    return float(re.search(rf'^#define {name} ([\d.]+)f?\b', _source(), re.M).group(1))


def test_device_id_and_motors():
    y = shipped()
    assert y['device_id'] == _define('BASE_DEVICE_ID')      # env:base
    assert y['hand_device_id'] == _define('HAND_DEVICE_ID')  # env:hand
    fw = [float(v) for v in re.findall(r'\{0x\w+, 0x\w+, ([\d.]+)f\}', _table('DAMIAO_MOTORS'))]
    assert {a['damiao']: a['fw_max_vel'] for a in y['axes'].values() if 'damiao' in a} == dict(enumerate(fw, 1))


def test_servos():
    rows = re.findall(r'\{(\d+), (\d+), ([\d.]+)f, ([\d.]+)f, ([\d.]+)f, ([\d.]+)f\}', _table('PWM_SERVOS'))
    fw = {i: (float(lo), float(hi), float(speed)) for i, (_, _, _, lo, hi, speed) in enumerate(rows, 1)}
    for a in shipped()['axes'].values():
        if 'servo' in a:
            lo, hi, speed = fw[a['servo']]
            assert a['fw_max_vel'] == speed
            assert lo <= a['center'] + min(a['range']) and a['center'] + max(a['range']) <= hi  # unit が deg の時


def test_dc_voltage():
    for a in shipped()['axes'].values():
        if 'dc' in a:
            assert a['fw_max_volt'] * 1000 == _define('DC_MAX_MV')


def test_dc_slew():
    # 電圧の変わり方の上限。PC [V/s] とファーム [mV/ms] は同じ数になる。robot.yaml に書かなければ 30
    for a in shipped()['axes'].values():
        if 'dc' in a:
            assert a.get('slew', 30.0) == _define('DC_SLEW_MV_PER_MS')


def test_whoami_ids():
    from ritsumaycan_control import whoami
    assert (whoami.BASE_ID, whoami.HAND_ID) == (_define('BASE_DEVICE_ID'), _define('HAND_DEVICE_ID'))
