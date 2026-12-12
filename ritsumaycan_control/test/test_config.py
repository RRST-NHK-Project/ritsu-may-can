import math

import pytest
from conftest import ROBOT_YAML

from ritsumaycan_control import config


def test_shipped_yaml_is_valid():
    cfg = config.load(ROBOT_YAML)
    assert set(cfg.modes) == {'chosei', 'ude', 'taiken', 'jitsuen'}
    assert [a.kind for a in cfg.axes.values()] == ['damiao', 'damiao', 'servo', 'servo', 'dc', 'dc']
    assert [cfg.board_of(a) for a in cfg.axes.values()] == [211, 211, 212, 212, 212, 212]


def _set(d, path, value):
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = value


AX, ST = ['axes'], ['sequences', 'pick', 'steps']


@pytest.mark.parametrize('path, value, word', [
    (AX + ['r', 'max_vel'], -1.0, 'max_vel'),
    (AX + ['r', 'max_vel'], math.nan, 'max_vel'),
    (AX + ['r', 'max_vel'], 13.5, 'max_vel'),            # ファームの上限（13 rad/s）より速い
    (AX + ['theta', 'pos_ratio'], 0.5, 'pos_ratio'),      # 1 より小さい（返事が出力軸より遅いことはない）
    (AX + ['theta', 'pos_ratio'], 'x', 'pos_ratio'),
    (['hand_device_id'], 256, 'hand_device_id'),
    (['hand_device_id'], '212', 'hand_device_id'),
    (AX + ['hand', 'max_vel'], 200, 'max_vel'),          # 同じ。PWM_SERVOS の速さは180度/秒
    (AX + ['r', 'max_acc'], 0, 'max_acc'),
    (AX + ['r', 'unit'], 'cm', 'unit'),
    (AX + ['r', 'per_turn'], 0, 'per_turn'),
    (AX + ['r', 'range'], [1.0, -1.0], 'range'),
    (AX + ['r', 'damiao'], 2, 'damiao'),                 # theta と同じ番号
    (AX + ['r', 'servo'], 1, 'どれか1つ'),
    (AX + ['hand', 'servo'], 3, 'servo'),                # SERVO3 は無い
    (AX + ['hand', 'center'], 400, 'center'),
    (AX + ['hand', 'start'], 120, 'start'),              # range の外
    (AX + ['right_arm', 'max_volt'], 5.0, 'max_volt'),   # ファームの上限 4.5V より高い
    (AX + ['right_arm', 'dc'], 2, 'dc'),                 # left_arm と同じコネクタ
    (AX + ['right_arm', 'range'], [0, 1], 'range'),      # DC に範囲は無い
    (AX + ['r', 'invert'], 'yes', 'invert'),
    (AX + ['r', 'max_bel'], 10, 'max_bel'),              # 書き間違い
    (['controls', 'kihon', 'hold', 'options'], {'z': 1}, 'options'),   # 停止ボタンは割り当て不可
    (['controls', 'kihon', 'hold', 'triangle'], {'z': 1}, 'triangle'),  # toggle と重なる
    (['controls', 'kihon', 'sticks', 'left_x'], {'zz': 1}, 'zz'),
    (['controls', 'kihon', 'sticks', 'left_x'], {'z': 2}, 'left_x'),
    (['controls', 'kihon', 'toggle', 'triangle'], [{'hand': 5}], '2つ以上'),
    (['controls', 'kihon', 'toggle', 'triangle'], [{'hand': 5}, {'r': 0}], '同じ軸'),
    (['controls', 'kihon', 'toggle', 'triangle'], [{'right_arm': 1}, {'right_arm': 0}], 'DC'),
    (['controls', 'kihon', 'hold', 'square'], {'z': 1}, 'square'),      # 半自動のボタンと重なる
    (['modes', 'taiken', 'controls'], 'nothing', 'controls'),
    (['modes', 'taiken', 'sequences'], ['nothing'], 'nothing'),
    (['modes', 'taiken', 'speed'], 1.5, 'speed'),
    (ST + [0, 'move', 'r'], 2.0, 'move.r'),              # 可動範囲の外
    (ST + [0, 'move', 'hand'], 100, 'move.hand'),
    (ST + [0, 'move', 'right_arm'], 1, 'DC'),
    (ST + [0, 'speed'], 1.5, 'speed'),
    (ST + [2, 'dc', 'right_arm'], 3.0, 'dc.right_arm'),  # max_volt より高い
    (ST + [2, 'dc'], {'hand': 1}, 'DC モータではありません'),
    (ST + [2, 'sec'], 10, 'sec'),
    (ST + [1, 'move'], {'r': 0}, 'どれか1つ'),
])
def test_bad_value_is_rejected_with_its_name(raw, path, value, word):
    config.parse(raw)  # 変える前は正しい
    _set(raw, path, value)
    with pytest.raises(config.ConfigError, match=word):
        config.parse(raw)


def test_units_are_converted_by_per_turn():
    """歯数から: θ はモータ1回転で120度、r は約94mm。"""
    a = config.load(ROBOT_YAML).axes
    assert (a['theta'].kind, a['theta'].number, a['r'].number) == ('damiao', 2, 1)
    assert a['theta'].per_rad * 2 * math.pi == pytest.approx(360 * 20 / 60)
    assert a['r'].per_rad == pytest.approx(30 / 2, abs=0.02)          # 歯車のピッチ円の半径 15mm
    assert a['theta'].max_vel == pytest.approx(math.radians(45) * 3)
    assert a['r'].range == pytest.approx((-20.0, 20.0), rel=0.002)
    assert a['hand'].center == pytest.approx(math.radians(135)) and a['hand'].max_vel == pytest.approx(math.radians(60))
    assert a['right_arm'].max_vel == 2.0 and a['right_arm'].range is None
