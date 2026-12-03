import math

import pytest
from conftest import ROBOT_YAML

from ritsumaycan_control import config


def test_shipped_yaml_is_valid():
    cfg = config.load(ROBOT_YAML)
    assert set(cfg.modes) == {'chosei', 'tesaki', 'taiken', 'jitsuen'}
    assert len(cfg.axes) == 10


def _set(d, path, value):
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = value


AX, ST = ['axes'], ['sequences', 'pick', 'steps']


@pytest.mark.parametrize('path, value, word', [
    (AX + ['r', 'max_vel'], -1.0, 'max_vel'),
    (AX + ['r', 'max_vel'], math.nan, 'max_vel'),
    (AX + ['r', 'max_vel'], 10.5, 'max_vel'),            # ファームの上限より速い
    (AX + ['z', 'max_vel'], 60, 'max_vel'),              # 同じ。3000 step/s は約55 mm/s
    (AX + ['r', 'max_acc'], 0, 'max_acc'),
    (AX + ['r', 'unit'], 'cm', 'unit'),
    (AX + ['r', 'per_turn'], 0, 'per_turn'),
    (AX + ['r', 'range'], [1.0, -1.0], 'range'),
    (AX + ['r', 'damiao'], 2, 'damiao'),                 # theta と同じ番号
    (AX + ['r', 'servo'], 1, 'どちらか'),
    (AX + ['z', 'servo'], 9, 'servo'),
    (AX + ['z', 'center'], 2048, 'center'),              # 多回転に center は無い
    (AX + ['wrist', 'center'], 5000, 'center'),
    (AX + ['r', 'invert'], 'yes', 'invert'),
    (AX + ['r', 'max_bel'], 10, 'max_bel'),              # 書き間違い
    (['controls', 'kantan', 'hold', 'options'], {'z': 1}, 'options'),   # 停止ボタンは割り当て不可
    (['controls', 'kantan', 'hold', 'circle'], {'z': 1}, 'circle'),     # toggle と重なる
    (['controls', 'kantan', 'sticks', 'left_x'], {'zz': 1}, 'zz'),
    (['controls', 'kantan', 'sticks', 'left_x'], {'z': 2}, 'left_x'),
    (['controls', 'kantan', 'toggle', 'circle'], [{'z': -5}], '2つ以上'),
    (['controls', 'kantan', 'toggle', 'circle'], [{'z': -5}, {'r': 0}], '同じ軸'),
    (['controls', 'kantan', 'hold', 'square'], {'z': 1}, 'square'),     # 半自動のボタンと重なる
    (['modes', 'taiken', 'controls'], 'nothing', 'controls'),
    (['modes', 'taiken', 'sequences'], ['nothing'], 'nothing'),
    (['modes', 'taiken', 'speed'], 1.5, 'speed'),
    (ST + [0, 'move', 'r'], 2.0, 'move.r'),              # 可動範囲の外
    (ST + [0, 'move', 'z'], 10, 'move.z'),
    (ST + [0, 'speed'], 1.5, 'speed'),
    (ST + [1, 'move'], {'r': 0}, 'どちらか'),
])
def test_bad_value_is_rejected_with_its_name(raw, path, value, word):
    config.parse(raw)  # 変える前は正しい
    _set(raw, path, value)
    with pytest.raises(config.ConfigError, match=word):
        config.parse(raw)


def test_units_are_converted_by_per_turn():
    """歯数から: θ はモータ1回転で120度、r は約94mm、Z は約75mm。"""
    a = config.load(ROBOT_YAML).axes
    assert (a['theta'].kind, a['theta'].number, a['r'].number) == ('damiao', 2, 1)
    assert a['theta'].per_rad * 2 * math.pi == pytest.approx(360 * 20 / 60)
    assert a['r'].per_rad == pytest.approx(30 / 2, abs=0.02)          # 歯車のピッチ円の半径 15mm
    assert a['z'].per_rad == pytest.approx(1.5 * 16 / 2, abs=0.01)    # 同 12mm
    assert a['theta'].max_vel == pytest.approx(math.radians(45) * 3)
    assert a['r'].range == pytest.approx((-20.0, 20.0), rel=0.002)
    assert a['z'].center is None and a['wrist'].center == pytest.approx(math.pi)
