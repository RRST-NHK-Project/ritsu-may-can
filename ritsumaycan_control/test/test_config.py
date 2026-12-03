import math

import pytest
from conftest import ROBOT_YAML

from ritsumaycan_control import config


def test_shipped_yaml_is_valid():
    cfg = config.load(ROBOT_YAML)
    assert set(cfg.modes) == {'chosei', 'taiken', 'jitsuen'}


def _set(d, path, value):
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = value


@pytest.mark.parametrize('path, value, word', [
    (['damiao', 'dm2325', 'max_vel'], -1.0, 'max_vel'),
    (['damiao', 'dm2325', 'max_vel'], math.nan, 'max_vel'),
    (['damiao', 'dm2325', 'max_vel'], 10.5, 'max_vel'),          # ファームの上限より速い
    (['damiao', 'dm2325', 'max_acc'], 0, 'max_acc'),
    (['damiao', 'dm2325', 'range'], [1.0, -1.0], 'range'),
    (['damiao', 'dm2325', 'motor'], 2, 'motor'),                 # dm3519 と同じ番号
    (['damiao', 'dm2325', 'invert'], 'yes', 'invert'),
    (['dc', 'dc1', 'duty'], 120, 'duty'),
    (['dc', 'dc1', 'dutty'], 10, 'dutty'),                       # 書き間違い
    (['dc', 'dc2', 'port'], 1, 'port'),
    (['controls', 'dm3519', 'stick'], 'left_x', 'left_x'),       # 割り当ての重なり
    (['controls', 'servo', 'toggle'], 'options', 'toggle'),      # 停止ボタンは割り当て不可
    (['servo', 'start'], 'half', 'start'),
    (['modes', 'taiken', 'sequences'], ['nothing'], 'nothing'),
    (['modes', 'taiken', 'speed'], 1.5, 'speed'),
    (['sequences', 'pick', 'steps', 0, 'move', 'dm2325'], 2.0, 'dm2325'),  # 可動範囲の外
    (['sequences', 'pick', 'steps', 0, 'vel'], 5.0, 'vel'),
    (['sequences', 'pick', 'steps', 2, 'until'], 'sw1', 'until'),
])
def test_bad_value_is_rejected_with_its_name(raw, path, value, word):
    config.parse(raw)  # 変える前は正しい
    _set(raw, path, value)
    with pytest.raises(config.ConfigError, match=word):
        config.parse(raw)
