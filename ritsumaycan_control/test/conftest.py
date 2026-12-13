import copy
import math
import os
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
REPO = os.path.dirname(PKG)
FIRMWARE = os.path.join(REPO, 'firmware', 'ritsumaycan_211')
ROBOT_YAML = os.path.join(PKG, 'config', 'robot.yaml')


def shipped():
    with open(ROBOT_YAML, encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture
def raw():
    """robot.yaml の中身に、試験用の速さ・可動範囲・姿勢・半自動を入れたもの。"""
    d = copy.deepcopy(shipped())
    # 試験の数字をモータの rad のまま書けるように、DAMIAO は 1rad で 1mm 動く機構にしておく
    for name, rng in (('r', [-1.5, 1.5]), ('theta', None)):
        d['axes'][name].update(unit='mm', per_turn=2 * math.pi, max_vel=3.0, max_acc=10.0, range=rng)
    d['axes']['z']['use'] = True
    # 腕は、左右を別々に配線した形で試す（出荷の robot.yaml は 2026-12-13 の配線どおり、ENC2 の1組だけ）
    d['axes']['right_arm']['use'] = True
    d['axes']['left_arm']['invert'] = True
    d['controls']['kihon']['hold'] = {'circle': {'right_arm': 1, 'left_arm': 1}, 'cross': {'right_arm': -1, 'left_arm': -1}}
    d['controls']['hitotsuzutsu']['hold'] = {'circle': {'right_arm': 1}, 'cross': {'right_arm': -1},
                                            'triangle': {'left_arm': 1}, 'square': {'left_arm': -1}}
    d['controls']['kihon']['toggle'] = {'triangle': [{'hand': 0}, {'hand': 45}]}
    d['sequences'] = {
        'pick': {'button': 'square', 'steps': [
            {'move': {'r': 1.0, 'theta': -0.5, 'hand': 30}, 'speed': 1.0, 'timeout': 4.0},
            {'wait': 0.3},
            {'dc': {'right_arm': 1.5, 'left_arm': 1.5}, 'sec': 0.4},
            {'move': {'hand': 0}, 'speed': 1.0, 'timeout': 4.0},
        ]},
    }
    for m in ('taiken', 'jitsuen'):
        d['modes'][m]['sequences'] = ['pick']
    return d
