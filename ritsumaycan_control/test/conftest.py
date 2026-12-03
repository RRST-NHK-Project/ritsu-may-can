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
    d['controls']['kantan']['toggle'] = {'circle': [{'center_tilt': 0}, {'center_tilt': 45}]}
    d['sequences'] = {'pick': {'button': 'square', 'steps': [
        {'move': {'r': 1.0, 'theta': -0.5, 'z': -20}, 'speed': 1.0, 'timeout': 4.0},
        {'wait': 0.3},
        {'move': {'z': -5}, 'speed': 1.0, 'timeout': 4.0},
    ]}}
    for m in ('taiken', 'jitsuen'):
        d['modes'][m]['sequences'] = ['pick']
    return d
