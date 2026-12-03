import copy
import os
import sys

import pytest
import yaml

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PKG)
REPO = os.path.dirname(PKG)
FIRMWARE = os.path.join(REPO, 'firmware', 'ritsumaycan_211')
ROBOT_YAML = os.path.join(PKG, 'config', 'robot.yaml')


@pytest.fixture
def raw():
    """robot.yaml の中身に、試験用の可動範囲と半自動を足したもの。"""
    with open(ROBOT_YAML, encoding='utf-8') as f:
        d = copy.deepcopy(yaml.safe_load(f))
    d['damiao']['dm2325']['range'] = [-1.5, 1.5]
    d['sequences'] = {'pick': {'button': 'square', 'steps': [
        {'move': {'dm2325': 1.0, 'dm3519': -0.5}, 'vel': 2.0, 'timeout': 4.0},
        {'servo': 'close', 'wait': 0.3},
        {'dc': {'dc1': 25}, 'sec': 1.0, 'until': 'sw2'},
        {'wait': 0.1},
    ]}}
    for m in ('taiken', 'jitsuen'):
        d['modes'][m]['sequences'] = ['pick']
    return d
