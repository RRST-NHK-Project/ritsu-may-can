"""robot.yaml の読み込みと検査。おかしな値は、動かす前にここで全部止める。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import yaml

from .pad import BUTTON_NAMES, STICK_NAMES
from .slots import MAX_MOTORS

RESERVED_BUTTONS = {'options', 'share', 'r1', 'ps'}
SWITCHES = ('sw2', 'sw3')


class ConfigError(ValueError):
    pass


@dataclass
class DamiaoAxis:
    name: str
    motor: int
    label: str
    use: bool
    invert: bool
    max_vel: float
    max_acc: float
    range: Optional[Tuple[float, float]]
    stick: str


@dataclass
class DcMotor:
    name: str
    port: int
    label: str
    invert: bool
    duty: float
    plus: str
    minus: str


@dataclass
class Servo:
    label: str
    positions: Dict[str, float]
    start: str
    toggle: str


@dataclass
class Mode:
    name: str
    speed: float
    deadman: bool
    require_zero: bool
    sequences: List[str]


@dataclass
class Sequence:
    name: str
    button: str
    steps: List[Dict[str, Any]]

    @property
    def needs_zero(self) -> bool:
        return any('move' in s for s in self.steps)


@dataclass
class RobotConfig:
    device_id: int
    axes: Dict[str, DamiaoAxis]
    dcs: Dict[str, DcMotor]
    servo: Servo
    modes: Dict[str, Mode]
    sequences: Dict[str, Sequence] = field(default_factory=dict)


class _Reader:
    """辞書を読み、足りないキー・余ったキー・範囲外の値を、場所つきのエラーにする。"""

    def __init__(self, data: Any, where: str):
        if not isinstance(data, dict):
            raise ConfigError(f'{where}: 「名前: 値」の形で書いてください')
        self._d = dict(data)
        self.where = where

    def take(self, key: str, default: Any = ...):
        if key in self._d:
            return self._d.pop(key)
        if default is ...:
            raise ConfigError(f'{self.where}: {key} がありません')
        return default

    def number(self, key: str, lo: float, hi: float, default: Any = ...) -> float:
        return number(self.take(key, default), lo, hi, f'{self.where}.{key}')

    def integer(self, key: str, lo: int, hi: int) -> int:
        v = self.take(key)
        if isinstance(v, bool) or not isinstance(v, int) or not lo <= v <= hi:
            raise ConfigError(f'{self.where}.{key}: {lo}〜{hi} の整数にしてください（今の値: {v!r}）')
        return v

    def boolean(self, key: str) -> bool:
        v = self.take(key)
        if not isinstance(v, bool):
            raise ConfigError(f'{self.where}.{key}: true か false にしてください（今の値: {v!r}）')
        return v

    def choice(self, key: str, options) -> str:
        v = self.take(key)
        if v not in options:
            raise ConfigError(f'{self.where}.{key}: {", ".join(map(str, options))} のどれかにしてください（今の値: {v!r}）')
        return v

    def done(self) -> None:
        if self._d:
            raise ConfigError(f'{self.where}: 知らない項目があります: {", ".join(map(str, self._d))}')


def number(v: Any, lo: float, hi: float, where: str) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
        raise ConfigError(f'{where}: {lo}〜{hi} の数にしてください（今の値: {v!r}）')
    return float(v)


def load(path: str) -> RobotConfig:
    with open(path, encoding='utf-8') as f:
        return parse(yaml.safe_load(f))


def parse(data: Any) -> RobotConfig:
    root = _Reader(data, 'robot.yaml')
    device_id = root.integer('device_id', 1, 255)
    controls = _Reader(root.take('controls'), 'controls')
    buttons = [b for b in BUTTON_NAMES if b not in RESERVED_BUTTONS]
    used: Dict[str, str] = {}

    def claim(name: str, owner: str) -> str:
        if name in used:
            raise ConfigError(f'{owner}: {name} は {used[name]} にも割り当ててあります')
        used[name] = owner
        return name

    axes = {}
    for name, raw in _Reader(root.take('damiao'), 'damiao')._d.items():
        r = _Reader(raw, f'damiao.{name}')
        c = _Reader(controls.take(name), f'controls.{name}')
        fw_max = r.number('fw_max_vel', 0.1, 60.0)
        rng = r.take('range')
        if rng is not None:
            if not isinstance(rng, list) or len(rng) != 2:
                raise ConfigError(f'{r.where}.range: [最小, 最大] か null にしてください')
            rng = tuple(number(v, -100.0, 100.0, f'{r.where}.range') for v in rng)
            if not rng[0] < rng[1]:
                raise ConfigError(f'{r.where}.range: 最小 < 最大 にしてください')
        axes[name] = DamiaoAxis(
            name=name, motor=r.integer('motor', 1, MAX_MOTORS), label=str(r.take('label')),
            use=r.boolean('use'), invert=r.boolean('invert'),
            max_vel=r.number('max_vel', 0.1, fw_max), max_acc=r.number('max_acc', 0.1, 100.0),
            range=rng, stick=claim(c.choice('stick', STICK_NAMES), c.where))
        r.done()
        c.done()
    if len({a.motor for a in axes.values()}) != len(axes):
        raise ConfigError('damiao: motor の番号が重なっています')

    dcs = {}
    for name, raw in _Reader(root.take('dc'), 'dc')._d.items():
        r = _Reader(raw, f'dc.{name}')
        c = _Reader(controls.take(name), f'controls.{name}')
        dcs[name] = DcMotor(
            name=name, port=r.integer('port', 1, 2), label=str(r.take('label')),
            invert=r.boolean('invert'), duty=r.number('duty', 0.0, 100.0),
            plus=claim(c.choice('plus', buttons), c.where), minus=claim(c.choice('minus', buttons), c.where))
        r.done()
        c.done()
    if len({d.port for d in dcs.values()}) != len(dcs):
        raise ConfigError('dc: port の番号が重なっています')

    r = _Reader(root.take('servo'), 'servo')
    c = _Reader(controls.take('servo'), 'controls.servo')
    positions = {str(k): number(v, 0.0, 360.0, f'servo.positions.{k}')
                 for k, v in _Reader(r.take('positions'), 'servo.positions')._d.items()}
    if not positions:
        raise ConfigError('servo.positions: 1つ以上書いてください')
    servo = Servo(label=str(r.take('label')), positions=positions, start=r.choice('start', list(positions)),
                  toggle=claim(c.choice('toggle', buttons), c.where))
    r.done()
    c.done()
    controls.done()

    sequences = {}
    for name, raw in _Reader(root.take('sequences'), 'sequences')._d.items():
        r = _Reader(raw, f'sequences.{name}')
        button = claim(r.choice('button', buttons), r.where)
        steps = r.take('steps')
        r.done()
        if not isinstance(steps, list) or not steps:
            raise ConfigError(f'{r.where}.steps: 1つ以上書いてください')
        sequences[name] = Sequence(name, button, [
            _parse_step(s, f'{r.where}.steps[{i + 1}]', axes, dcs, servo) for i, s in enumerate(steps)])

    modes = {}
    for name, raw in _Reader(root.take('modes'), 'modes')._d.items():
        r = _Reader(raw, f'modes.{name}')
        seqs = r.take('sequences')
        for s in seqs:
            if s not in sequences:
                raise ConfigError(f'{r.where}.sequences: {s} は sequences にありません')
        modes[name] = Mode(name, r.number('speed', 0.05, 1.0), r.boolean('deadman'),
                           r.boolean('require_zero'), list(seqs))
        r.done()
    root.done()
    return RobotConfig(device_id, axes, dcs, servo, modes, sequences)


def _parse_step(raw: Any, where: str, axes, dcs, servo) -> Dict[str, Any]:
    r = _Reader(raw, where)
    kinds = [k for k in ('move', 'servo', 'dc', 'wait') if k in r._d and not (k == 'wait' and 'servo' in r._d)]
    if len(kinds) != 1:
        raise ConfigError(f'{where}: move / servo / dc / wait のどれか1つを書いてください')
    kind = kinds[0]
    step: Dict[str, Any]
    if kind == 'move':
        targets = {}
        for name, v in _Reader(r.take('move'), f'{where}.move')._d.items():
            if name not in axes or not axes[name].use:
                raise ConfigError(f'{where}.move: {name} は使えるモータではありません')
            rng = axes[name].range or (-100.0, 100.0)
            targets[name] = number(v, rng[0], rng[1], f'{where}.move.{name}')
        if not targets:
            raise ConfigError(f'{where}.move: 動かすモータを書いてください')
        limit = min(axes[n].max_vel for n in targets)
        step = {'move': targets, 'vel': r.number('vel', 0.05, limit), 'timeout': r.number('timeout', 0.1, 30.0)}
    elif kind == 'servo':
        step = {'servo': r.choice('servo', list(servo.positions)), 'wait': r.number('wait', 0.0, 30.0, 0.0)}
    elif kind == 'dc':
        duties = {}
        for name, v in _Reader(r.take('dc'), f'{where}.dc')._d.items():
            if name not in dcs:
                raise ConfigError(f'{where}.dc: {name} は dc にありません')
            duties[name] = number(v, -100.0, 100.0, f'{where}.dc.{name}')
        step = {'dc': duties, 'sec': r.number('sec', 0.05, 30.0)}
        until = r.take('until', None)
        if until is not None:
            if until not in SWITCHES:
                raise ConfigError(f'{where}.until: sw2 か sw3 にしてください')
            step['until'] = until
    else:
        step = {'wait': r.number('wait', 0.0, 30.0)}
    r.done()
    return step
