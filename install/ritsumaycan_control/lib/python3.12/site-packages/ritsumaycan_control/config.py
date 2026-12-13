"""robot.yaml の読み込みと検査。おかしな値は、動かす前にここで全部止める。"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

import yaml

from .pad import BUTTON_NAMES, STICK_NAMES
from .slots import MAX_DCS, MAX_MOTORS, MAX_SERVOS

RESERVED_BUTTONS = {'options', 'share', 'r1', 'ps'}
KINDS = {'damiao': MAX_MOTORS, 'servo': MAX_SERVOS, 'dc': MAX_DCS}


class ConfigError(ValueError):
    pass


@dataclass
class AxisConfig:
    """DAMIAO 1台・サーボ1個・DC モータ1個。

    DAMIAO とサーボの速さ・加速・範囲は、yaml では度か mm、ここから先は出力軸の rad で持つ。
    DC は位置が分からないので、max_vel は出す電圧の上限 [V]、max_acc は電圧の変わり方の上限 [V/s]。
    """
    name: str
    kind: str        # 'damiao'・'servo'・'dc'
    number: int      # damiao と servo はファームの表（DAMIAO_MOTORS / PWM_SERVOS）の何行目か、dc はコネクタの番号
    label: str
    use: bool
    invert: bool
    unit: str        # 画面に出す単位（deg か mm）
    per_rad: float   # 出力軸 1rad で動く量 [unit]
    max_vel: float
    max_acc: float
    range: Optional[Tuple[float, float]]
    center: Optional[float]  # サーボの「0」にする角度 [rad、ファームの角度]。None なら SHARE で原点を決める
    start: float = 0.0       # サーボの、初めて信号を出す位置 [rad、原点から]
    pos_ratio: float = 1.0   # DAMIAO の位置の返事が出力軸の何倍で来るか（速さの返事と指令は出力軸のまま）

    @property
    def positioned(self) -> bool:
        return self.kind != 'dc'


@dataclass
class Controls:
    """入力 → {軸: 割合}。割合は max_vel に掛ける。負なら逆向き。"""
    sticks: Dict[str, Dict[str, float]]
    hold: Dict[str, Dict[str, float]]
    toggle: Dict[str, List[Dict[str, float]]]  # ボタン → 姿勢の並び。姿勢は {軸: 位置[rad]}


@dataclass
class Mode:
    name: str
    speed: float
    deadman: bool
    require_zero: bool
    controls: Controls
    sequences: List[str]


@dataclass
class Sequence:
    name: str
    button: str
    steps: List[Dict[str, Any]]

    def axes(self) -> set:
        return {n for s in self.steps for n in s.get('move', {})}


@dataclass
class RobotConfig:
    device_id: int          # DAMIAO をつなぐ基板の番号（ファームの env:base）
    axes: Dict[str, AxisConfig]
    modes: Dict[str, Mode]
    sequences: Dict[str, Sequence] = field(default_factory=dict)
    hand_device_id: Optional[int] = None  # DC・サーボをつなぐ基板の番号（env:hand）。None なら device_id と同じ基板

    def __post_init__(self):
        if self.hand_device_id is None:
            self.hand_device_id = self.device_id

    def board_of(self, axis: AxisConfig) -> int:
        """その軸をつなぐ基板の番号。DAMIAO は CAN の基板、DC・サーボは手先の基板。"""
        return self.device_id if axis.kind == 'damiao' else self.hand_device_id


class _Reader:
    """辞書を読み、足りないキー・余ったキー・範囲外の値を、場所つきのエラーにする。"""

    def __init__(self, data: Any, where: str):
        if not isinstance(data, dict):
            raise ConfigError(f'{where}: 「名前: 値」の形で書いてください')
        self._d = dict(data)
        self.where = where

    def items(self):
        return self._d.items()

    def has(self, key: str) -> bool:
        return key in self._d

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

    def boolean(self, key: str, default: Any = ...) -> bool:
        v = self.take(key, default)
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
    hand_device_id = root.integer('hand_device_id', 1, 255) if root.has('hand_device_id') else device_id
    axes = {name: _parse_axis(name, raw) for name, raw in _Reader(root.take('axes'), 'axes').items()}
    for kind in KINDS:
        numbers = [a.number for a in axes.values() if a.kind == kind]
        if len(set(numbers)) != len(numbers):
            raise ConfigError(f'axes: {kind} の番号が重なっています')

    controls = {name: _parse_controls(raw, f'controls.{name}', axes)
                for name, raw in _Reader(root.take('controls'), 'controls').items()}
    sequences = {}
    for name, raw in _Reader(root.take('sequences'), 'sequences').items():
        r = _Reader(raw, f'sequences.{name}')
        button = r.choice('button', [b for b in BUTTON_NAMES if b not in RESERVED_BUTTONS])
        steps = r.take('steps')
        r.done()
        if not isinstance(steps, list) or not steps:
            raise ConfigError(f'{r.where}.steps: 1つ以上書いてください')
        sequences[name] = Sequence(name, button, [
            _parse_step(s, f'{r.where}.steps[{i + 1}]', axes) for i, s in enumerate(steps)])

    modes = {}
    for name, raw in _Reader(root.take('modes'), 'modes').items():
        r = _Reader(raw, f'modes.{name}')
        c = controls[r.choice('controls', list(controls))]
        seqs = r.take('sequences')
        used = {**c.hold, **c.toggle}
        for s in seqs:
            if s not in sequences:
                raise ConfigError(f'{r.where}.sequences: {s} は sequences にありません')
            if sequences[s].button in used:
                raise ConfigError(f'{r.where}.sequences: {s} のボタン {sequences[s].button} は controls でも使っています')
            used[sequences[s].button] = s
        modes[name] = Mode(name, r.number('speed', 0.05, 1.0), r.boolean('deadman'),
                           r.boolean('require_zero'), c, list(seqs))
        r.done()
    root.done()
    return RobotConfig(device_id, axes, modes, sequences, hand_device_id)


def _parse_axis(name: str, raw: Any) -> AxisConfig:
    r = _Reader(raw, f'axes.{name}')
    kinds = [k for k in KINDS if r.has(k)]
    if len(kinds) != 1:
        raise ConfigError(f'{r.where}: damiao・servo・dc のどれか1つを書いてください')
    kind = kinds[0]
    num = r.integer(kind, 1, KINDS[kind])
    label, use, invert = str(r.take('label')), r.boolean('use'), r.boolean('invert')
    if kind == 'dc':
        fw_max = r.number('fw_max_volt', 0.1, 24.0)
        axis = AxisConfig(name=name, kind=kind, number=num, label=label, use=use, invert=invert, unit='V',
                          per_rad=1.0, max_vel=r.number('max_volt', 0.1, fw_max),
                          max_acc=r.number('slew', 1.0, 100.0, 30.0), range=None, center=None)
        r.done()
        return axis
    unit = r.choice('unit', ('deg', 'mm'))
    per_rad = r.number('per_turn', 0.1, 1000.0) / (2 * math.pi)
    center, pos_ratio = None, 1.0
    if kind == 'damiao':
        fw_max = r.number('fw_max_vel', 0.1, 60.0)
        pos_ratio = r.number('pos_ratio', 1.0, 100.0, 1.0)
    else:
        fw_max = math.radians(r.number('fw_max_vel', 1.0, 1000.0))
        center = math.radians(r.number('center', 0.0, 360.0))
    rng = r.take('range')
    if rng is not None:
        if not isinstance(rng, list) or len(rng) != 2:
            raise ConfigError(f'{r.where}.range: [最小, 最大] か null にしてください')
        rng = tuple(number(v, -10000.0, 10000.0, f'{r.where}.range') / per_rad for v in rng)
        if not rng[0] < rng[1]:
            raise ConfigError(f'{r.where}.range: 最小 < 最大 にしてください')
    start = 0.0
    if kind == 'servo':
        lo, hi = rng or (-10000.0 / per_rad, 10000.0 / per_rad)
        start = r.number('start', round(lo * per_rad, 1), round(hi * per_rad, 1), 0.0) / per_rad
    axis = AxisConfig(
        name=name, kind=kind, number=num, label=label, use=use, invert=invert, unit=unit, per_rad=per_rad,
        # 上限はファームの値を機構の単位に直したもの
        max_vel=r.number('max_vel', 0.1, round(fw_max * per_rad, 1)) / per_rad,
        max_acc=r.number('max_acc', 0.1, round(100.0 * per_rad, 1)) / per_rad,
        range=rng, center=center, start=start, pos_ratio=pos_ratio)
    r.done()
    return axis


def _parse_controls(raw: Any, where: str, axes: Dict[str, AxisConfig]) -> Controls:
    r = _Reader(raw, where)
    buttons = [b for b in BUTTON_NAMES if b not in RESERVED_BUTTONS]

    def ratios(key: str, names) -> Dict[str, Dict[str, float]]:
        out = {}
        for inp, targets in _Reader(r.take(key, {}), f'{where}.{key}').items():
            if inp not in names:
                raise ConfigError(f'{where}.{key}: {inp} は使えません（{", ".join(names)}）')
            out[inp] = {_axis_name(a, axes, f'{where}.{key}.{inp}'): number(v, -1.0, 1.0, f'{where}.{key}.{inp}.{a}')
                        for a, v in _Reader(targets, f'{where}.{key}.{inp}').items()}
        return out

    sticks, hold = ratios('sticks', STICK_NAMES), ratios('hold', buttons)
    toggle = {}
    for b, poses in _Reader(r.take('toggle', {}), f'{where}.toggle').items():
        w = f'{where}.toggle.{b}'
        if b not in buttons or b in hold:
            raise ConfigError(f'{w}: 使えないか、hold と重なっています')
        if not isinstance(poses, list) or len(poses) < 2:
            raise ConfigError(f'{w}: 姿勢を2つ以上並べてください')
        toggle[b] = [_parse_positions(p, f'{w}[{i + 1}]', axes) for i, p in enumerate(poses)]
        if len({frozenset(p) for p in toggle[b]}) != 1:
            raise ConfigError(f'{w}: どの姿勢にも同じ軸を書いてください')
    r.done()
    return Controls(sticks, hold, toggle)


def _axis_name(name: str, axes: Dict[str, AxisConfig], where: str) -> str:
    if name not in axes:
        raise ConfigError(f'{where}: {name} は axes にありません')
    return name


def _parse_positions(raw: Any, where: str, axes: Dict[str, AxisConfig]) -> Dict[str, float]:
    out = {}
    for name, v in _Reader(raw, where).items():
        a = axes[_axis_name(name, axes, where)]
        if not a.positioned:
            raise ConfigError(f'{where}.{name}: DC モータは位置が分からないので、姿勢には使えません（dc の動作を使う）')
        lo, hi = a.range or (-10000.0 / a.per_rad, 10000.0 / a.per_rad)
        out[name] = number(v, round(lo * a.per_rad, 1), round(hi * a.per_rad, 1), f'{where}.{name}') / a.per_rad
    if not out:
        raise ConfigError(f'{where}: 動かす軸を書いてください')
    return out


def _parse_step(raw: Any, where: str, axes: Dict[str, AxisConfig]) -> Dict[str, Any]:
    r = _Reader(raw, where)
    kinds = [k for k in ('move', 'dc', 'wait') if r.has(k)]
    if len(kinds) != 1:
        raise ConfigError(f'{where}: move・dc・wait のどれか1つを書いてください')
    if r.has('move'):
        step = {'move': _parse_positions(r.take('move'), f'{where}.move', axes),
                'speed': r.number('speed', 0.05, 1.0), 'timeout': r.number('timeout', 0.1, 30.0)}
    elif r.has('dc'):
        volts = {}
        for name, v in _Reader(r.take('dc'), f'{where}.dc').items():
            a = axes[_axis_name(name, axes, f'{where}.dc')]
            if a.kind != 'dc':
                raise ConfigError(f'{where}.dc.{name}: DC モータではありません')
            volts[name] = number(v, -a.max_vel, a.max_vel, f'{where}.dc.{name}')
        if not volts:
            raise ConfigError(f'{where}.dc: 回す DC モータを書いてください')
        step = {'dc': volts, 'sec': r.number('sec', 0.02, 5.0)}
    else:
        step = {'wait': r.number('wait', 0.0, 30.0)}
    r.done()
    return step
