"""PS4 コントローラ（DualShock 4、joy パッケージ）の読み取り。本番は Bluetooth でつなぐ。

番号は damiao_ctrl が 2026-10-14 に USB の有線で確かめたもの（軸8本・ボタン13個）。
2026-12-11 に Bluetooth でも同じ番号で動いた（スティック・SHARE・OPTIONS・R1 で確認）。
別のコントローラでは番号が変わるので、`ros2 topic echo /joy` で確かめること。
"""
from __future__ import annotations

from typing import Sequence

_BUTTONS = {
    'cross': 0, 'circle': 1, 'triangle': 2, 'square': 3, 'l1': 4, 'r1': 5, 'l2': 6, 'r2': 7,
    'share': 8, 'options': 9, 'ps': 10, 'l3': 11, 'r3': 12,
}
# 十字キーは軸で届く: (軸番号, 押した時の符号)。軸6は左が+、軸7は上が+
_DPAD = {'left': (6, 1), 'right': (6, -1), 'up': (7, 1), 'down': (7, -1)}
# (軸番号, 符号)。joy は左が+なので、右が+になるように反転する
_STICKS = {'left_x': (0, -1), 'left_y': (1, 1), 'right_x': (3, -1), 'right_y': (4, 1)}

STICK_NAMES = tuple(_STICKS)
BUTTON_NAMES = tuple(_BUTTONS) + tuple(_DPAD)

AXES_MIN, BUTTONS_MIN = 8, 13


class Pad:
    def __init__(self, axes: Sequence[float], buttons: Sequence[int], deadzone: float = 0.15):
        if len(axes) < AXES_MIN or len(buttons) < BUTTONS_MIN:
            raise ValueError(
                f'コントローラの軸が{len(axes)}本・ボタンが{len(buttons)}個です（PS4 なら8本・13個）。'
                '別の機器を読んでいないか `ros2 topic echo /joy` で確かめてください')
        self._sticks = {}
        for name, (index, sign) in _STICKS.items():
            v = sign * axes[index]
            # 遊びの外側を 0〜1 に引き伸ばす（遊びを出た所で急に動き出さないように）
            mag = min(1.0, max(0.0, abs(v) - deadzone) / (1.0 - deadzone))
            self._sticks[name] = mag if v > 0 else -mag
        self._buttons = {name: bool(buttons[i]) for name, i in _BUTTONS.items()}
        self._buttons.update({name: axes[i] * sign > 0.5 for name, (i, sign) in _DPAD.items()})

    def stick(self, name: str) -> float:
        return self._sticks[name]

    def button(self, name: str) -> bool:
        return self._buttons[name]

    def pressed_buttons(self) -> set:
        return {name for name, on in self._buttons.items() if on}

    def sticks_neutral(self) -> bool:
        return all(v == 0.0 for v in self._sticks.values())
