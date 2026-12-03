"""操作の中身（ROS に依存しない）。コントローラの入力と ESP32 の返事から、24個の指令を作る。

状態は2つだけ:
  停止  DAMIAO は脱力、DC は 0。サーボは ESP32 が角度を保つ。起動直後と、何かあった後はここ。
  運転  DAMIAO は速度制御（スティックを離すと速度0で踏ん張る）。

  停止 → 運転  スティックを離した状態で options を1秒長押し
  運転 → 停止  options を押す（押した瞬間）／コントローラ・ESP32・モータの返事が途絶えた／モータの故障
  停止中に share を1秒長押しすると、今の姿勢を原点（0 rad）にする

DAMIAO は半自動でも速度制御だけを使い、角度はこちらで合わせる。ESC の角度制御(POS_VEL)は、
切り替えの時に約0.25秒脱力するうえ、±12rad の外では使えないため。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence as Seq, Tuple

from . import slots
from .config import DamiaoAxis, RobotConfig, Sequence
from .pad import Pad

LONG_PRESS_SEC = 1.0
JOY_TIMEOUT_SEC = 0.5
RX_TIMEOUT_SEC = 0.5
MOTOR_TIMEOUT_SEC = 0.5    # モータの返事の回数が増えない時間
ENABLE_TIMEOUT_SEC = 1.5   # 始動してから全モータが「有効」になるまで（普段は約0.3秒）

POS_KP = 4.0               # 角度合わせの強さ [1/s]
POS_TOLERANCE = 0.03       # 着いたとみなす誤差 [rad]
VEL_TOLERANCE = 0.15       # 着いたとみなす速さ [rad/s]（返事の分解能が約0.1なので、それより大きく）


class AxisState:
    """DAMIAO 1台分の、返事の追跡と速度の指令。"""

    def __init__(self, cfg: DamiaoAxis):
        self.cfg = cfg
        self.sign = -1.0 if cfg.invert else 1.0
        self.state = -1
        self.counter: Optional[int] = None
        self.counter_time = -math.inf
        self.velocity = 0.0
        self._raw: Optional[float] = None
        self._turned = 0.0     # 一周の折り返しを戻した位置
        self._zero: Optional[float] = None
        self.cmd = 0.0         # 今の速度の指令（機構の向き）

    def on_feedback(self, fb: slots.MotorFeedback, now: float) -> None:
        self.state = fb.state
        self.velocity = self.sign * fb.velocity
        if fb.counter != self.counter:
            self.counter, self.counter_time = fb.counter, now
        if self._raw is not None:
            self._turned += math.remainder(fb.position - self._raw, slots.POS_WRAP)
        self._raw = fb.position

    def alive(self, now: float) -> bool:
        return now - self.counter_time <= MOTOR_TIMEOUT_SEC

    @property
    def zeroed(self) -> bool:
        return self._zero is not None

    @property
    def position(self) -> Optional[float]:
        """原点からの角度。原点セットの前は None。"""
        return None if self._zero is None else self.sign * (self._turned - self._zero)

    def set_zero(self) -> None:
        self._zero = self._turned

    def clear_zero(self) -> None:
        self._zero = None

    def drive(self, want: float, dt: float) -> None:
        """目標の速さへ、加速の上限と可動範囲を守って近づける。"""
        acc = self.cfg.max_acc
        self.cmd += max(-acc * dt, min(acc * dt, want - self.cmd))
        pos, rng = self.position, self.cfg.range
        if pos is not None and rng is not None:
            # 端で止まれる速さまでしか出さない。端を越えている時は、戻る向きだけ許す
            self.cmd = min(self.cmd, _stoppable(rng[1] - pos, acc))
            self.cmd = max(self.cmd, -_stoppable(pos - rng[0], acc))


def _stoppable(distance: float, acc: float) -> float:
    """distance で止まれる速さ。返事の遅れの分を見込んで、減速は上限の半分で計算する。"""
    return min(POS_KP * distance, math.sqrt(acc * distance)) if distance > 0.0 else 0.0


class Controller:
    def __init__(self, cfg: RobotConfig, mode: str):
        if mode not in cfg.modes:
            raise ValueError(f'mode は {", ".join(cfg.modes)} のどれかにしてください（今の値: {mode!r}）')
        self.cfg = cfg
        self.mode = cfg.modes[mode]
        self.axes: Dict[str, AxisState] = {n: AxisState(a) for n, a in cfg.axes.items() if a.use}
        self.running = False
        self.servo_name = cfg.servo.start
        self.events: List[Tuple[str, str]] = []  # (重さ, 文)。ノードが取り出して表示する

        self._heartbeat = 0
        self._last_tick: Optional[float] = None
        self._pad: Optional[Pad] = None
        self._pad_time = -math.inf
        self._held: set = set()
        self._pressed: set = set()      # 前の tick から後に押されたボタン
        self._long: Dict[str, float] = {}  # 停止中に押し始めた時刻（options / share）
        self._rx_time = -math.inf
        self._switches = {'sw2': False, 'sw3': False}
        self._board_ok = False          # ESP32 が指令を受け取れていて、止めたままでもないか
        self._started_at = 0.0
        self._all_enabled = False

        self._seq: Optional[Sequence] = None
        self._step = 0
        self._step_started = 0.0

    # ---------------- 入力 ----------------

    def on_joy(self, axes: Seq[float], buttons: Seq[int], now: float) -> None:
        try:
            pad = Pad(axes, buttons)
        except ValueError as e:
            self._event('error', str(e))
            self._pad_time = -math.inf
            return
        held = pad.pressed_buttons()
        if now - self._pad_time > JOY_TIMEOUT_SEC:
            self._held = held  # つながった時に押されていたボタンは、押し直すまで数えない
            self._long.clear()
        new = held - self._held
        self._pressed |= new
        if self.running:
            if 'options' in new:
                self._stop('options が押された', 'info')
        else:
            for b in ('options', 'share'):
                if b in new:
                    self._long[b] = now
        for b in ('options', 'share'):
            if b not in held:
                self._long.pop(b, None)
        self._held, self._pad, self._pad_time = held, pad, now

    def on_feedback(self, data: Seq[int], now: float) -> None:
        fb = slots.decode_feedback(data)
        if now - self._rx_time > RX_TIMEOUT_SEC:
            self._lose_zero(list(self.axes.values()), 'ESP32 の返事が途切れた')
        self._rx_time = now
        self._switches = fb.switches
        self._board_ok = fb.link_alive and not fb.io_latched
        for a in self.axes.values():
            a.on_feedback(fb.motors[a.cfg.motor], now)

    # ---------------- 周期処理 ----------------

    def tick(self, now: float) -> List[int]:
        dt = 0.0 if self._last_tick is None else min(0.1, max(0.0, now - self._last_tick))
        self._last_tick = now
        pressed, self._pressed = self._pressed, set()

        # ESC の電源が切れると ESC の中の位置が 0 に戻るので、返事が途絶えた軸の原点は捨てる
        self._lose_zero([a for a in self.axes.values() if not a.alive(now)], 'モータの返事が途切れた')

        if self.running:
            reason = self._trouble(now)
            if reason:
                self._stop(reason, 'error')
        else:
            self._handle_long_press(now)

        self._heartbeat = slots.next_heartbeat(self._heartbeat)
        if not self.running:
            return slots.encode_command(self._heartbeat)
        return self._drive(now, dt, pressed)

    def shutdown_command(self) -> List[int]:
        """終了する時に送る「全部止める」。"""
        self.running = False
        self._heartbeat = slots.next_heartbeat(self._heartbeat)
        return slots.encode_command(self._heartbeat)

    def _handle_long_press(self, now: float) -> None:
        for button, action in (('options', self._try_start), ('share', self._set_zero)):
            since = self._long.get(button)
            if since is not None and now - since >= LONG_PRESS_SEC:
                del self._long[button]
                action(now)

    # ---------------- 始動・停止・原点 ----------------

    def blockers(self, now: float) -> List[str]:
        """始動できない理由。空なら始動できる。"""
        out = []
        if now - self._pad_time > JOY_TIMEOUT_SEC:
            out.append('コントローラの入力が来ていない')
        elif not self._pad.sticks_neutral():
            out.append('スティックが倒れている')
        if now - self._rx_time > RX_TIMEOUT_SEC:
            out.append('ESP32 の返事が来ていない（USB と ros2can を確認）')
            return out
        if not self._board_ok:
            out.append('ESP32 に指令が届いていない（ros2can のトピック通過と、ノードの二重起動を確認）')
        for a in self.axes.values():
            if not a.alive(now):
                out.append(f'{a.cfg.label} の返事が来ていない（モータの電源・CAN線・IDを確認）')
            elif a.state != slots.STATE_DISABLED:
                out.append(f'{a.cfg.label} が「{_state_name(a.state)}」')
            elif self.mode.require_zero and not a.zeroed and self._uses_zero(a):
                out.append(f'{a.cfg.label} の原点セットがまだ（share を1秒長押し）')
        return out

    def _uses_zero(self, a: AxisState) -> bool:
        return a.cfg.range is not None or any(
            a.cfg.name in step.get('move', {})
            for name in self.mode.sequences for step in self.cfg.sequences[name].steps)

    def _try_start(self, now: float) -> None:
        reasons = self.blockers(now)
        if reasons:
            self._event('warn', '始動できません: ' + '、'.join(reasons))
            return
        self.running = True
        self._started_at = now
        self._all_enabled = False
        for a in self.axes.values():
            a.cmd = 0.0
        self._event('info', f'始動しました（{self.mode.name}）。options で停止')

    def _stop(self, reason: str, level: str) -> None:
        self.running = False
        self._seq = None
        self._long.clear()
        self._event(level, f'停止しました: {reason}')

    def _set_zero(self, now: float) -> None:
        dead = [a.cfg.label for a in self.axes.values() if not a.alive(now)]
        if dead or now - self._rx_time > RX_TIMEOUT_SEC:
            self._event('warn', '原点セットできません: 返事が来ていない ' + '、'.join(dead))
            return
        for a in self.axes.values():
            a.set_zero()
        self._event('info', '今の姿勢を原点にしました')

    def _lose_zero(self, axes: List[AxisState], reason: str) -> None:
        lost = [a for a in axes if a.zeroed]
        for a in lost:
            a.clear_zero()
        if lost:
            self._event('warn', f'原点を取り消しました（{reason}）: ' + '、'.join(a.cfg.label for a in lost))

    def _trouble(self, now: float) -> Optional[str]:
        """運転を続けられない理由。無ければ None。"""
        if now - self._pad_time > JOY_TIMEOUT_SEC:
            return 'コントローラの入力が途絶えた'
        if now - self._rx_time > RX_TIMEOUT_SEC:
            return 'ESP32 の返事が途絶えた'
        if not self._board_ok:
            return 'ESP32 が指令の途絶で止めた'
        for a in self.axes.values():
            if not a.alive(now):
                return f'{a.cfg.label} の返事が途絶えた'
        bad = [a for a in self.axes.values() if a.state != slots.STATE_ENABLED]
        if not bad:
            self._all_enabled = True
            return None
        if not self._all_enabled and now - self._started_at <= ENABLE_TIMEOUT_SEC:
            return None  # 有効になるのを待っている
        return f'{bad[0].cfg.label} が「{_state_name(bad[0].state)}」になった'

    # ---------------- 運転 ----------------

    def _drive(self, now: float, dt: float, pressed: set) -> List[int]:
        pad = self._pad
        allowed = self._all_enabled and (not self.mode.deadman or pad.button('r1'))
        want = {n: 0.0 for n in self.axes}
        duty = {n: 0.0 for n in self.cfg.dcs}

        if not allowed:
            if self._seq:
                self._abort('r1 を離した')
        else:
            if self._seq and self._manual_input(pad, pressed):
                self._abort('手動操作があった')
            if not self._seq:
                self._start_sequence(pressed, pad, now)
            if self._seq:
                self._run_sequence(now, want, duty)
            else:
                self._manual(pad, pressed, want, duty)

        vel = {}
        for name, a in self.axes.items():
            if self._all_enabled:
                a.drive(want[name], dt)
            vel[a.cfg.motor] = a.sign * a.cmd
        ports = [0.0, 0.0]
        for name, d in self.cfg.dcs.items():
            ports[d.port - 1] = -duty[name] if d.invert else duty[name]
        return slots.encode_command(self._heartbeat, vel, self.cfg.servo.positions[self.servo_name],
                                    ports, io_enable=True)

    def _manual(self, pad: Pad, pressed: set, want: dict, duty: dict) -> None:
        for name, a in self.axes.items():
            want[name] = pad.stick(a.cfg.stick) * a.cfg.max_vel * self.mode.speed
        for name, d in self.cfg.dcs.items():
            duty[name] = d.duty * (pad.button(d.plus) - pad.button(d.minus))
        if self.cfg.servo.toggle in pressed:
            names = list(self.cfg.servo.positions)
            self.servo_name = names[(names.index(self.servo_name) + 1) % len(names)]

    # ---------------- 半自動 ----------------

    def _manual_input(self, pad: Pad, pressed: set) -> bool:
        return not pad.sticks_neutral() or bool(pressed - {'r1'})

    def _start_sequence(self, pressed: set, pad: Pad, now: float) -> None:
        for name in self.mode.sequences:
            seq = self.cfg.sequences[name]
            if seq.button not in pressed:
                continue
            if not pad.sticks_neutral():
                self._event('warn', f'半自動 {name}: スティックを離してから押してください')
            elif seq.needs_zero and not all(
                    self.axes[n].zeroed for step in seq.steps for n in step.get('move', {})):
                self._event('warn', f'半自動 {name}: 原点セットがまだです（停止して share を1秒長押し）')
            else:
                self._seq, self._step, self._step_started = seq, 0, now
                self._event('info', f'半自動 {name} を始めます')
            return

    def _abort(self, reason: str) -> None:
        self._event('warn', f'半自動 {self._seq.name} を中止しました（{self._step + 1}番目の動作）: {reason}')
        self._seq = None

    def _run_sequence(self, now: float, want: dict, duty: dict) -> None:
        step = self._seq.steps[self._step]
        elapsed = now - self._step_started
        done = False
        if 'move' in step:
            done = True
            for name, target in step['move'].items():
                a = self.axes[name]
                if a.position is None:
                    self._abort(f'{a.cfg.label} の原点が取り消された')
                    return
                err = target - a.position
                want[name] = math.copysign(min(step['vel'], _stoppable(abs(err), a.cfg.max_acc)), err)
                done &= abs(err) < POS_TOLERANCE and abs(a.velocity) < VEL_TOLERANCE
            if not done and elapsed > step['timeout']:
                self._abort(f'{step["timeout"]}秒以内に着かなかった')
                want.update({n: 0.0 for n in want})
                return
        elif 'servo' in step:
            self.servo_name = step['servo']
            done = elapsed >= step['wait']
        elif 'dc' in step:
            hit = 'until' in step and self._switches[step['until']]
            if not hit and elapsed < step['sec']:
                duty.update(step['dc'])
            elif 'until' in step and not hit:
                self._abort(f'{step["sec"]}秒以内に {step["until"]} が入らなかった')
                return
            else:
                done = True
        else:
            done = elapsed >= step['wait']
        if done:
            self._step += 1
            self._step_started = now
            if self._step == len(self._seq.steps):
                self._event('info', f'半自動 {self._seq.name} が終わりました')
                self._seq = None

    # ---------------- 表示 ----------------

    def _event(self, level: str, text: str) -> None:
        self.events.append((level, text))

    def status(self, now: float) -> str:
        if self.running:
            head = f'運転中（{self.mode.name}）' + (f' 半自動 {self._seq.name} {self._step + 1}番目' if self._seq else '')
        else:
            reasons = self.blockers(now)
            head = f'停止中（{self.mode.name}） ' + ('始動できます: options を1秒長押し' if not reasons
                                               else '始動できない理由: ' + '、'.join(reasons))
        parts = [head]
        for a in self.axes.values():
            pos = '原点なし' if a.position is None else f'{a.position:+.3f} rad'
            parts.append(f'{a.cfg.label}: {_state_name(a.state)} {pos} {a.velocity:+.2f} rad/s')
        parts.append(f'{self.cfg.servo.label}: {self.servo_name}')
        parts.append('SW2:%s SW3:%s' % tuple('入' if self._switches[s] else '切' for s in ('sw2', 'sw3')))
        return ' | '.join(parts)


def _state_name(state: int) -> str:
    return slots.STATE_NAMES.get(state, f'状態{state}')
