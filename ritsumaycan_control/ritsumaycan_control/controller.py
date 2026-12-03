"""操作の中身（ROS に依存しない）。コントローラの入力と ESP32 の返事から、24個の指令を作る。

状態は2つだけ:
  停止  DAMIAO は脱力、サーボは今の位置で止まって力は入ったまま。起動直後と、何かあった後はここ。
  運転  スティックとボタンで動く。離すと、DAMIAO は速度0で踏ん張り、サーボはその位置を保つ。

  停止 → 運転  スティックを離した状態で options を1秒長押し
  運転 → 停止  options を押す（押した瞬間）／コントローラ・ESP32・モータの返事が途絶えた／故障
  停止中に share を1秒長押し  今の姿勢を原点（0）にする（DAMIAO と多回転のサーボ）
  停止中に ps を1秒長押し     サーボの力を抜く（手で動かす時。故障の解除もこれ）

DAMIAO は半自動でも速度制御だけを使い、角度はこちらで合わせる。ESC の角度制御(POS_VEL)は、
切り替えの時に約0.25秒脱力するうえ、±12rad の外では使えないため。
サーボへは、少しずつ進めた目標の位置を送り続ける。

このファイルの中の角度と速さは、すべて出力軸の rad・rad/s（度や mm への換算は config.py と status）。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence as Seq, Tuple

from . import slots
from .config import RAD_PER_STEP, AxisConfig, RobotConfig, Sequence
from .pad import Pad

LONG_PRESS_SEC = 1.0
JOY_TIMEOUT_SEC = 0.5
RX_TIMEOUT_SEC = 0.5
MOTOR_TIMEOUT_SEC = 0.5    # DAMIAO の返事の回数が増えない時間
READY_TIMEOUT_SEC = 2.0    # 始動してから全部に力が入るまで（普段は約0.4秒）
HOT_SERVO_DEGC = 60        # これ以上で知らせる（サーボ自身は70℃で止まる）

POS_KP = 4.0               # 位置合わせの強さ [1/s]
DAMIAO_TOLERANCE = 0.03    # 着いたとみなす誤差 [rad]
DAMIAO_STILL = 0.15        # 着いたとみなす速さ [rad/s]（返事の分解能が約0.1なので、それより大きく）
SERVO_TOLERANCE = 0.08     # サーボは重さで少し下がったまま止まるので、広めにとる [rad]
SERVO_MAX_LEAD = 0.6       # 目標を、実際の位置よりこれ以上先へ進めない [rad]（当たって動けない時に目標だけ進むのを防ぐ）


def _stoppable(distance: float, acc: float) -> float:
    """distance で止まれる速さ。返事の遅れの分を見込んで、減速は上限の半分で計算する。"""
    return min(POS_KP * distance, math.sqrt(acc * distance)) if distance > 0.0 else 0.0


class Axis:
    """1軸の、返事の追跡と指令。位置は機構の向き（invert 済み）・原点からの rad。"""

    def __init__(self, cfg: AxisConfig):
        self.cfg = cfg
        self.sign = -1.0 if cfg.invert else 1.0
        self.cmd = 0.0                      # 今の速度の指令
        self.goal: Optional[float] = None   # 姿勢の切り替え・半自動で向かっている位置
        self.goal_speed = 1.0
        self.zero: Optional[float] = cfg.center
        self.zeroed_by_hand = cfg.center is None

    @property
    def zeroed(self) -> bool:
        return self.zero is not None

    def clear_zero(self) -> None:
        if self.zeroed_by_hand:
            self.zero = self.goal = None

    def rest(self) -> None:
        self.cmd, self.goal = 0.0, None

    # 以下は種類ごと
    def alive(self, now: float) -> bool: raise NotImplementedError
    def ready(self) -> bool: raise NotImplementedError           # 力が入って動かせる
    def blocker(self, now: float) -> Optional[str]: raise NotImplementedError  # 始動できない理由
    def trouble(self, now: float) -> Optional[str]: raise NotImplementedError  # 運転を続けられない理由
    def position(self) -> Optional[float]: raise NotImplementedError           # 測った位置
    def planned(self) -> Optional[float]: raise NotImplementedError            # 次の動きの出発点にする位置
    def arrived(self) -> bool: raise NotImplementedError
    def set_zero(self) -> None: raise NotImplementedError
    def state_text(self) -> str: raise NotImplementedError

    def goal_velocity(self, speed: float) -> float:
        """goal へ向かう速さ。goal が無ければ 0。"""
        here = self.planned()
        if self.goal is None or here is None:
            return 0.0
        err = self.goal - here
        return math.copysign(min(self.cfg.max_vel * speed * self.goal_speed, _stoppable(abs(err), self.cfg.max_acc)), err)

    def drive(self, want: float, dt: float) -> None:
        """目標の速さへ、加速の上限と可動範囲を守って近づける。"""
        acc = self.cfg.max_acc
        self.cmd += max(-acc * dt, min(acc * dt, want - self.cmd))
        here, rng = self.planned(), self.cfg.range
        if here is not None and rng is not None:
            # 端で止まれる速さまでしか出さない。端を越えている時は、戻る向きだけ許す
            self.cmd = min(self.cmd, _stoppable(rng[1] - here, acc))
            self.cmd = max(self.cmd, -_stoppable(here - rng[0], acc))


class DamiaoAxis(Axis):
    def __init__(self, cfg: AxisConfig):
        super().__init__(cfg)
        self.state = -1
        self.velocity = 0.0
        self._counter: Optional[int] = None
        self._counter_time = -math.inf
        self._raw: Optional[float] = None
        self._turned = 0.0     # 一周の折り返しを戻した位置

    def on_feedback(self, fb: slots.MotorFeedback, now: float) -> None:
        self.state = fb.state
        self.velocity = self.sign * fb.velocity
        if fb.counter != self._counter:
            self._counter, self._counter_time = fb.counter, now
        if self._raw is not None:
            self._turned += math.remainder(fb.position - self._raw, slots.POS_WRAP)
        self._raw = fb.position

    def alive(self, now: float) -> bool:
        return now - self._counter_time <= MOTOR_TIMEOUT_SEC

    def ready(self) -> bool:
        return self.state == slots.STATE_ENABLED

    def blocker(self, now: float) -> Optional[str]:
        if not self.alive(now):
            return '返事が来ていない（モータの電源・CAN線・IDを確認）'
        return None if self.state == slots.STATE_DISABLED else f'「{self.state_text()}」'

    def trouble(self, now: float) -> Optional[str]:
        return None if self.alive(now) else '返事が途絶えた'

    def position(self) -> Optional[float]:
        return None if self.zero is None else self.sign * (self._turned - self.zero)

    planned = position

    def arrived(self) -> bool:
        return abs(self.goal - self.position()) < DAMIAO_TOLERANCE and abs(self.velocity) < DAMIAO_STILL

    def set_zero(self) -> None:
        self.zero = self._turned

    def state_text(self) -> str:
        return slots.STATE_NAMES.get(self.state, f'状態{self.state}')


class ServoAxis(Axis):
    def __init__(self, cfg: AxisConfig):
        super().__init__(cfg)
        self.fb: Optional[slots.ServoFeedback] = None
        self.raw = 0.0      # 実際の位置
        self.target = 0.0   # 送っている目標の位置（どちらもサーボの向きの rad）

    def on_feedback(self, fb: slots.ServoFeedback) -> None:
        self.fb = fb
        self.raw = fb.position * RAD_PER_STEP
        if not fb.active:
            self.target = self.raw

    def alive(self, now: float) -> bool:
        return self.fb is not None and self.fb.online

    def ready(self) -> bool:
        return self.fb is not None and self.fb.active

    def blocker(self, now: float) -> Optional[str]:
        if not self.alive(now):
            return '返事が来ていない（サーボの電源・線・IDを確認）'
        return '止まったまま（ps を1秒長押しで解除）' if self.fb.fault else None

    def trouble(self, now: float) -> Optional[str]:
        return '止まった' if not self.alive(now) or self.fb.fault else None

    def _at(self, raw: float) -> Optional[float]:
        return None if self.zero is None else self.sign * (raw - self.zero)

    def position(self) -> Optional[float]:
        return self._at(self.raw)

    def planned(self) -> Optional[float]:
        return self._at(self.target)

    def arrived(self) -> bool:
        return abs(self.goal - self.planned()) < 0.01 and abs(self.goal - self.position()) < SERVO_TOLERANCE

    def set_zero(self) -> None:
        if self.zeroed_by_hand:
            self.zero = self.raw

    def drive(self, want: float, dt: float) -> None:
        super().drive(want, dt)
        move = self.sign * self.cmd * dt
        if abs(self.target + move - self.raw) > SERVO_MAX_LEAD and move * (self.target - self.raw) > 0.0:
            self.cmd = 0.0
            return
        self.target += move

    def state_text(self) -> str:
        return '返事なし' if self.fb is None or not self.fb.online else \
            '故障' if self.fb.fault else '有効' if self.fb.active else '脱力'


class Controller:
    def __init__(self, cfg: RobotConfig, mode: str):
        if mode not in cfg.modes:
            raise ValueError(f'mode は {", ".join(cfg.modes)} のどれかにしてください（今の値: {mode!r}）')
        self.cfg = cfg
        self.mode = cfg.modes[mode]
        self.axes: Dict[str, Axis] = {
            n: DamiaoAxis(a) if a.kind == 'damiao' else ServoAxis(a) for n, a in cfg.axes.items() if a.use}
        self._damiaos = {n: a for n, a in self.axes.items() if isinstance(a, DamiaoAxis)}
        self._servos = {n: a for n, a in self.axes.items() if isinstance(a, ServoAxis)}
        self.running = False
        self.events: List[Tuple[str, str]] = []  # (重さ, 文)。ノードが取り出して表示する

        self._heartbeat = 0
        self._last_tick: Optional[float] = None
        self._pad: Optional[Pad] = None
        self._pad_time = -math.inf
        self._held: set = set()
        self._pressed: set = set()      # 前の tick から後に押されたボタン
        self._long: Dict[str, float] = {}  # 停止中に押し始めた時刻
        self._rx_time = -math.inf
        self._fb: Optional[slots.Feedback] = None
        self._hold: Optional[set] = None   # 力を入れておくサーボの番号。最初の返事が来るまで None
        self._hot = False
        self._started_at = 0.0
        self._all_ready = False

        self._seq: Optional[Sequence] = None
        self._step = -1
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
            for b in ('options', 'share', 'ps'):
                if b in new:
                    self._long[b] = now
        for b in list(self._long):
            if b not in held:
                del self._long[b]
        self._held, self._pad, self._pad_time = held, pad, now

    def on_feedback(self, data: Seq[int], now: float) -> None:
        fb = slots.decode_feedback(data)
        if now - self._rx_time > RX_TIMEOUT_SEC:
            self._lose_zero(list(self.axes.values()), 'ESP32 の返事が途切れた')
        self._rx_time, self._fb = now, fb
        for a in self._damiaos.values():
            a.on_feedback(fb.motors[a.cfg.number], now)
        for a in self._servos.values():
            a.on_feedback(fb.servos[a.cfg.number])
        if self._hold is None:
            # ノードだけ起動し直した時に、保っているサーボの力を抜かない（Z が落ちる）
            self._hold = {n for n, s in fb.servos.items() if s.active}
        # 途切れた軸は、位置を数え直している。ESC の電源が切れると ESC の中の位置が 0 に戻り、
        # 多回転のサーボは ESP32 が数え直す
        self._lose_zero([a for a in self.axes.values() if not a.alive(now)], '返事が途切れた')

    # ---------------- 周期処理 ----------------

    def tick(self, now: float) -> List[int]:
        dt = 0.0 if self._last_tick is None else min(0.1, max(0.0, now - self._last_tick))
        self._last_tick = now
        pressed, self._pressed = self._pressed, set()
        if self._hold is None:
            return slots.encode_command(0)  # 生存カウンタ0 = 「何も変えない」。返事が来るまで待つ

        if self.running:
            reason = self._trouble(now)
            if reason:
                self._stop(reason, 'error')
        else:
            self._handle_long_press(now)
        self._check_heat()

        self._heartbeat = slots.next_heartbeat(self._heartbeat)
        if self.running:
            self._drive(now, dt, pressed)
        return self._encode()

    def _encode(self) -> List[int]:
        vel = {a.cfg.number: a.sign * a.cmd for a in self._damiaos.values()} if self.running else {}
        steps = {a.cfg.number: a.target / RAD_PER_STEP for a in self._servos.values()}
        return slots.encode_command(self._heartbeat, vel, steps, self._hold, self.running)

    def shutdown_command(self) -> List[int]:
        """終了する時に送る「止まれ」。サーボの力は入れたままにする。"""
        self.running = False
        if self._hold is None:
            return slots.encode_command(0)
        self._heartbeat = slots.next_heartbeat(self._heartbeat)
        return self._encode()

    def _handle_long_press(self, now: float) -> None:
        for button, action in (('options', self._try_start), ('share', self._set_zero), ('ps', self._release)):
            since = self._long.get(button)
            if since is not None and now - since >= LONG_PRESS_SEC:
                del self._long[button]
                action(now)

    def _check_heat(self) -> None:
        hot = self._fb.hottest >= HOT_SERVO_DEGC
        if hot and not self._hot:
            self._event('warn', f'サーボが {self._fb.hottest}℃ になっています。休ませてください')
        self._hot = hot

    # ---------------- 始動・停止・原点・脱力 ----------------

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
        if not self._fb.link_alive or self._fb.latched:
            out.append('ESP32 に指令が届いていない（ros2can のトピック通過と、ノードの二重起動を確認）')
        for a in self.axes.values():
            why = a.blocker(now)
            if why:
                out.append(f'{a.cfg.label} が{why}')
            elif self.mode.require_zero and not a.zeroed and self._uses_zero(a):
                out.append(f'{a.cfg.label} の原点セットがまだ（share を1秒長押し）')
        return out

    def _uses_zero(self, a: Axis) -> bool:
        poses = [p for ps in self.mode.controls.toggle.values() for p in ps]
        return (a.cfg.range is not None or any(a.cfg.name in p for p in poses)
                or any(a.cfg.name in self.cfg.sequences[s].axes() for s in self.mode.sequences))

    def _try_start(self, now: float) -> None:
        reasons = self.blockers(now)
        if reasons:
            self._event('warn', '始動できません: ' + '、'.join(reasons))
            return
        self.running = True
        self._started_at = now
        self._all_ready = False
        self._hold = {a.cfg.number for a in self._servos.values()}
        for a in self.axes.values():
            a.rest()
        self._event('info', f'始動しました（{self.mode.name}）。options で停止')

    def _stop(self, reason: str, level: str) -> None:
        self.running = False
        self._seq = None
        self._long.clear()
        for a in self.axes.values():
            a.rest()
        self._event(level, f'停止しました: {reason}')

    def _set_zero(self, now: float) -> None:
        dead = [a.cfg.label for a in self.axes.values() if not a.alive(now)]
        if dead or now - self._rx_time > RX_TIMEOUT_SEC:
            self._event('warn', '原点セットできません: 返事が来ていない ' + '、'.join(dead))
            return
        for a in self.axes.values():
            a.set_zero()
        self._event('info', '今の姿勢を原点にしました')

    def _release(self, _now: float) -> None:
        self._hold = set()
        self._event('info', '手先のサーボの力を抜きました（始動すると、その時の姿勢で力が入ります）')

    def _lose_zero(self, axes: List[Axis], reason: str) -> None:
        lost = [a for a in axes if a.zeroed and a.zeroed_by_hand]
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
        if not self._fb.link_alive or self._fb.latched:
            return 'ESP32 が指令の途絶で止めた'
        for a in self.axes.values():
            why = a.trouble(now)
            if why:
                detail = f'（{self._fb.fault_reason}）' if isinstance(a, ServoAxis) and self._fb.fault_reason else ''
                return f'{a.cfg.label} が{why}{detail}'
        waiting = [a for a in self.axes.values() if not a.ready()]
        if not waiting:
            self._all_ready = True
            return None
        if not self._all_ready and now - self._started_at <= READY_TIMEOUT_SEC:
            return None  # 力が入るのを待っている
        return f'{waiting[0].cfg.label} が「{waiting[0].state_text()}」になった'

    # ---------------- 運転 ----------------

    def _drive(self, now: float, dt: float, pressed: set) -> None:
        if not self._all_ready:
            return
        pad = self._pad
        want = {n: 0.0 for n in self.axes}
        if self.mode.deadman and not pad.button('r1'):
            if self._seq:
                self._abort('r1 を離した')
            for a in self.axes.values():
                a.goal = None
        else:
            if self._seq and (not pad.sticks_neutral() or pressed - {'r1'}):
                self._abort('手動操作があった')
            elif self._seq:
                self._run_sequence(now)
            else:
                self._manual(pad, pressed, want, now)
            for n, a in self.axes.items():
                if want[n] == 0.0:
                    want[n] = a.goal_velocity(self.mode.speed)
        for n, a in self.axes.items():
            a.drive(want[n], dt)

    def _manual(self, pad: Pad, pressed: set, want: dict, now: float) -> None:
        inputs = [(pad.stick(s), t) for s, t in self.mode.controls.sticks.items()]
        inputs += [(float(pad.button(b)), t) for b, t in self.mode.controls.hold.items()]
        ratio = {n: 0.0 for n in self.axes}
        for value, targets in inputs:
            for name, k in targets.items():
                if name in ratio:
                    ratio[name] += value * k
        for name, v in ratio.items():
            if v:
                a = self.axes[name]
                a.goal = None  # 手で動かしたら、向かっていた姿勢はやめる
                want[name] = max(-1.0, min(1.0, v)) * a.cfg.max_vel * self.mode.speed
        for button, poses in self.mode.controls.toggle.items():
            if button in pressed:
                self._next_pose(poses)
        self._start_sequence(pressed, pad, now)

    def _next_pose(self, poses: List[Dict[str, float]]) -> None:
        """今いる（向かっている）姿勢の次へ。どれでもなければ最初の姿勢へ。"""
        def near(pose):
            return all(abs(p - (a.goal if a.goal is not None else a.position())) < SERVO_TOLERANCE
                       for a, p in ((self.axes[n], p) for n, p in pose.items() if n in self.axes))
        if any(self.axes[n].position() is None for n in poses[0] if n in self.axes):
            self._event('warn', '姿勢を切り替えられません: 原点セットがまだです（停止して share を1秒長押し）')
            return
        at = next((i for i, p in enumerate(poses) if near(p)), -1)
        self._go(poses[(at + 1) % len(poses)], 1.0)

    def _go(self, pose: Dict[str, float], speed: float) -> None:
        for n, p in pose.items():
            if n in self.axes:
                self.axes[n].goal, self.axes[n].goal_speed = p, speed

    # ---------------- 半自動 ----------------

    def _start_sequence(self, pressed: set, pad: Pad, now: float) -> None:
        for name in self.mode.sequences:
            seq = self.cfg.sequences[name]
            if seq.button not in pressed:
                continue
            missing = [n for n in seq.axes() if n not in self.axes or not self.axes[n].zeroed]
            if not pad.sticks_neutral():
                self._event('warn', f'半自動 {name}: スティックを離してから押してください')
            elif missing:
                self._event('warn', f'半自動 {name}: 使わない設定か、原点セットがまだの軸があります: {", ".join(missing)}')
            else:
                self._seq, self._step = seq, -1
                self._event('info', f'半自動 {name} を始めます')
                self._next_step(now)
            return

    def _next_step(self, now: float) -> None:
        self._step += 1
        self._step_started = now
        if self._step == len(self._seq.steps):
            self._event('info', f'半自動 {self._seq.name} が終わりました')
            self._seq = None
            return
        step = self._seq.steps[self._step]
        if 'move' in step:
            self._go(step['move'], step['speed'])

    def _abort(self, reason: str) -> None:
        self._event('warn', f'半自動 {self._seq.name} を中止しました（{self._step + 1}番目の動作）: {reason}')
        self._seq = None
        for a in self.axes.values():
            a.goal = None

    def _run_sequence(self, now: float) -> None:
        step = self._seq.steps[self._step]
        elapsed = now - self._step_started
        if 'wait' in step:
            if elapsed >= step['wait']:
                self._next_step(now)
        elif all(self.axes[n].goal is not None and self.axes[n].arrived() for n in step['move']):
            self._next_step(now)
        elif elapsed > step['timeout']:
            self._abort(f'{step["timeout"]}秒以内に着かなかった')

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
            p = a.position()
            where = '原点なし' if p is None else f'{p * a.cfg.per_rad:+.1f}{a.cfg.unit}'
            extra = f' {a.fb.position}step' if isinstance(a, ServoAxis) and a.fb else ''
            parts.append(f'{a.cfg.label}: {a.state_text()} {where}{extra}')
        if self._fb and self._servos:
            parts.append(f'サーボの最高温度 {self._fb.hottest}℃')
        return '\n  '.join(parts)
