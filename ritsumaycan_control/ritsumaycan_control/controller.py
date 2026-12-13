"""操作の中身（ROS に依存しない）。コントローラの入力と ESP32 の返事から、24個の指令を作る。

状態は2つだけ:
  停止  DAMIAO は脱力、DC は止まり、サーボはその角度を保つ。起動直後と、何かあった後はここ。
        運転中から止めた時は、DAMIAO を加速の上限で速度0まで減速させ、BRAKE_SEC 踏ん張らせてから脱力する
        （惰性で腕が振れないように）。DAMIAO・その基板に何かあって止めた時は、すぐ脱力する。
  運転  スティックとボタンで動く。離すと、DAMIAO は速度0で踏ん張り、サーボはその角度を保ち、DC は止まる。

  停止 → 運転  スティックを離した状態で options を1秒長押し
  運転 → 停止  options を押す（押した瞬間）／コントローラ・ESP32・モータの返事が途絶えた／故障
  停止中に share を1秒長押し  今の姿勢を DAMIAO の原点（0）にする

DAMIAO は半自動でも速度制御だけを使い、角度はこちらで合わせる。ESC の角度制御(POS_VEL)は、
切り替えの時に約0.25秒脱力するうえ、±12rad の外では使えないため。
サーボ（PWM）は位置を返さないので、ESP32 が出している角度を位置とみなす。少しずつ進めた角度を送り続ける。
DC モータは位置が分からないので、押している間か、半自動の dc の動作で決めた時間だけ電圧をかける。

このファイルの中の角度と速さは、すべて出力軸の rad・rad/s（度や mm への換算は config.py と status）。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Sequence as Seq, Tuple

from . import slots
from .config import AxisConfig, RobotConfig, Sequence
from .pad import Pad

LONG_PRESS_SEC = 1.0
JOY_TIMEOUT_SEC = 0.5
RX_TIMEOUT_SEC = 0.5
MOTOR_TIMEOUT_SEC = 0.5    # DAMIAO の返事の回数が増えない時間
READY_TIMEOUT_SEC = 2.0    # 始動してから全部に力が入るまで（普段は約0.4秒）
BRAKE_SEC = 1.0            # 止めた後に DAMIAO を速度0で踏ん張らせる時間（体験の速さなら約0.5秒で止まる）

POS_KP = 4.0               # 位置合わせの強さ [1/s]
DAMIAO_TOLERANCE = 0.03    # 着いたとみなす誤差 [rad]
DAMIAO_STILL = 0.15        # 着いたとみなす速さ [rad/s]（返事の分解能が約0.1なので、それより大きく）
SERVO_TOLERANCE = 0.03     # 着いたとみなす誤差 [rad]（ESP32 が出している角度で見る）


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
            # 折り返しは返事のままの値で戻してから、出力軸の角度に直す（DM3519 は位置だけギヤの手前の角度で来る）
            self._turned += math.remainder(fb.position - self._raw, slots.POS_WRAP) / self.cfg.pos_ratio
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
    """PWM サーボ。位置は ESP32 が出している角度（実際の角度は測れない）。"""

    def __init__(self, cfg: AxisConfig):
        super().__init__(cfg)
        self.out: Optional[float] = None     # ESP32 が出している角度 [rad、ファームの角度]
        self.target: Optional[float] = None  # 送る角度。None の間は信号を出させない
        self.moving = False

    def on_feedback(self, deg: Optional[float], moving: bool) -> None:
        self.out = None if deg is None else math.radians(deg)
        self.moving = moving
        if self.target is None and self.out is not None:
            self.target = self.out  # ESP32 が既に出している角度を引き継ぐ（ノードだけ起動し直した時）

    def begin(self) -> None:
        """始動する時。まだ信号を出していなければ、start の位置から出す。"""
        if self.target is None:
            self.target = self.zero + self.sign * self.cfg.start

    def alive(self, now: float) -> bool:
        return True

    def ready(self) -> bool:
        return self.moving and self.out is not None

    def blocker(self, now: float) -> Optional[str]:
        return None

    def trouble(self, now: float) -> Optional[str]:
        return None

    def _at(self, raw: Optional[float]) -> Optional[float]:
        return None if raw is None else self.sign * (raw - self.zero)

    def position(self) -> Optional[float]:
        return self._at(self.out)

    def planned(self) -> Optional[float]:
        return self._at(self.target)

    def arrived(self) -> bool:
        return abs(self.goal - self.planned()) < 0.01 and abs(self.goal - self.position()) < SERVO_TOLERANCE

    def set_zero(self) -> None:
        pass  # 0 は robot.yaml の center で決まっている

    def drive(self, want: float, dt: float) -> None:
        super().drive(want, dt)
        if self.target is not None:
            self.target += self.sign * self.cmd * dt

    def state_text(self) -> str:
        return '信号なし' if self.out is None else '有効' if self.moving else '保持'


class DcAxis(Axis):
    """DC モータ。位置は分からない。cmd が出す電圧 [V]。"""

    def __init__(self, cfg: AxisConfig):
        super().__init__(cfg)
        self.out = 0.0
        self.moving = False

    def on_feedback(self, volt: float, moving: bool) -> None:
        self.out, self.moving = volt, moving

    def alive(self, now: float) -> bool:
        return True

    def ready(self) -> bool:
        return self.moving

    def blocker(self, now: float) -> Optional[str]:
        return None

    def trouble(self, now: float) -> Optional[str]:
        return None

    def position(self) -> Optional[float]:
        return None

    planned = position

    def arrived(self) -> bool:
        return True

    def set_zero(self) -> None:
        pass

    def state_text(self) -> str:
        v = self.sign * self.out
        return f'{v if abs(v) >= 0.05 else 0.0:+.1f}V'  # -0.0V と出さない


class Controller:
    def __init__(self, cfg: RobotConfig, mode: str):
        if mode not in cfg.modes:
            raise ValueError(f'mode は {", ".join(cfg.modes)} のどれかにしてください（今の値: {mode!r}）')
        self.cfg = cfg
        self.mode = cfg.modes[mode]
        kinds = {'damiao': DamiaoAxis, 'servo': ServoAxis, 'dc': DcAxis}
        self.axes: Dict[str, Axis] = {n: kinds[a.kind](a) for n, a in cfg.axes.items() if a.use}
        self._damiaos = {n: a for n, a in self.axes.items() if isinstance(a, DamiaoAxis)}
        self._servos = {n: a for n, a in self.axes.items() if isinstance(a, ServoAxis)}
        self._dcs = {n: a for n, a in self.axes.items() if isinstance(a, DcAxis)}
        self.running = False
        self._brake_until = -math.inf   # この時刻まで、止めた DAMIAO を速度0へ減速させる
        self._braking = False
        self._conflict: Optional[str] = None  # ノードの外で見つけた、運転してはいけない理由
        self.events: List[Tuple[str, str]] = []  # (重さ, 文)。ノードが取り出して表示する

        self._heartbeat = 0
        self._last_tick: Optional[float] = None
        self._pad: Optional[Pad] = None
        self._pad_time = -math.inf
        self._held: set = set()
        self._pressed: set = set()      # 前の tick から後に押されたボタン
        self._long: Dict[str, float] = {}  # 停止中に押し始めた時刻
        # 基板ごとの返事。DAMIAO は device_id の基板、DC・サーボは hand_device_id の基板（同じ番号なら1枚）
        self._boards = sorted({cfg.board_of(a.cfg) for a in self.axes.values()}) or [cfg.device_id]
        self._rx_times: Dict[int, float] = {d: -math.inf for d in self._boards}
        self._fbs: Dict[int, slots.Feedback] = {}
        self._started_at = 0.0
        self._all_ready = False

        self._seq: Optional[Sequence] = None
        self._step = -1
        self._step_started = 0.0
        self._dc_step: Dict[str, float] = {}  # 半自動の dc の動作で、今かけている電圧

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
                self._stop('options が押された', 'info', now)
        else:
            for b in ('options', 'share'):
                if b in new:
                    self._long[b] = now
        for b in list(self._long):
            if b not in held:
                del self._long[b]
        self._held, self._pad, self._pad_time = held, pad, now

    @property
    def boards(self) -> List[int]:
        """返事を待つ基板の番号。使う軸がつながっている基板だけ。"""
        return list(self._boards)

    def _role(self, dev: int) -> str:
        return 'DAMIAO' if dev == self.cfg.device_id else '手先'

    def board_name(self, dev: int) -> str:
        """文の主語にする基板の名前（後ろに「の返事」などを直接つなげる）。"""
        if len(self._boards) == 1:
            return 'ESP32 '
        return f'ESP32（{self._role(dev)}の基板 {dev}）'

    def _stale(self, now: float) -> List[int]:
        return [d for d in self._boards if now - self._rx_times[d] > RX_TIMEOUT_SEC]

    def on_feedback(self, data: Seq[int], now: float, device_id: Optional[int] = None) -> None:
        dev = self.cfg.device_id if device_id is None else device_id
        if dev not in self._rx_times:
            return  # 使う軸がつながっていない基板
        fb = slots.decode_feedback(data)
        if now - self._rx_times[dev] > RX_TIMEOUT_SEC:
            mine = [a for a in self.axes.values() if self.cfg.board_of(a.cfg) == dev]
            self._lose_zero(mine, f'{self.board_name(dev)}の返事が途切れた')
        prev = self._fbs.get(dev)
        old = prev.can if prev and dev == self.cfg.device_id else None  # CAN を使うのは DAMIAO の基板だけ
        if old and fb.can:
            if fb.can.bus_offs != old.bus_offs:
                self._event('warn', f'CAN が Bus-Off になったので戻しました（ESP32 の起動から{fb.can.bus_offs}回目）。'
                                    'CAN の線・終端・電源を点検')
            if fb.can.reinstalls != old.reinstalls:
                self._event('warn', f'CAN の送信が止まったので入れ直しました（ESP32 の起動から{fb.can.reinstalls}回目）')
        self._rx_times[dev], self._fbs[dev] = now, fb
        if dev == self.cfg.device_id:
            for a in self._damiaos.values():
                a.on_feedback(fb.motors[a.cfg.number], now)
        if dev == self.cfg.hand_device_id:
            for a in self._servos.values():
                a.on_feedback(fb.servo_deg[a.cfg.number], fb.moving)
            for a in self._dcs.values():
                a.on_feedback(fb.dc_volt[a.cfg.number], fb.moving)
        # ESC の電源が切れると ESC の中の位置が 0 に戻るので、返事が途絶えた DAMIAO の原点は捨てる
        self._lose_zero([a for a in self.axes.values() if not a.alive(now)], '返事が途切れた')

    # ---------------- 周期処理 ----------------

    def tick(self, now: float) -> List[int]:
        dt = 0.0 if self._last_tick is None else min(0.1, max(0.0, now - self._last_tick))
        self._last_tick = now
        pressed, self._pressed = self._pressed, set()
        if not self._fbs:
            return slots.encode_command(0)  # 生存カウンタ0 = 「何も変えない」。返事が来るまで待つ

        if self.running:
            reason = self._trouble(now)
            if reason:
                self._stop(reason, 'error', now)
        else:
            self._handle_long_press(now)

        self._heartbeat = slots.next_heartbeat(self._heartbeat)
        if self.running:
            self._drive(now, dt, pressed)
        else:
            self._brake(now, dt)
        return self._encode()

    def _encode(self) -> List[int]:
        damiao_on = self.running or self._braking
        vel = {a.cfg.number: a.sign * a.cmd for a in self._damiaos.values()} if damiao_on else {}
        deg = {a.cfg.number: math.degrees(a.target) for a in self._servos.values() if a.target is not None}
        volt = {a.cfg.number: a.sign * a.cmd for a in self._dcs.values()} if self.running else {}
        return slots.encode_command(self._heartbeat, vel, deg, volt, self.running)

    def shutdown_command(self) -> List[int]:
        """終了する時に送る「止まれ」。サーボはその角度を保つ。DAMIAO はすぐ脱力する。"""
        self.running = False
        self._brake_until, self._braking = -math.inf, False
        if not self._fbs:
            return slots.encode_command(0)
        self._heartbeat = slots.next_heartbeat(self._heartbeat)
        return self._encode()

    def commands(self, cmd: List[int]) -> Dict[int, List[int]]:
        """tick・shutdown_command の指令を、基板ごとに分ける。

        返事がまだ一度も来ていない基板には「何も変えない」（生存カウンタ0）を送る（サーボの角度を返事から
        引き継ぐ前に、信号を止めさせないため）。基板が2枚なら、それぞれにつながっていない物の値は消す
        （古い配線が残っていても、DAMIAO の基板から DC やサーボを動かさない）。"""
        out = {}
        for d in self._boards:
            if d not in self._fbs:
                out[d] = slots.encode_command(0)
                continue
            c = list(cmd)
            if d != self.cfg.device_id:
                c[:slots.MAX_MOTORS * slots.SLOTS_PER_MOTOR] = [0] * (slots.MAX_MOTORS * slots.SLOTS_PER_MOTOR)
            if d != self.cfg.hand_device_id:
                c[slots.SLOT_SERVO:slots.SLOT_DC + slots.MAX_DCS] = [0] * (slots.SLOT_DC + slots.MAX_DCS - slots.SLOT_SERVO)
                c[slots.SLOT_FLAGS] &= 1  # サーボに信号を出す印を消す（bit0 の「動かしてよい」は残す）
            out[d] = c
        return out

    def _handle_long_press(self, now: float) -> None:
        for button, action in (('options', self._try_start), ('share', self._set_zero)):
            since = self._long.get(button)
            if since is not None and now - since >= LONG_PRESS_SEC:
                del self._long[button]
                action(now)

    # ---------------- 始動・停止・原点 ----------------

    def blockers(self, now: float) -> List[str]:
        """始動できない理由。空なら始動できる。"""
        out = [self._conflict] if self._conflict else []
        if self._braking:
            out.append('止めたばかりで、DAMIAO を減速させている（約1秒待つ）')
        if now - self._pad_time > JOY_TIMEOUT_SEC:
            out.append('コントローラの入力が来ていない')
        elif not self._pad.sticks_neutral():
            out.append('スティックが倒れている')
        stale = self._stale(now)
        for d in stale:
            out.append(f'{self.board_name(d)}の返事が来ていない（USB と ros2can を確認）')
        if stale:
            return out
        for d in self._boards:
            fb = self._fbs[d]
            if not fb.link_alive or fb.latched:
                out.append(f'{self.board_name(d)}に指令が届いていない（ros2can のトピック通過と、ノードの二重起動を確認）')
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
        self._brake_until, self._braking = -math.inf, False
        self._started_at = now
        self._all_ready = False
        for a in self.axes.values():
            a.rest()
        for a in self._servos.values():
            a.begin()
        self._event('info', f'始動しました（{self.mode.name}）。options で停止')

    def _stop(self, reason: str, level: str, now: float) -> None:
        was_running, self.running = self.running, False
        self._seq = None
        self._dc_step = {}
        self._long.clear()
        brake = was_running and bool(self._damiaos) and self._can_brake(now)
        self._brake_until = now + BRAKE_SEC if brake else -math.inf
        self._braking = brake
        for a in self.axes.values():
            if brake and isinstance(a, DamiaoAxis):
                a.goal = None  # 今の速さは残し、_brake で0へ減速させる
            else:
                a.rest()
        self._event(level, f'停止しました: {reason}' + ('（DAMIAO は減速させてから脱力）' if brake else ''))

    def _can_brake(self, now: float) -> bool:
        """止めた DAMIAO を、減速させて踏ん張らせてよいか。DAMIAO・その基板に何かあった時と、
        ノードの二重起動を見つけた時は、すぐ脱力する。"""
        d = self.cfg.device_id
        fb = self._fbs.get(d)
        if self._conflict or fb is None or d in self._stale(now) or not fb.link_alive or fb.latched:
            return False
        return all(a.alive(now) and a.ready() for a in self._damiaos.values())

    def _brake(self, now: float, dt: float) -> None:
        """止めた後の BRAKE_SEC の間、DAMIAO を加速の上限で速度0へ減速させ、そのまま踏ん張らせる。"""
        self._braking = now < self._brake_until and self._can_brake(now)
        if not self._braking:
            self._brake_until = -math.inf
            for a in self._damiaos.values():
                a.cmd = 0.0
            return
        for a in self._damiaos.values():
            a.drive(0.0, dt)

    def set_conflict(self, text: Optional[str]) -> None:
        """ノードの外で見つけた、運転してはいけない理由（robot_node の二重起動など）。None で解除。"""
        self._conflict = text

    @property
    def conflict(self) -> Optional[str]:
        return self._conflict

    def _set_zero(self, now: float) -> None:
        dead = [self.board_name(d).strip() for d in self._stale(now)] + [a.cfg.label for a in self.axes.values() if not a.alive(now)]
        if dead:
            self._event('warn', '原点セットできません: 返事が来ていない ' + '、'.join(dead))
            return
        for a in self.axes.values():
            a.set_zero()
        self._event('info', '今の姿勢を原点にしました')

    def _lose_zero(self, axes: List[Axis], reason: str) -> None:
        lost = [a for a in axes if a.zeroed and a.zeroed_by_hand]
        for a in lost:
            a.clear_zero()
        if lost:
            self._event('warn', f'原点を取り消しました（{reason}）: ' + '、'.join(a.cfg.label for a in lost))

    def _trouble(self, now: float) -> Optional[str]:
        """運転を続けられない理由。無ければ None。"""
        if self._conflict:
            return self._conflict
        if now - self._pad_time > JOY_TIMEOUT_SEC:
            return 'コントローラの入力が途絶えた'
        stale = self._stale(now)
        if stale:
            return f'{self.board_name(stale[0])}の返事が途絶えた'
        for d in self._boards:
            fb = self._fbs[d]
            if not fb.link_alive or fb.latched:
                return f'{self.board_name(d)}が指令の途絶で止めた'
        for a in self.axes.values():
            why = a.trouble(now)
            if why:
                return f'{a.cfg.label} が{why}'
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
                for n, v in self._dc_step.items():
                    want[n] = v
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
                # DC は電圧なので、モードの速さを掛けない（低すぎると回り出さない）
                scale = 1.0 if isinstance(a, DcAxis) else self.mode.speed
                want[name] = max(-1.0, min(1.0, v)) * a.cfg.max_vel * scale
        for button, poses in self.mode.controls.toggle.items():
            if button in pressed:
                self._next_pose(poses)
        self._start_sequence(pressed, pad, now)

    def _next_pose(self, poses: List[Dict[str, float]]) -> None:
        """今いる（向かっている）姿勢の次へ。どれでもなければ最初の姿勢へ。"""
        def near(pose):
            return all(abs(p - (a.goal if a.goal is not None else a.position())) < 0.08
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
        self._dc_step = {}
        if self._step == len(self._seq.steps):
            self._event('info', f'半自動 {self._seq.name} が終わりました')
            self._seq = None
            return
        step = self._seq.steps[self._step]
        if 'move' in step:
            self._go(step['move'], step['speed'])
        if 'dc' in step:
            self._dc_step = {n: v for n, v in step['dc'].items() if n in self.axes}

    def _abort(self, reason: str) -> None:
        self._event('warn', f'半自動 {self._seq.name} を中止しました（{self._step + 1}番目の動作）: {reason}')
        self._seq = None
        self._dc_step = {}
        for a in self.axes.values():
            a.goal = None

    def _run_sequence(self, now: float) -> None:
        step = self._seq.steps[self._step]
        elapsed = now - self._step_started
        if 'wait' in step or 'dc' in step:
            if elapsed >= step.get('wait', step.get('sec')):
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
            where = f'{p * a.cfg.per_rad:+.1f}{a.cfg.unit}' if p is not None else \
                '' if isinstance(a, ServoAxis) else '原点なし'
            if isinstance(a, DcAxis):
                parts.append(f'{a.cfg.label}: {a.state_text()}')
                continue
            extra = f'（ファームの角度 {math.degrees(a.out):.1f}度）' if isinstance(a, ServoAxis) and a.out is not None else ''
            parts.append(f'{a.cfg.label}: {a.state_text()} {where}{extra}')
        hand, base = self._fbs.get(self.cfg.hand_device_id), self._fbs.get(self.cfg.device_id)
        if hand:
            parts.append(f'SW3: {"入" if hand.sw3 else "切"}')
        if base and base.can:
            parts.append('CAN: ' + base.can.text())
        if len(self._boards) > 1:
            parts.append('基板: ' + '、'.join(
                f'{self._role(d)}（{d}）' + ('返事あり' if now - self._rx_times[d] <= RX_TIMEOUT_SEC else '返事なし')
                for d in self._boards))
        return '\n  '.join(parts)
