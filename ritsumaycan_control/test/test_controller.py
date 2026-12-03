"""Controller だけの試験。ESP32・モータ・サーボは、指令どおりに動く簡単な代わりを使う。"""
import math

import pytest
from conftest import shipped

from ritsumaycan_control import config, slots
from ritsumaycan_control.controller import Controller
from ritsumaycan_control.pad import _BUTTONS, _DPAD, _STICKS

DT = 0.02
Z, PUSH, RT, LT, CT = 2, 3, 4, 5, 6  # サーボ番号


class Rig:
    def __init__(self, raw, mode='taiken', active=()):
        self.cfg = config.parse(raw)
        self.mode = mode
        self.c = Controller(self.cfg, mode)
        self.now = 100.0
        self.sticks, self.held = {}, set()
        self.pos = {1: 0.0, 2: 0.0}
        self.vel = {1: 0.0, 2: 0.0}
        self.state = {1: 0, 2: 0}
        self.servo = {n: 2048.0 + 10 * n for n in range(1, 9)}
        self.active = set(active)
        self.offline, self.faulty, self.stuck = set(), set(), set()
        self.reason = 0
        self.count = 0
        self.joy_on = self.rx_on = True
        self.dead_motor = None
        self.out = [0] * 24
        self.log = []
        self.run(0.3)

    def step(self):
        self.now += DT
        if self.joy_on:
            axes, buttons = [0.0] * 8, [0] * 13
            for n, v in self.sticks.items():
                axes[_STICKS[n][0]] = v * _STICKS[n][1]
            for n in self.held:
                if n in _DPAD:
                    axes[_DPAD[n][0]] = _DPAD[n][1]
                else:
                    buttons[_BUTTONS[n]] = 1
            self.c.on_joy(axes, buttons, self.now)
        if self.rx_on:
            self.count += 1
            rx = [0] * 24
            for m in (1, 2):
                b = (m - 1) * 6
                if m != self.dead_motor:
                    rx[b + 1] = self.count
                rx[b] = self.state[m]
                rx[b + 3] = round(math.remainder(self.pos[m], 25.0) * 1000)
                rx[b + 4] = round(self.vel[m] * 100)
            for n, v in self.servo.items():
                rx[slots.SLOT_SERVO + n - 1] = round(v)
            online = set(self.servo) - self.offline
            rx[slots.SLOT_SERVO_STATE] = sum(1 << n - 1 for n in self.active) | sum(1 << n + 7 for n in online)
            rx[slots.SLOT_SERVO_MASK] = sum(1 << n - 1 for n in self.faulty) | 35 << 8
            rx[slots.SLOT_FLAGS] = 1 | self.reason << 8
            rx = [v - 0x10000 if v > 0x7FFF else v for v in rx]  # int16 で届く
            self.c.on_feedback(rx, self.now)
        self.out = self.c.tick(self.now)
        assert all(-32768 <= v <= 32767 for v in self.out)
        for m in (1, 2):
            b = (m - 1) * 6
            if self.state[m] in (0, 1):
                self.state[m] = self.out[b]
            self.vel[m] = self.out[b + 1] * 0.01 if self.state[m] == 1 else 0.0
            self.pos[m] += self.vel[m] * DT
        if self.out[slots.SLOT_HEARTBEAT]:
            for n in self.servo:
                if n in self.offline | self.faulty:
                    self.active.discard(n)
                elif self.out[slots.SLOT_SERVO_MASK] >> n - 1 & 1:
                    self.active.add(n)
                else:
                    self.active.discard(n)
                if n in self.active and self.moving_flag and n not in self.stuck:
                    d = self.out[slots.SLOT_SERVO + n - 1] - self.servo[n]
                    self.servo[n] += max(-60, min(60, d))
        self.log += [t for _, t in self.c.events]
        self.c.events.clear()

    def run(self, sec):
        for _ in range(round(sec / DT)):
            self.step()

    def tap(self, *names, sec=0.06):
        self.held |= set(names)
        self.run(sec)
        self.held -= set(names)
        self.run(DT)

    def start(self, zero=True):
        if zero:
            self.tap('share', sec=1.1)
        self.tap('options', sec=1.1)
        self.run(0.1)
        assert self.c.running, self.log

    def at(self, name):
        a = self.c.axes[name]
        return a.position() * a.cfg.per_rad

    @property
    def moving_flag(self):
        return bool(self.out[slots.SLOT_FLAGS] & 1)

    @property
    def stopped(self):
        return self.out[:slots.SLOT_SERVO] == [0] * slots.SLOT_SERVO and not self.moving_flag

    @property
    def hold(self):
        return self.out[slots.SLOT_SERVO_MASK]


# ---------------- 始動・停止 ----------------

def test_nothing_moves_before_start(raw):
    r = Rig(raw)
    r.sticks = {'left_x': 1.0, 'right_y': -1.0}
    r.held = {'triangle'}
    r.run(1.0)
    assert r.stopped and r.hold == 0 and not r.c.running


def test_start_needs_long_press_neutral_sticks_and_zero(raw):
    r = Rig(raw)
    r.tap('options', sec=0.5)
    assert not r.c.running
    r.tap('options', sec=1.1)
    assert not r.c.running and '原点セット' in r.log[-1] and '手先の上下Z' in r.log[-1] and '手首' not in r.log[-1]
    r.tap('share', sec=1.1)
    r.sticks = {'left_x': 1.0}
    r.tap('options', sec=1.1)
    assert not r.c.running and 'スティック' in r.log[-1]
    r.sticks = {}
    before = dict(r.servo)
    r.tap('options', sec=1.1)
    r.run(1.0)
    assert r.c.running and r.hold == 0xFF
    assert r.servo == pytest.approx(before, abs=1)  # 力が入るだけで、動かない


def _options(r): r.tap('options')
def _joy(r): r.joy_on = False
def _usb(r): r.rx_on = False
def _esc(r): r.dead_motor = 2
def _fault(r): r.state[1] = 10
def _servo_gone(r): r.offline = {4}


def _servo_fault(r):
    r.faulty, r.reason = {Z}, 9


@pytest.mark.parametrize('what, word', [
    (_options, 'options'), (_joy, 'コントローラ'), (_usb, 'ESP32'), (_esc, '根本の回転'), (_fault, '過電流'),
    (_servo_gone, '右ハンドの旋回'), (_servo_fault, '手先の上下Z が止まった（力のかけすぎ）')])
def test_every_trouble_stops_and_does_not_restart_by_itself(raw, what, word):
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 0.5, 'right_y': -0.5}
    r.run(0.3)
    assert not r.stopped and r.moving_flag
    what(r)
    r.run(0.7)
    assert r.stopped and any(word in t for t in r.log if t.startswith('停止しました')), r.log
    assert r.hold == 0xFF  # 止めても、サーボの力は抜かない（Z が落ちる）
    r.joy_on = r.rx_on = True
    r.dead_motor, r.state[1] = None, 0
    r.offline, r.faulty = set(), set()
    r.run(2.0)  # スティックは倒したまま
    assert r.stopped and not r.c.running


def test_stop_press_does_not_count_as_the_next_start(raw):
    r = Rig(raw)
    r.start()
    r.tap('options', sec=3.0)
    assert not r.c.running


def test_ps_releases_the_servos_and_start_takes_hold_where_they_are(raw):
    r = Rig(raw)
    r.start()
    r.tap('options')
    assert r.hold == 0xFF
    r.tap('ps', sec=1.1)
    assert r.hold == 0
    r.servo[Z] -= 300  # 手で下げる
    r.run(0.2)
    r.tap('options', sec=1.1)
    r.run(1.0)
    assert r.c.running and r.servo[Z] == pytest.approx(2048 + 10 * Z - 300, abs=1)


def test_restarted_node_does_not_drop_the_hand(raw):
    """ノードだけ起動し直した時、返事が来る前は何も変えず、来たら今保っているサーボを保ち続ける。"""
    c = Controller(config.parse(raw), 'taiken')
    assert c.tick(0.0) == [0] * 24       # 生存カウンタ0 = ESP32 は「PCがいない」と見て、力を変えない
    r = Rig(raw, active={1, 2, 3})
    assert r.hold == 0b111 and r.stopped


def test_wrong_controller_is_not_used(raw):
    r = Rig(raw)
    r.joy_on = False
    r.run(1.0)
    r.c.on_joy([0.0] * 6, [0] * 10, r.now)
    r.step()
    assert any('軸が6本' in t for t in r.log) and not r.c.running


# ---------------- 手動 ----------------

def test_manual_speed_scale_and_acceleration(raw):
    raw['axes']['r']['range'] = None
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0}
    r.run(0.1)
    assert 0 < r.vel[1] <= 10.0 * 0.12 + 0.01   # max_acc を超えて加速しない
    r.run(1.0)
    assert r.vel[1] == pytest.approx(3.0 * 0.5)  # max_vel × taiken の speed
    assert r.vel[2] == 0.0
    r.sticks = {}
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.state[1] == 1   # 離したら速度0で踏ん張る（脱力しない）


def test_servo_speed_and_hold(raw):
    r = Rig(raw)
    r.start()
    r.sticks = {'right_y': -1.0}
    r.run(1.0)
    z = r.at('z')
    r.run(1.0)
    assert r.at('z') - z == pytest.approx(-50 * 0.5, abs=1.0)   # max_vel × speed [mm/s]
    r.sticks = {}
    r.run(0.5)
    z = r.servo[Z]
    r.run(1.0)
    assert r.servo[Z] == z and r.servo[1] == 2058


def test_one_button_moves_both_hands_symmetrically(raw):
    r = Rig(raw, 'jitsuen')
    r.start()
    a = dict(r.servo)
    r.held = {'r1', 'right'}
    r.run(0.5)
    assert r.servo[RT] - a[RT] > 100 and r.servo[LT] - a[LT] == pytest.approx(a[RT] - r.servo[RT], abs=2)


def test_invert_flips_command_and_position(raw):
    raw['axes']['r'].update(invert=True, range=None)
    raw['axes']['z']['invert'] = True
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0, 'right_y': -1.0}
    z = r.servo[Z]
    r.run(1.0)
    assert r.vel[1] < 0 and r.c.axes['r'].position() > 0
    assert r.servo[Z] > z and r.at('z') < 0


def test_deadman(raw):
    r = Rig(raw, 'jitsuen')
    r.start()
    z = r.servo[Z]
    r.sticks = {'left_y': 1.0, 'right_y': -1.0}
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.servo[Z] == z
    r.held = {'r1'}
    r.run(0.3)
    assert r.vel[1] > 1.0 and r.servo[Z] < z
    r.held = set()
    r.run(0.5)
    z = r.servo[Z]
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.servo[Z] == z and r.c.running


def test_range_stops_at_the_end_and_lets_it_come_back(raw):
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0, 'right_y': -1.0}
    r.run(5.0)
    assert 1.4 < r.pos[1] <= 1.5 + 0.01 and -130.5 < r.at('z') < -127
    r.sticks = {'left_y': -1.0, 'right_y': 1.0}
    r.run(0.5)
    assert r.pos[1] < 1.3 and r.at('z') > -120


def test_single_turn_servo_outside_its_range_only_comes_back(raw):
    r = Rig(raw, 'jitsuen')
    r.servo[RT] = 2048 + 700  # 約61度。range は ±45度
    r.start()
    assert r.servo[RT] == 2748
    r.held = {'r1', 'right'}
    r.run(1.0)
    assert r.servo[RT] <= 2748
    r.held = {'r1', 'left'}
    r.run(1.0)
    assert r.servo[RT] < 2300


def test_target_does_not_run_away_from_a_blocked_servo(raw):
    r = Rig(raw)
    r.start()
    r.stuck = {Z}
    r.sticks = {'right_y': -1.0}
    r.run(3.0)
    lead = r.servo[Z] - r.out[slots.SLOT_SERVO + Z - 1]
    assert 300 < lead < 420
    r.sticks = {'right_y': 1.0}
    r.run(1.0)
    assert r.out[slots.SLOT_SERVO + Z - 1] > r.servo[Z] - lead


def test_zero_is_dropped_when_the_count_may_be_lost(raw):
    r = Rig(raw)
    r.tap('share', sec=1.1)
    assert all(r.c.axes[n].zeroed for n in ('theta', 'r', 'z', 'push', 'wrist'))
    r.dead_motor = 2
    r.offline = {Z, 1}
    r.run(0.7)
    assert {n for n, a in r.c.axes.items() if not a.zeroed} == {'theta', 'z'}  # 手首は1回転なので消えない


def test_position_follows_past_the_wrap(raw):
    raw['axes']['r'].update(range=None, max_vel=10.0)
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0}
    r.run(4.0)
    assert r.pos[1] > 25.0
    assert r.c.axes['r'].position() == pytest.approx(r.pos[1], abs=0.5)


# ---------------- 姿勢の切り替え・半自動 ----------------

def test_toggle_goes_between_poses_and_yields_to_the_hand(raw):
    raw['controls']['kantan']['hold']['up'] = {'center_tilt': 1}
    r = Rig(raw)
    r.start()
    for want in (0, 45, 0):  # どの姿勢でもない角度から始めたので、まず最初の姿勢へ
        r.tap('circle')
        r.run(3.0)
        assert r.at('center_tilt') == pytest.approx(want, abs=1.5)
    r.tap('circle')
    r.run(0.5)
    r.tap('up', sec=0.1)
    r.run(0.5)
    here = r.at('center_tilt')
    r.run(1.0)
    assert r.at('center_tilt') == here and 1 < here < 40


def test_sequence_runs_to_the_end(raw):
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(2.5)
    assert r.pos[1] == pytest.approx(1.0, abs=0.05) and r.pos[2] == pytest.approx(-0.5, abs=0.05)
    r.run(3.0)
    assert '終わりました' in r.log[-1] and r.at('z') == pytest.approx(-5, abs=1) and r.c.running


def test_sequence_aborts_when_it_never_arrives(raw):
    r = Rig(raw)
    r.start()
    r.stuck = {Z}
    r.tap('square')
    r.run(5.0)
    assert '着かなかった' in r.log[-1] and r.vel[1] == 0.0


@pytest.mark.parametrize('touch', [{'sticks': {'left_x': 0.5}}, {'held': {'l1'}}])
def test_touching_the_pad_aborts_the_sequence(raw, touch):
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(0.2)
    assert r.vel[1] > 0
    for k, v in touch.items():
        setattr(r, k, v)
    r.run(0.5)
    z = r.servo[Z]
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.servo[Z] == z and any('中止' in t for t in r.log) and r.c.running


# ---------------- 同梱の設定 ----------------

def test_shipped_settings_move_in_mm_and_degrees():
    r = Rig(shipped(), 'jitsuen')
    r.start()
    r.held = {'r1'}
    r.sticks = {'left_x': 1.0}
    r.run(0.8)
    assert r.vel[2] == pytest.approx(45 / 120 * 2 * math.pi, abs=0.02) and r.vel[1] == 0.0
    r.run(3.0)
    assert 57 < r.at('theta') < 60.5
    r.sticks = {'left_y': 1.0, 'right_y': -1.0, 'right_x': 1.0}
    r.run(6.0)
    assert 295 < r.at('r') < 300.5 and -130.5 < r.at('z') < -127 and 87 < r.at('wrist') < 91
    assert 'サーボの最高温度 35℃' in r.c.status(r.now)


def test_arm_works_without_the_hand():
    d = shipped()
    for a in d['axes'].values():
        a['use'] = 'damiao' in a
    r = Rig(d, 'jitsuen')
    r.offline = set(range(1, 9))
    r.start()
    r.held, r.sticks = {'r1', 'up'}, {'left_x': 1.0, 'right_y': 1.0}
    r.run(0.5)
    assert r.vel[2] > 0 and r.hold == 0


def test_heartbeat_never_zero_and_always_changes():
    v, seen = 0, []
    for _ in range(slots.HEARTBEAT_MAX + 5):
        n = slots.next_heartbeat(v)
        assert n != v and 1 <= n <= slots.HEARTBEAT_MAX
        seen.append(n)
        v = n
    assert seen[-5:] == [1, 2, 3, 4, 5]
