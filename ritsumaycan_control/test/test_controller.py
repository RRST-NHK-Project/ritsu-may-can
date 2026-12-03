"""Controller だけの試験。ESP32 とモータは、速度指令どおりに回る簡単な代わりを使う。"""
import math

import pytest

from ritsumaycan_control import config, slots
from ritsumaycan_control.controller import Controller
from ritsumaycan_control.pad import _BUTTONS, _DPAD, _STICKS

DT = 0.02


class Rig:
    def __init__(self, raw, mode='taiken'):
        self.cfg = config.parse(raw)
        self.c = Controller(self.cfg, mode)
        self.now = 100.0
        self.sticks, self.held = {}, set()
        self.pos = {1: 0.0, 2: 0.0}
        self.vel = {1: 0.0, 2: 0.0}
        self.state = {1: 0, 2: 0}
        self.count = 0
        self.joy_on = self.rx_on = True
        self.dead_motor = None
        self.sw2 = False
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
            rx[slots.SLOT_SWITCH] = int(self.sw2)
            rx[slots.SLOT_FLAGS] = 1
            self.c.on_feedback(rx, self.now)
        self.out = self.c.tick(self.now)
        for m in (1, 2):
            b = (m - 1) * 6
            if self.state[m] in (0, 1):
                self.state[m] = self.out[b]
            self.vel[m] = self.out[b + 1] * 0.01 if self.state[m] == 1 else 0.0
            self.pos[m] += self.vel[m] * DT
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

    @property
    def stopped(self):
        return self.out[:slots.SLOT_HEARTBEAT] == [0] * slots.SLOT_HEARTBEAT


def test_nothing_moves_before_start(raw):
    r = Rig(raw)
    r.sticks = {'left_x': 1.0}
    r.held = {'up', 'circle'}
    r.run(1.0)
    assert r.stopped and not r.c.running


def test_start_needs_long_press_neutral_sticks_and_zero(raw):
    r = Rig(raw)
    r.tap('options', sec=0.5)
    assert not r.c.running
    r.tap('options', sec=1.1)
    assert not r.c.running and '原点セット' in r.log[-1]
    r.tap('share', sec=1.1)
    r.sticks = {'left_x': 1.0}
    r.tap('options', sec=1.1)
    assert not r.c.running and 'スティック' in r.log[-1]
    r.sticks = {}
    r.tap('options', sec=1.1)
    assert r.c.running


def test_manual_speed_scale_and_acceleration(raw):
    raw['damiao']['dm2325']['range'] = None
    r = Rig(raw)
    r.start()
    r.sticks = {'left_x': 1.0}
    r.run(0.1)
    assert 0 < r.vel[1] <= 10.0 * 0.12 + 0.01   # max_acc を超えて加速しない
    r.run(1.0)
    assert r.vel[1] == pytest.approx(3.0 * 0.5)  # max_vel × taiken の speed
    assert r.vel[2] == 0.0
    r.sticks = {}
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.state[1] == 1   # 離したら速度0で踏ん張る（脱力しない）


def test_dc_and_servo_buttons(raw):
    r = Rig(raw)
    r.start()
    r.held = {'up'}
    r.run(0.1)
    assert r.out[slots.SLOT_DC1] == 300
    r.held = {'down', 'triangle'}
    r.run(0.1)
    assert r.out[slots.SLOT_DC1:slots.SLOT_DC1 + 2] == [-300, 300]
    r.held = set()
    assert r.out[slots.SLOT_SERVO] == 1200
    r.tap('circle')
    assert r.out[slots.SLOT_SERVO] == 900 and r.out[slots.SLOT_DC1] == 0
    r.tap('circle')
    assert r.out[slots.SLOT_SERVO] == 1200


def test_invert_flips_command_and_position(raw):
    raw['damiao']['dm2325'].update(invert=True, range=None)
    r = Rig(raw)
    r.start()
    r.sticks = {'left_x': 1.0}
    r.run(1.0)
    assert r.vel[1] < 0 and r.c.axes['dm2325'].position > 0


def test_deadman(raw):
    r = Rig(raw, 'jitsuen')
    r.start()
    r.sticks = {'left_x': 1.0}
    r.run(0.5)
    assert r.vel[1] == 0.0
    r.held = {'r1'}
    r.run(0.3)
    assert r.vel[1] > 1.0
    r.held = set()
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.c.running


def test_range_stops_at_the_end_and_lets_it_come_back(raw):
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_x': 1.0}
    r.run(4.0)
    assert 1.4 < r.pos[1] <= 1.5 + 0.01
    r.sticks = {'left_x': -1.0}
    r.run(0.5)
    assert r.pos[1] < 1.3


def _options(r): r.tap('options')
def _joy(r): r.joy_on = False
def _usb(r): r.rx_on = False
def _esc(r): r.dead_motor = 2
def _fault(r): r.state[1] = 10


@pytest.mark.parametrize('what, word', [
    (_options, 'options'), (_joy, 'コントローラ'), (_usb, 'ESP32'), (_esc, 'DM3519'), (_fault, '過電流')])
def test_every_trouble_stops_and_does_not_restart_by_itself(raw, what, word):
    r = Rig(raw)
    r.start()
    r.sticks = {'left_x': 0.5}
    r.held = {'up'}
    r.run(0.3)
    assert not r.stopped
    what(r)
    r.run(0.7)
    assert r.stopped and any(word in t for t in r.log if t.startswith('停止しました'))
    r.joy_on = r.rx_on = True
    r.dead_motor = None
    r.state[1] = 0
    r.run(2.0)  # スティックとボタンは押したまま
    assert r.stopped and not r.c.running


def test_stop_press_does_not_count_as_the_next_start(raw):
    r = Rig(raw)
    r.start()
    r.tap('options', sec=3.0)
    assert not r.c.running


def test_zero_is_dropped_when_the_motor_may_have_lost_power(raw):
    r = Rig(raw)
    r.tap('share', sec=1.1)
    assert r.c.axes['dm3519'].zeroed
    r.dead_motor = 2
    r.run(0.7)
    assert not r.c.axes['dm3519'].zeroed and r.c.axes['dm2325'].zeroed


def test_position_follows_past_the_wrap(raw):
    raw['damiao']['dm2325']['range'] = None
    raw['damiao']['dm2325']['max_vel'] = 10.0
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_x': 1.0}
    r.run(4.0)
    assert r.pos[1] > 25.0
    assert r.c.axes['dm2325'].position == pytest.approx(r.pos[1], abs=0.5)


def test_sequence_runs_to_the_end(raw):
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(1.6)  # move に約0.9秒、servo に0.3秒。dc の途中
    assert r.pos[1] == pytest.approx(1.0, abs=0.05) and r.pos[2] == pytest.approx(-0.5, abs=0.05)
    assert r.c.servo_name == 'close' and r.out[slots.SLOT_DC1] == 250
    r.sw2 = True
    r.run(0.5)
    assert r.out[slots.SLOT_DC1] == 0 and '終わりました' in r.log[-1] and r.c.running


def test_sequence_aborts_when_the_switch_never_comes(raw):
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(5.0)
    assert r.out[slots.SLOT_DC1] == 0 and 'sw2' in r.log[-1]


@pytest.mark.parametrize('touch', [{'sticks': {'right_y': 0.5}}, {'held': {'l1'}}])
def test_touching_the_pad_aborts_the_sequence(raw, touch):
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(0.2)
    assert r.vel[1] > 0
    for k, v in touch.items():
        setattr(r, k, v)
    r.run(0.5)
    assert r.vel[1] == 0.0 and any('中止' in t for t in r.log) and r.c.running


def test_heartbeat_never_zero_and_always_changes():
    v, seen = 0, []
    for _ in range(slots.HEARTBEAT_MAX + 5):
        n = slots.next_heartbeat(v)
        assert n != v and 1 <= n <= slots.HEARTBEAT_MAX
        seen.append(n)
        v = n
    assert seen[-5:] == [1, 2, 3, 4, 5]


def test_wrong_controller_is_not_used(raw):
    r = Rig(raw)
    r.joy_on = False
    r.run(1.0)
    r.c.on_joy([0.0] * 6, [0] * 10, r.now)
    r.step()
    assert any('軸が6本' in t for t in r.log) and not r.c.running
