"""Controller だけの試験。ESP32・モータ・サーボは、指令どおりに動く簡単な代わりを使う。"""
import math

import pytest
from conftest import shipped

from ritsumaycan_control import config, slots
from ritsumaycan_control.controller import Controller
from ritsumaycan_control.pad import _BUTTONS, _DPAD, _STICKS

DT = 0.02
HAND, Z = 1, 2           # サーボ番号
RIGHT, LEFT = 1, 2       # DC の番号


class Rig:
    def __init__(self, raw, mode='taiken', servo_out=None):
        self.cfg = config.parse(raw)
        self.c = Controller(self.cfg, mode)
        self.now = 100.0
        self.sticks, self.held = {}, set()
        self.pos = {1: 0.0, 2: 0.0}   # 出力軸の位置
        self.vel = {1: 0.0, 2: 0.0}
        # 位置の返事が出力軸の何倍で来るか（DM3519 はギヤの手前の角度で返す）
        self.pos_ratio = {a.number: a.pos_ratio for a in self.cfg.axes.values() if a.kind == 'damiao'}
        self.state = {1: 0, 2: 0}
        self.servo = dict(servo_out or {})   # ESP32 が出している角度 [度]。無ければまだ出していない
        self.volt = {1: 0.0, 2: 0.0}
        self.count = 0
        self.joy_on = self.rx_on = True
        self.boards_on = list(self.c.boards)   # 返事を送る基板
        self.dead_motor = None
        self.out = [0] * 24
        self.cmds = {}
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
                rx[b + 3] = round(math.remainder(self.pos[m] * self.pos_ratio.get(m, 1.0), 25.0) * 1000)
                rx[b + 4] = round(self.vel[m] * 100)
            for n in (1, 2):
                rx[slots.SLOT_SERVO + n - 1] = round(self.servo[n] * 10) if n in self.servo else -1
                rx[slots.SLOT_DC + n - 1] = round(self.volt[n] * 1000)
            rx[slots.SLOT_FLAGS] = 1 | (2 if self.moving_flag else 0)
            # 基板が2枚でも同じ返事を両方から送る（各基板の返事のうち、その基板につないだ物の値だけが使われる）
            for d in self.boards_on:
                self.c.on_feedback(rx, self.now, d)
        cmds = self.c.commands(self.c.tick(self.now))
        self.cmds = cmds
        base, hand = cmds.get(self.cfg.device_id), cmds.get(self.cfg.hand_device_id)
        # 2枚の指令を1つに重ねて、以下はモータ・サーボ・DC が1つの指令を受け取ったように進める
        self.out = list(base or hand)
        if base and hand:
            self.out[slots.SLOT_SERVO:slots.SLOT_DC + 2] = hand[slots.SLOT_SERVO:slots.SLOT_DC + 2]
            self.out[slots.SLOT_FLAGS] = base[slots.SLOT_FLAGS] | hand[slots.SLOT_FLAGS]
        assert all(-32768 <= v <= 32767 for v in self.out)
        for m in (1, 2):
            b = (m - 1) * 6
            if self.state[m] in (0, 1):
                self.state[m] = self.out[b]
            self.vel[m] = self.out[b + 1] * 0.01 if self.state[m] == 1 else 0.0
            self.pos[m] += self.vel[m] * DT
        if self.out[slots.SLOT_HEARTBEAT]:
            flags = self.out[slots.SLOT_FLAGS]
            for n in (1, 2):
                if self.moving_flag and flags >> n & 1:
                    want = self.out[slots.SLOT_SERVO + n - 1] / 10
                    self.servo[n] = want if n not in self.servo else self.servo[n] + max(-3.6, min(3.6, want - self.servo[n]))
                self.volt[n] = self.out[slots.SLOT_DC + n - 1] / 1000 if self.moving_flag else 0.0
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
        return (self.out[:slots.SLOT_SERVO] == [0] * slots.SLOT_SERVO and not self.moving_flag
                and self.out[slots.SLOT_DC:slots.SLOT_DC + 2] == [0, 0])


# ---------------- 始動・停止 ----------------

def test_nothing_moves_before_start(raw):
    r = Rig(raw)
    r.sticks = {'left_x': 1.0, 'right_x': -1.0}
    r.held = {'circle'}
    r.run(1.0)
    assert r.stopped and not r.c.running and r.servo == {}  # サーボへは、始動するまで信号を出さない


def test_start_needs_long_press_neutral_sticks_and_zero(raw):
    r = Rig(raw)
    r.tap('options', sec=0.5)
    assert not r.c.running
    r.tap('options', sec=1.1)
    assert not r.c.running and '原点セット' in r.log[-1] and '腕の伸縮r' in r.log[-1] and '手先' not in r.log[-1]
    r.tap('share', sec=1.1)
    r.sticks = {'left_x': 1.0}
    r.tap('options', sec=1.1)
    assert not r.c.running and 'スティック' in r.log[-1]
    r.sticks = {}
    r.tap('options', sec=1.1)
    r.run(0.5)
    assert r.c.running and r.servo == {HAND: 135.0, Z: 135.0}  # 初めは start（原点から0度）= center へ


def _options(r): r.tap('options')
def _joy(r): r.joy_on = False
def _usb(r): r.rx_on = False
def _esc(r): r.dead_motor = 2
def _fault(r): r.state[1] = 10


@pytest.mark.parametrize('what, word', [
    (_options, 'options'), (_joy, 'コントローラ'), (_usb, 'ESP32'), (_esc, '根本の回転'), (_fault, '過電流')])
def test_every_trouble_stops_and_does_not_restart_by_itself(raw, what, word):
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 0.5, 'right_x': 0.5}
    r.held = {'circle'}
    r.run(0.3)
    assert not r.stopped and r.moving_flag and r.volt[RIGHT] > 0
    what(r)
    r.run(1.8)  # 途絶の判定に0.5秒。DAMIAO 以外の理由で止めた時は、さらに1秒減速させてから脱力する
    assert r.stopped and any(word in t for t in r.log if t.startswith('停止しました')), r.log
    hand = r.servo[HAND]
    r.joy_on = r.rx_on = True
    r.dead_motor, r.state[1] = None, 0
    r.run(2.0)  # スティックとボタンは押したまま
    assert r.stopped and not r.c.running and r.servo[HAND] == hand  # サーボはその角度を保つ


def _hand_board_silent(r): r.boards_on.remove(HAND_ID)


@pytest.mark.parametrize('what', [_options, _joy, _hand_board_silent])
def test_stop_brakes_damiao_then_relaxes(raw, what):
    """運転中に止めたら、DAMIAO は惰性で振れないよう速度0まで減速して約1秒踏ん張り、その後に脱力する。"""
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0}
    r.held = {'circle'}
    r.run(0.5)
    v = r.vel[1]
    assert v > 1.0
    what(r)
    for _ in range(100):
        if not r.c.running:
            break
        r.step()
    assert not r.c.running and '減速' in r.log[-1], r.log
    assert r.out[0] == slots.MODE_VEL and 0.0 < r.vel[1] < v  # 脱力せず、減速している
    assert not r.moving_flag and r.volt == {RIGHT: 0.0, LEFT: 0.0}  # DC はすぐ止まる
    r.run(0.4)
    assert r.out[0] == slots.MODE_VEL and r.vel[1] == 0.0  # 速度0で踏ん張っている
    assert '減速' in r.c.status(r.now)
    r.run(0.7)
    assert r.out[:slots.SLOT_SERVO] == [0] * slots.SLOT_SERVO  # 脱力した


@pytest.mark.parametrize('what', [_esc, _fault, _usb])
def test_damiao_trouble_relaxes_at_once(raw, what):
    """DAMIAO か、その基板に何かあって止めた時は、減速させずにすぐ脱力する。"""
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0}
    r.run(0.5)
    what(r)
    for _ in range(100):
        if not r.c.running:
            break
        r.step()
    assert not r.c.running and '減速' not in r.log[-1], r.log
    assert r.out[:slots.SLOT_SERVO] == [0] * slots.SLOT_SERVO


def test_second_robot_node_stops_and_blocks_start(raw):
    """ノードが二重起動を見つけたら、すぐ脱力して止め、解消するまで始動させない。"""
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0}
    r.run(0.3)
    r.c.set_conflict('二重起動')
    r.run(0.1)
    assert not r.c.running and r.out[:slots.SLOT_SERVO] == [0] * slots.SLOT_SERVO
    r.sticks = {}
    r.tap('options', sec=1.1)
    assert not r.c.running and '二重起動' in r.log[-1]
    r.c.set_conflict(None)
    r.tap('options', sec=1.1)
    r.run(0.1)
    assert r.c.running


def test_stop_press_does_not_count_as_the_next_start(raw):
    r = Rig(raw)
    r.start()
    r.tap('options', sec=3.0)
    assert not r.c.running


def test_restarted_node_keeps_the_servo_angle(raw):
    """ノードだけ起動し直した時、返事が来る前は何も変えず、来たら ESP32 が出している角度を引き継ぐ。"""
    c = Controller(config.parse(raw), 'taiken')
    assert c.tick(0.0) == [0] * 24       # 生存カウンタ0 = ESP32 は「PCがいない」と見て、何も変えない
    r = Rig(raw, servo_out={HAND: 170.0})
    assert r.out[slots.SLOT_SERVO] == 1700 and r.stopped
    r.start()
    r.run(0.5)
    assert r.servo[HAND] == 170.0  # 始動しても start へ跳ばない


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
    r.sticks = {'right_x': 1.0}
    r.run(1.0)
    a = r.at('hand')
    r.run(1.0)
    assert r.at('hand') - a == pytest.approx(60 * 0.5, abs=1.0)   # max_vel × speed [度/s]
    r.sticks = {}
    r.run(0.5)
    a = r.servo[HAND]
    r.run(1.0)
    assert r.servo[HAND] == a


def test_arms_run_only_while_held_at_full_voltage(raw):
    r = Rig(raw)
    r.start()
    r.held = {'circle'}
    r.run(0.3)
    assert r.volt == {RIGHT: 2.0, LEFT: -2.0}  # taiken の速さ 0.5 は掛けない。左は invert
    r.held = {'cross'}
    r.run(0.3)
    assert r.volt == {RIGHT: -2.0, LEFT: 2.0}
    r.held = set()
    r.run(0.2)
    assert r.volt == {RIGHT: 0.0, LEFT: 0.0}


def test_shipped_arms_use_only_enc2():
    """出荷の robot.yaml（2026-12-13 の配線、MD の信号は ENC2 の1組だけ）では、○・× で DC2 だけに出す。"""
    r = Rig(shipped())
    assert 'right_arm' not in r.c.axes
    r.start()
    r.held = {'circle'}
    r.run(0.3)
    assert r.volt == {RIGHT: 0.0, LEFT: 2.0}
    r.held = {'cross'}
    r.run(0.3)
    assert r.volt == {RIGHT: 0.0, LEFT: -2.0}


def test_one_arm_at_a_time_mode(raw):
    r = Rig(raw, 'ude')
    r.start()
    r.held = {'r1', 'triangle'}
    r.run(0.3)
    assert r.volt == {RIGHT: 0.0, LEFT: -2.0}


def test_deadman(raw):
    r = Rig(raw, 'jitsuen')
    r.start()
    r.sticks = {'left_y': 1.0}
    r.held = {'circle'}
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.volt[RIGHT] == 0.0
    r.held = {'r1', 'circle'}
    r.run(0.3)
    assert r.vel[1] > 1.0 and r.volt[RIGHT] == 2.0
    r.held = set()
    r.run(0.5)
    assert r.vel[1] == 0.0 and r.volt[RIGHT] == 0.0 and r.c.running


def test_range_stops_at_the_end_and_lets_it_come_back(raw):
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0, 'right_x': 1.0}
    r.run(5.0)
    assert 1.4 < r.pos[1] <= 1.5 + 0.01 and 87 < r.at('hand') <= 90.1
    r.sticks = {'left_y': -1.0, 'right_x': -1.0}
    r.run(0.5)
    assert r.pos[1] < 1.3 and r.at('hand') < 80


def test_invert_flips_command_and_position(raw):
    raw['axes']['r'].update(invert=True, range=None)
    raw['axes']['hand']['invert'] = True
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0, 'right_x': 1.0}
    r.run(1.0)
    assert r.vel[1] < 0 and r.c.axes['r'].position() > 0
    assert r.servo[HAND] < 135 and r.at('hand') > 0


def test_zero_is_dropped_when_the_motor_may_have_lost_power(raw):
    r = Rig(raw)
    r.tap('share', sec=1.1)
    assert r.c.axes['theta'].zeroed and r.c.axes['hand'].zeroed
    r.dead_motor = 2
    r.run(0.7)
    assert not r.c.axes['theta'].zeroed and r.c.axes['r'].zeroed and r.c.axes['hand'].zeroed


def test_position_follows_past_the_wrap(raw):
    raw['axes']['r'].update(range=None, max_vel=10.0)
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_y': 1.0}
    r.run(4.0)
    assert r.pos[1] > 25.0
    assert r.c.axes['r'].position() == pytest.approx(r.pos[1], abs=0.5)


def test_position_reported_before_the_gear_is_divided(raw):
    """DM3519 は位置だけ内部ギヤの手前の角度で返す。19倍に読むと、範囲の端で急に止まる（2026-12-11 の実機）。"""
    assert config.parse(raw).axes['theta'].pos_ratio == pytest.approx(19.203)
    raw['axes']['theta'].update(range=[-2.0, 2.0])
    raw['modes']['taiken']['speed'] = 1.0
    r = Rig(raw)
    r.start()
    r.sticks = {'left_x': 1.0}
    r.run(1.0)
    assert r.pos[2] * 19.203 > 25.0                       # 返事の位置は何周も折り返している
    assert r.c.axes['theta'].position() == pytest.approx(r.pos[2], abs=0.1)
    r.run(2.0)
    assert r.vel[2] == 0.0 and 1.9 < r.pos[2] < 2.05      # 出力軸で範囲の端に着いて止まる
    assert r.c.axes['theta'].position() == pytest.approx(r.pos[2], abs=0.01)


# ---------------- 姿勢の切り替え・半自動 ----------------

def test_toggle_goes_between_poses_and_yields_to_the_hand(raw):
    r = Rig(raw)
    r.start()
    for want in (45, 0, 45):
        r.tap('triangle')
        r.run(2.0)
        assert r.at('hand') == pytest.approx(want, abs=0.5)
    r.tap('triangle')
    r.run(0.4)
    r.sticks = {'right_x': 0.5}
    r.run(0.1)
    r.sticks = {}
    r.run(0.5)
    here = r.at('hand')
    r.run(1.0)
    assert r.at('hand') == here and 1 < here < 44


def test_sequence_runs_to_the_end(raw):
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(1.6)  # 移動に約1.4秒、待ちが0.3秒
    assert r.pos[1] == pytest.approx(1.0, abs=0.05) and r.pos[2] == pytest.approx(-0.5, abs=0.05)
    assert r.at('hand') == pytest.approx(30, abs=0.5) and r.volt[RIGHT] == 0.0
    r.run(0.3)
    assert r.volt == {RIGHT: 1.5, LEFT: -1.5}  # dc の動作（0.4秒）
    r.run(2.0)
    assert '終わりました' in r.log[-1] and r.at('hand') == pytest.approx(0, abs=0.5) and r.volt[RIGHT] == 0.0


def test_sequence_aborts_when_it_never_arrives(raw):
    raw['sequences']['pick']['steps'][0]['timeout'] = 0.5
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(1.5)
    assert '着かなかった' in r.log[-1] and r.vel[1] == 0.0


@pytest.mark.parametrize('touch', [{'sticks': {'left_x': 0.5}}, {'held': {'l1'}}])
def test_touching_the_pad_aborts_the_sequence(raw, touch):
    raw['sequences']['pick']['steps'].insert(0, {'dc': {'right_arm': 1.0}, 'sec': 2.0})
    r = Rig(raw)
    r.start()
    r.tap('square')
    r.run(0.3)
    assert r.volt[RIGHT] == 1.0
    for k, v in touch.items():
        setattr(r, k, v)
    r.run(0.3)
    assert r.volt[RIGHT] == 0.0 and any('中止' in t for t in r.log) and r.c.running


# ---------------- 同梱の設定 ----------------

def test_shipped_settings_move_in_mm_and_degrees():
    r = Rig(shipped(), 'jitsuen')
    r.start()
    r.held = {'r1'}
    r.sticks = {'left_x': 1.0}
    r.run(0.8)
    assert r.vel[2] == pytest.approx(45 / 120 * 2 * math.pi, abs=0.02) and r.vel[1] == 0.0
    r.run(4.0)
    assert 177 < r.at('theta') < 180.5
    r.sticks = {'left_y': 1.0, 'right_x': 1.0, 'right_y': 1.0}
    r.run(6.0)
    assert 295 < r.at('r') < 300.5 and 87 < r.at('hand') < 90.1
    assert 87 < r.at('z') < 90.1  # 右スティック上下で手先の上下（z）も動く
    assert '手先の腕: +0.0V' in r.c.status(r.now) and '右の腕' not in r.c.status(r.now)  # ENC1 は未配線


def test_heartbeat_never_zero_and_always_changes():
    v, seen = 0, []
    for _ in range(slots.HEARTBEAT_MAX + 5):
        n = slots.next_heartbeat(v)
        assert n != v and 1 <= n <= slots.HEARTBEAT_MAX
        seen.append(n)
        v = n
    assert seen[-5:] == [1, 2, 3, 4, 5]


# ---------------- 基板2枚（DAMIAO の基板と手先の基板） ----------------

BASE_ID, HAND_ID = 211, 212


def test_two_boards_each_get_only_their_own_values(raw):
    r = Rig(raw)
    assert r.c.boards == [BASE_ID, HAND_ID]
    r.start()
    r.held = {'r1', 'circle'}
    r.sticks = {'left_y': 0.5, 'right_x': 0.5}
    r.run(0.5)
    base, hand = r.cmds[BASE_ID], r.cmds[HAND_ID]
    assert base[slots.SLOT_FLAGS] & 1 and hand[slots.SLOT_FLAGS] & 1          # どちらにも「動かしてよい」
    assert base[1] != 0 and hand[:12] == [0] * 12                            # DAMIAO の速さは DAMIAO の基板だけ
    assert hand[slots.SLOT_DC] > 0 and hand[slots.SLOT_SERVO] > 0 and hand[slots.SLOT_FLAGS] & 0b110
    assert base[slots.SLOT_SERVO:slots.SLOT_DC + 2] == [0] * 4 and base[slots.SLOT_FLAGS] == 1  # DC とサーボは手先だけ
    assert base[slots.SLOT_HEARTBEAT] == hand[slots.SLOT_HEARTBEAT] != 0
    assert '基板: DAMIAO（211）返事あり、手先（212）返事あり' in r.c.status(r.now)


@pytest.mark.parametrize('silent, word', [(HAND_ID, '手先の基板 212）'), (BASE_ID, 'DAMIAOの基板 211）')])
def test_either_board_going_silent_stops_everything(raw, silent, word):
    r = Rig(raw)
    r.start()
    r.held = {'r1', 'circle'}
    r.sticks = {'left_y': 0.5}
    r.run(0.3)
    r.boards_on.remove(silent)
    r.run(1.8)  # 途絶の判定に0.5秒。手先の基板が途絶えた時は、DAMIAO を1秒減速させてから脱力する
    assert r.stopped and any(word in t and '返事が途絶えた' in t for t in r.log if t.startswith('停止しました')), r.log
    assert '返事なし' in r.c.status(r.now)
    r.boards_on.append(silent)
    r.run(1.0)
    assert not r.c.running


def test_a_board_that_never_answered_gets_no_commands(raw):
    """返事がまだ来ていない基板には「何も変えない」を送る。サーボの角度を引き継ぐ前に信号を止めさせない。"""
    r = Rig(raw)
    r.boards_on = [BASE_ID]
    r.c = Controller(r.cfg, 'taiken')
    r.run(0.5)
    assert r.cmds[HAND_ID] == [0] * 24 and r.cmds[BASE_ID][slots.SLOT_HEARTBEAT] != 0
    r.tap('share', sec=1.1)
    r.tap('options', sec=1.1)
    assert not r.c.running and any('ESP32（手先の基板 212）の返事が来ていない' in t for t in r.log), r.log


def test_unused_board_is_not_waited_for(raw):
    for n in ('hand', 'z', 'right_arm', 'left_arm'):
        raw['axes'][n]['use'] = False
    r = Rig(raw)
    assert r.c.boards == [BASE_ID]
    r.start()
    assert 'SW3' not in r.c.status(r.now) and '基板:' not in r.c.status(r.now)


def test_one_board_when_hand_device_id_is_left_out(raw):
    del raw['hand_device_id']
    r = Rig(raw)
    assert r.c.boards == [BASE_ID]
    r.start()
    r.held = {'r1', 'circle'}
    r.sticks = {'left_y': 0.5}
    r.run(0.3)
    assert r.cmds[BASE_ID][1] != 0 and r.cmds[BASE_ID][slots.SLOT_DC] > 0  # 1枚に全部送る（今までどおり）


def test_one_board_config_sends_everything_to_212(raw):
    """1枚構成（env:one）では device_id を 212 にし、hand_device_id は書かない。指令は全部 212 に行く。"""
    raw['device_id'] = 212
    del raw['hand_device_id']
    r = Rig(raw)
    assert r.c.boards == [212]
    r.start()
    r.sticks = {'left_y': 1.0}
    r.held = {'circle'}
    r.run(0.3)
    c = r.cmds[212]
    assert c[1] != 0 and c[slots.SLOT_DC] > 0 and c[slots.SLOT_FLAGS] & 1  # DAMIAO も DC も同じ基板へ
    assert '基板:' not in r.c.status(r.now)  # 1枚の時は基板ごとの行を出さない
