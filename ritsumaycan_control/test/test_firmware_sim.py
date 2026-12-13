"""本物のファームのソース（firmware/ritsumaycan_211/src）を PC 用にビルドし、フレームでつないで確かめる。

slots.py とファームの割り当てが一致していること、止める決まりが働くことを見る。
実時間で動くので30秒ほどかかる。g++ と make が無ければ飛ばす。
"""
import os
import re
import shutil
import subprocess
import threading
import time

import pytest
from conftest import FIRMWARE

from ritsumaycan_control import slots

SIM_DIR = os.path.join(FIRMWARE, 'host_sim')
pytestmark = pytest.mark.skipif(not (shutil.which('g++') and shutil.which('make')), reason='g++ と make が要る')
MD_PWM_MAX = 255  # MD_PWM_RESOLUTION 8bit


def _config(name):
    with open(os.path.join(FIRMWARE, 'src', 'config.hpp'), encoding='utf-8') as f:
        return int(re.search(rf'^#define {name} (\d+)', f.read(), re.M).group(1))


MD_SUPPLY_MV, DC_MAX_MV = _config('MD_SUPPLY_MV'), _config('DC_MAX_MV')
with open(os.path.join(FIRMWARE, 'src', 'config.hpp'), encoding='utf-8') as _f:
    MOTOR1_MAX_VEL = float(re.search(r'\{0x01, 0x021, ([\d.]+)f\}', _f.read()).group(1))  # DAMIAO_MOTORS の1行目の3列目


@pytest.fixture(scope='module')
def sim_path():
    subprocess.run(['make', '-s'], cwd=SIM_DIR, check=True)
    return os.path.join(SIM_DIR, 'ritsumaycan_sim')


class Board:
    """20ms ごとに指令を送り続ける。alive=False にすると、ros2can のように同じ指令を送り直すだけになる。"""

    def __init__(self, path, setup='', device_id=211):
        self.device_id = device_id
        r, w = os.pipe()
        self.p = subprocess.Popen([path, '--control-fd', str(r)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, bufsize=0, pass_fds=[r])
        os.close(r)
        self.ctl = os.fdopen(w, 'w', buffering=1)
        self.ctl.write(setup)
        self.vel, self.servo, self.dc, self.move = {}, {}, {}, False
        self.alive, self.hb, self.zeros = True, 0, False
        self.fb = None
        self.ids = set()
        self._frame = [0] * 24
        self._run = True
        for f in (self._write, self._read):
            threading.Thread(target=f, daemon=True).start()
        self.until(lambda f: f.link_alive and not f.latched, 3.0)

    def _write(self):
        while self._run:
            if self.zeros:
                self._frame = [0] * 24
            elif self.alive:
                self.hb = slots.next_heartbeat(self.hb)
                self._frame = slots.encode_command(self.hb, self.vel, self.servo, self.dc, self.move)
            try:
                self.p.stdin.write(slots.encode_frame(self.device_id, self._frame))
            except (BrokenPipeError, ValueError):
                return
            time.sleep(0.02)

    def _read(self):
        buf = bytearray()
        while self._run:
            chunk = self.p.stdout.read(4096)
            if not chunk:
                return
            buf += chunk
            for did, data in slots.pop_frames(buf):
                self.ids.add(did)
                self.fb = slots.decode_feedback(data)

    def do(self, line):
        self.ctl.write(line + '\n')

    def io(self):
        """ピンの出力: (MD1 の符号つきデューティ, MD2, サーボ1 のパルス幅[us], サーボ2)。出していなければ -9999 / -1。"""
        self.do('io 0')
        return tuple(map(int, self.p.stderr.readline().split()))

    def until(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.fb and cond(self.fb):
                return time.monotonic()
            time.sleep(0.005)
        raise AssertionError(f'{timeout}秒以内に条件を満たさない: {self.fb}')

    def close(self):
        self._run = False
        self.p.kill()
        self.p.wait()


@pytest.fixture
def board(sim_path):
    b = Board(sim_path)
    yield b
    b.close()


@pytest.fixture
def hand(sim_path):
    """手先の基板（env:hand）。DAMIAO は動かさず、CAN も使わない。"""
    b = Board(sim_path + '_hand', device_id=212)
    yield b
    b.close()


@pytest.fixture
def one(sim_path):
    """1枚で全部の基板（env:one）。ID は手先と同じ 212 で、DAMIAO と CAN も動かす。"""
    b = Board(sim_path + '_one', device_id=212)
    yield b
    b.close()


# ---------------- DAMIAO ----------------

def test_motor_slots_and_limit(board):
    assert board.ids == {211}
    board.vel = {1: 3.0, 2: -2.0}
    board.until(lambda f: abs(f.motors[1].velocity - 3.0) < 0.15 and abs(f.motors[2].velocity + 2.0) < 0.15, 2.0)
    p = board.fb.motors[1].position
    time.sleep(0.3)
    assert board.fb.motors[1].position > p
    board.vel = {1: 60.0}
    board.until(lambda f: f.motors[1].velocity > MOTOR1_MAX_VEL - 0.5 and f.motors[2].state == 0, 1.5)
    time.sleep(0.5)
    assert board.fb.motors[1].velocity < MOTOR1_MAX_VEL + 0.5


def test_runaway_is_stopped(board):
    board.vel = {1: 3.0, 2: 2.0}
    board.until(lambda f: f.motors[2].velocity > 1.5, 2.0)
    board.do('runaway 2')
    board.until(lambda f: f.motors[2].state == 7, 1.0)
    assert board.fb.motors[1].state == 1  # 止めるのは暴走した方だけ。全部止めるのは Controller の仕事
    board.until(lambda f: abs(f.motors[2].velocity) < 0.2, 3.0)


def test_esc_power_loss(board):
    board.vel = {1: 3.0, 2: 2.0}
    board.until(lambda f: f.motors[2].state == 1, 1.0)
    board.do('esc_off 2')
    time.sleep(0.5)
    n = board.fb.motors[2].counter
    time.sleep(0.2)
    assert board.fb.motors[2].counter == n and board.fb.motors[1].state == 1
    board.do('esc_on 2')
    time.sleep(0.6)
    assert board.fb.motors[2].state == 15 and abs(board.fb.motors[2].velocity) < 0.1  # 電源が戻っても動かない


def test_can_bus_off_is_recovered_before_the_motors_time_out(board):
    """2026-12-11 の実機: CAN の返事が2台同時に160ms途切れ、DAMIAO が自分のタイムアウト(100ms)で「通信喪失」になった。
    Bus-Off から戻すと TWAI は停止になり、開始し直すまで送れない。100msごとに見ていた時は約200ms送れなかった。"""
    can = board.fb.can
    assert (can.state, can.queued, can.tx_errors, can.bus_errors, can.bus_offs, can.reinstalls) == (1, 0, 0, 0, 0, 0)
    board.vel = {1: 2.0, 2: -1.0}
    board.until(lambda f: f.motors[1].state == 1 and f.motors[2].state == 1 and abs(f.motors[1].velocity - 2.0) < 0.15, 2.0)
    board.do('busoff 0')
    board.until(lambda f: f.can.bus_offs == 1, 1.0)
    end = time.monotonic() + 0.5
    while time.monotonic() < end:  # 「通信喪失」(13)にならずに動き続ける
        assert board.fb.motors[1].state == 1 and board.fb.motors[2].state == 1, board.fb
        time.sleep(0.005)
    can = board.fb.can
    assert can.state == 1 and can.bus_errors >= 32 and can.bus_offs == 1 and can.reinstalls == 0
    assert abs(board.fb.motors[1].velocity - 2.0) < 0.15


# ---------------- 手先（DC・PWM サーボ） ----------------

def test_nothing_is_driven_before_the_pc_says_so(board):
    assert board.io() == (0, 0, -1, -1)  # MD は0、サーボの線はつないでいない
    board.servo, board.dc = {1: 100.0}, {1: 2.0}
    time.sleep(0.3)
    assert board.io() == (0, 0, -1, -1) and board.fb.servo_deg == {1: None, 2: None}  # move が無い


def test_dc_voltage_becomes_duty_with_limit_and_slew(board):
    board.move = True
    board.dc = {1: 3.0, 2: -1.5}
    t0 = time.monotonic()
    t = board.until(lambda f: f.dc_volt == {1: 3.0, 2: -1.5}, 1.0) - t0
    assert 0.07 < t < 0.3  # 3V まで 30mV/ms で約0.1秒
    md1, md2, _, _ = board.io()
    assert md1 == round(3000 * MD_PWM_MAX / MD_SUPPLY_MV) and md2 == -round(1500 * MD_PWM_MAX / MD_SUPPLY_MV)
    board.dc = {1: 9.0}
    board.until(lambda f: f.dc_volt[1] == DC_MAX_MV / 1000, 1.0)  # DC_MAX_MV で止まる
    time.sleep(0.2)
    assert board.fb.dc_volt[1] == DC_MAX_MV / 1000 and board.io()[0] == round(DC_MAX_MV * MD_PWM_MAX / MD_SUPPLY_MV)


def test_servo_first_jumps_then_moves_slowly_and_is_held(board):
    board.move, board.servo = True, {1: 100.0}
    board.until(lambda f: f.servo_deg[1] == 100.0, 0.5)  # 初めは今の角度が分からないので、すぐその角度
    io = board.io()  # パルス幅は 14bit の PWM で約1.2us 刻み
    assert io[2] == pytest.approx(500 + 2000 * 100 / 270, abs=2) and io[3] == -1  # サーボ2 は出さない
    board.servo = {1: 190.0}
    t = time.monotonic()
    assert board.until(lambda f: f.servo_deg[1] == 190.0, 1.0) - t == pytest.approx(0.5, abs=0.12)  # 180度/秒
    board.servo = {1: 400.0}
    board.until(lambda f: f.servo_deg[1] == 270.0, 1.0)  # 範囲の外は丸める
    board.move = False
    board.servo = {1: 10.0}
    time.sleep(0.3)
    assert board.fb.servo_deg[1] == 270.0 and board.io()[2] == pytest.approx(2500, abs=2)  # 止めても信号は保つ


def test_switch(board):
    board.do('sw 3 1')
    board.until(lambda f: f.sw3, 0.5)
    board.do('sw 3 0')
    board.until(lambda f: not f.sw3, 0.5)


# ---------------- 途絶 ----------------

def _moving(board):
    board.move = True
    board.vel = {1: 3.0, 2: -2.0}
    board.servo = {1: 100.0, 2: 50.0}
    board.dc = {1: 2.0, 2: -2.0}
    board.until(lambda f: f.motors[1].velocity > 2.5 and f.dc_volt == {1: 2.0, 2: -2.0} and f.servo_deg[2] == 50.0, 2.0)
    board.servo = {1: 250.0, 2: 50.0}


def _assert_stopped(board):
    deg = board.fb.servo_deg[1]
    time.sleep(0.3)
    f = board.fb
    assert f.latched and not f.moving and f.dc_volt == {1: 0.0, 2: 0.0} and f.servo_deg[1] == deg
    assert all(f.motors[m].state == 15 for m in (1, 2)), f
    md1, md2, us1, us2 = board.io()
    assert md1 == md2 == 0 and us1 > 0 and us2 > 0  # サーボの信号は止めない（止めると力が抜ける）


def test_dead_node_is_noticed_even_if_ros2can_keeps_resending(board):
    _moving(board)
    board.alive = False  # 同じフレームは届き続ける
    t = time.monotonic()
    assert 0.2 < board.until(lambda f: not f.moving, 1.0) - t < 0.45
    time.sleep(0.2)
    _assert_stopped(board)
    board.alive = True   # ノードが「動け」のまま戻ってきても動かない
    time.sleep(0.3)
    _assert_stopped(board)
    board.vel, board.move = {}, False  # 一度「止まれ」を送ると解ける
    board.until(lambda f: not f.latched and f.motors[1].state == 0, 1.0)
    _moving(board)


@pytest.mark.parametrize('zeros_sec', [0.1, 1.0])
def test_ros2can_restart_does_not_unlock(board, zeros_sec):
    """ros2can は起動直後に全部0を送る。それを「人が止めた」と読むと、次の指令で動き出す（2026-11-07 の実例）。
    サーボの信号も止めてはいけない。"""
    _moving(board)
    board.alive = False
    time.sleep(0.6)
    board.zeros = True
    time.sleep(zeros_sec)
    board.zeros, board.alive = False, True
    time.sleep(0.3)
    _assert_stopped(board)


# ---------------- 手先の基板（env:hand、ID 212） ----------------

def test_hand_board_answers_as_212_and_drives_dc_and_servo(hand):
    assert hand.ids == {212}
    hand.move, hand.dc, hand.servo = True, {1: 2.0}, {1: 100.0}
    hand.until(lambda f: f.dc_volt[1] == 2.0 and f.servo_deg[1] == 100.0, 1.0)
    md1, _, servo1, _ = hand.io()
    assert md1 == round(2000 * MD_PWM_MAX / MD_SUPPLY_MV) and servo1 == pytest.approx(500 + 2000 * 100 / 270, abs=2)


def test_hand_board_does_not_run_damiao_or_can(hand):
    hand.vel = {1: 3.0, 2: -2.0}
    time.sleep(0.5)
    f = hand.fb
    assert all(m.state == 0 and m.counter == 0 and m.velocity == 0.0 for m in f.motors.values())
    assert (f.can.state, f.can.tx_errors, f.can.bus_errors, f.can.reinstalls) == (0, 0, 0, 0)  # ドライバを入れていない


def test_hand_board_ignores_frames_for_the_damiao_board(hand):
    hand.device_id = 211  # 番号違いの指令だけ送る。手先の基板には届いていないのと同じ
    hand.until(lambda f: not f.link_alive, 1.0)


# ---------------- 1枚で全部の基板（env:one、ID 212） ----------------

def test_one_board_answers_as_212_and_drives_damiao_dc_and_servo(one):
    assert one.ids == {212}
    one.move, one.vel, one.dc, one.servo = True, {1: 3.0}, {1: 2.0}, {1: 100.0}
    one.until(lambda f: abs(f.motors[1].velocity - 3.0) < 0.15 and f.dc_volt[1] == 2.0 and f.servo_deg[1] == 100.0, 2.0)
    assert one.fb.can.state == 1  # CAN が動いている（env:hand は 0 の「停止」）
    md1, _, servo1, _ = one.io()
    assert md1 == round(2000 * MD_PWM_MAX / MD_SUPPLY_MV) and servo1 == pytest.approx(500 + 2000 * 100 / 270, abs=2)


# ---------------- whoami（番号と CAN の状態を読むだけの道具） ----------------

@pytest.mark.parametrize('suffix, word', [('', 'env:base'), ('_hand', 'env:hand'), ('_one', 'env:one')])
def test_whoami_tells_the_build_without_sending(sim_path, suffix, word):
    from ritsumaycan_control import whoami
    p = subprocess.Popen([sim_path + suffix], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    try:
        fd = p.stdout.fileno()
        os.set_blocking(fd, False)

        def read(n):
            try:
                return os.read(fd, n)
            except BlockingIOError:
                time.sleep(0.005)
                return b''
        got = whoami.read_frame(read, timeout=3.0)  # 何も送らずに読むだけ
        assert got is not None
        assert word in whoami.describe(*got)
    finally:
        p.kill()
        p.wait()
