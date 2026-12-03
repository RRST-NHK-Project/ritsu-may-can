"""本物のファームのソース（firmware/ritsumaycan_211/src）を PC 用にビルドし、フレームでつないで確かめる。

slots.py とファームの割り当てが一致していること、止める決まりが働くことを見る。
実時間で動くので十数秒かかる。g++ と make が無ければ飛ばす。
"""
import os
import shutil
import subprocess
import threading
import time

import pytest
from conftest import FIRMWARE

from ritsumaycan_control import slots

SIM_DIR = os.path.join(FIRMWARE, 'host_sim')
pytestmark = pytest.mark.skipif(not (shutil.which('g++') and shutil.which('make')), reason='g++ と make が要る')


@pytest.fixture(scope='module')
def sim_path():
    subprocess.run(['make', '-s'], cwd=SIM_DIR, check=True)
    return os.path.join(SIM_DIR, 'ritsumaycan_sim')


class Board:
    """20ms ごとに指令を送り続ける。alive=False にすると、ros2can のように同じ指令を送り直すだけになる。"""

    def __init__(self, path):
        r, w = os.pipe()
        self.p = subprocess.Popen([path, '--control-fd', str(r)], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, bufsize=0, pass_fds=[r])
        os.close(r)
        self.ctl = os.fdopen(w, 'w', buffering=1)
        self.cmd, self.alive, self.hb, self.zeros = {}, True, 0, False
        self.fb = None
        self.ids = set()
        self._frame = [0] * 24
        self._run = True
        self.threads = [threading.Thread(target=f, daemon=True) for f in (self._write, self._read)]
        for t in self.threads:
            t.start()
        self.until(lambda f: f.link_alive, 3.0)
        time.sleep(0.1)

    def _write(self):
        while self._run:
            if self.zeros:
                self._frame = [0] * 24
            elif self.alive:
                self.hb = slots.next_heartbeat(self.hb)
                self._frame = slots.encode_command(self.hb, **self.cmd)
            try:
                self.p.stdin.write(slots.encode_frame(211, self._frame))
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

    def until(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.fb and cond(self.fb):
                return time.monotonic()
            time.sleep(0.005)
        raise AssertionError(f'{timeout}秒以内に条件を満たさない: {self.fb}')

    def drive(self, v1=3.0, v2=-2.0):
        self.cmd = dict(motor_vel={1: v1, 2: v2}, servo_deg=100.0, duty_percent=(40, -30), io_enable=True)

    def close(self):
        self._run = False
        self.p.kill()
        self.p.wait()


@pytest.fixture
def board(sim_path):
    b = Board(sim_path)
    yield b
    b.close()


def test_slots_mean_the_same_on_both_sides(board):
    assert board.ids == {211}
    assert board.fb.servo_deg is None and not board.fb.io_enabled
    board.drive()
    fb = board.until(lambda f: f.motors[1].state == 1 and f.motors[2].state == 1, 1.0) and board.fb
    board.until(lambda f: abs(f.motors[1].velocity - 3.0) < 0.15 and abs(f.motors[2].velocity + 2.0) < 0.15, 1.0)
    board.until(lambda f: f.duty_percent == (40.0, -30.0) and f.servo_deg == 100.0, 1.0)
    assert board.fb.io_enabled and fb.motors[3].counter == 0
    p = board.fb.motors[1].position
    time.sleep(0.3)
    assert board.fb.motors[1].position > p
    board.ctl.write('sw 2 1\n')
    board.until(lambda f: f.switches == {'sw2': True, 'sw3': False}, 0.5)
    board.ctl.write('sw 3 1\n')
    board.until(lambda f: f.switches['sw3'], 0.5)


def test_limits(board):
    board.cmd = dict(motor_vel={1: 60.0}, servo_deg=360.0, duty_percent=(100, 0), io_enable=True)
    board.until(lambda f: f.motors[1].velocity > 9.5, 1.5)
    time.sleep(1.2)
    assert board.fb.motors[1].velocity < 10.5      # DAMIAO_MOTORS の3列目
    assert board.fb.duty_percent[0] == 60.0        # MD_MAX_DUTY
    assert board.fb.servo_deg == 270.0             # SERVO_MAX_DEG


def test_servo_moves_slowly_and_is_held_after_stop(board):
    board.cmd = dict(servo_deg=100.0, io_enable=True)
    board.until(lambda f: f.servo_deg == 100.0, 0.5)
    board.cmd = dict(servo_deg=190.0, io_enable=True)
    t = time.monotonic()
    assert board.until(lambda f: f.servo_deg == 190.0, 1.0) - t == pytest.approx(0.5, abs=0.12)  # 180度/秒
    board.cmd = {}
    time.sleep(0.3)
    assert board.fb.servo_deg == 190.0 and not board.fb.io_enabled


def _assert_all_stopped(board):
    f = board.fb
    assert f.duty_percent == (0.0, 0.0) and f.io_latched and not f.io_enabled
    assert all(f.motors[m].state == 15 for m in (1, 2)), f


def test_dead_node_is_noticed_even_if_ros2can_keeps_resending(board):
    board.drive()
    board.until(lambda f: f.motors[1].velocity > 2.5 and f.duty_percent[0] == 40.0, 1.5)
    board.alive = False  # 同じフレームは届き続ける
    t = time.monotonic()
    assert 0.2 < board.until(lambda f: f.duty_percent == (0.0, 0.0), 1.0) - t < 0.45
    time.sleep(0.2)
    _assert_all_stopped(board)

    board.alive = True   # ノードが「動け」のまま戻ってきても動かない
    time.sleep(0.6)
    _assert_all_stopped(board)
    board.cmd = {}       # 一度「止まれ」を送ると解ける
    board.until(lambda f: not f.io_latched and f.motors[1].state == 0, 1.0)
    board.drive()
    board.until(lambda f: f.motors[1].velocity > 2.5 and f.duty_percent[0] == 40.0, 1.5)


@pytest.mark.parametrize('zeros_sec', [0.1, 1.0])
def test_ros2can_restart_does_not_unlock(board, zeros_sec):
    """ros2can は起動直後に全部0を送る。それを「人が止めた」と読むと、次の指令で動き出す（2026-11-07 の実例）。"""
    board.drive()
    board.until(lambda f: f.motors[1].velocity > 2.5, 1.5)
    board.alive = False
    time.sleep(0.6)
    board.zeros = True
    time.sleep(zeros_sec)
    board.zeros, board.alive = False, True
    time.sleep(0.6)
    _assert_all_stopped(board)


def test_runaway_is_stopped(board):
    board.drive()
    board.until(lambda f: f.motors[2].velocity < -1.5, 1.5)
    board.drive(v2=2.0)
    board.until(lambda f: f.motors[2].velocity > 1.5, 1.5)
    board.ctl.write('runaway 2\n')
    board.until(lambda f: f.motors[2].state == 7, 1.0)
    assert board.fb.motors[1].state == 1  # 止めるのは暴走した方だけ。全部止めるのは Controller の仕事
    board.until(lambda f: abs(f.motors[2].velocity) < 0.2, 3.0)


def test_esc_power_loss(board):
    board.drive()
    board.until(lambda f: f.motors[2].state == 1, 1.0)
    board.ctl.write('esc_off 2\n')
    time.sleep(0.5)
    n = board.fb.motors[2].counter
    time.sleep(0.2)
    assert board.fb.motors[2].counter == n and board.fb.motors[1].state == 1
    board.ctl.write('esc_on 2\n')
    time.sleep(0.6)
    assert board.fb.motors[2].state == 15 and abs(board.fb.motors[2].velocity) < 0.1  # 電源が戻っても動かない
