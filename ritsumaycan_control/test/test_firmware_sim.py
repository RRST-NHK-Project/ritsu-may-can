"""本物のファームのソース（firmware/ritsumaycan_211/src）を PC 用にビルドし、フレームでつないで確かめる。

slots.py とファームの割り当てが一致していること、止める決まりが働くことを見る。
実時間で動くので1分弱かかる。g++ と make が無ければ飛ばす。
"""
import os
import shutil
import subprocess
import threading
import time

import pytest
from conftest import FIRMWARE

from ritsumaycan_control import slots, sts_tool

SIM_DIR = os.path.join(FIRMWARE, 'host_sim')
pytestmark = pytest.mark.skipif(not (shutil.which('g++') and shutil.which('make')), reason='g++ と make が要る')
ALL = range(1, 9)
Z = 2  # 多回転のサーボ


@pytest.fixture(scope='module')
def sim_path():
    subprocess.run(['make', '-s'], cwd=SIM_DIR, check=True)
    return os.path.join(SIM_DIR, 'ritsumaycan_sim')


class Board:
    """20ms ごとに指令を送り続ける。alive=False にすると、ros2can のように同じ指令を送り直すだけになる。"""

    def __init__(self, path, setup=''):
        r, w = os.pipe()
        self.p = subprocess.Popen([path, '--control-fd', str(r)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.PIPE, bufsize=0, pass_fds=[r])
        os.close(r)
        self.ctl = os.fdopen(w, 'w', buffering=1)
        self.ctl.write(setup)
        self.vel, self.servo, self.hold, self.move = {}, {}, (), False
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
                self._frame = slots.encode_command(self.hb, self.vel, self.servo, self.hold, self.move)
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

    def do(self, line):
        self.ctl.write(line + '\n')

    def shafts(self):
        """サーボの軸の、実際の角度 [step]（何回転でも数えた値）。"""
        self.do('turns 0')
        return dict(enumerate(map(int, self.p.stderr.readline().split()), 1))

    def until(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.fb and cond(self.fb):
                return time.monotonic()
            time.sleep(0.005)
        raise AssertionError(f'{timeout}秒以内に条件を満たさない: {self.fb}')

    def engage(self):
        """全サーボに、今の位置で力を入れて動かせる状態にする。"""
        self.until(lambda f: all(f.servos[n].online for n in ALL), 3.0)
        self.hold = set(ALL)
        self.until(lambda f: all(f.servos[n].active for n in ALL), 3.0)
        self.servo = {n: self.fb.servos[n].position for n in ALL}
        self.move = True

    def close(self):
        self._run = False
        self.p.kill()
        self.p.wait()


@pytest.fixture
def board(sim_path):
    b = Board(sim_path)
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
    board.until(lambda f: f.motors[1].velocity > 9.5 and f.motors[2].state == 0, 1.5)
    time.sleep(0.5)
    assert board.fb.motors[1].velocity < 10.5      # DAMIAO_MOTORS の3列目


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


# ---------------- サーボ ----------------

@pytest.mark.parametrize('echo', [0, 1])
def test_taking_hold_does_not_move_and_targets_are_followed(board, echo):
    board.do(f'echo {echo}')
    board.until(lambda f: all(f.servos[n].online for n in ALL), 3.0)
    before = board.shafts()
    board.engage()
    time.sleep(0.3)
    assert board.shafts() == pytest.approx(before, abs=2)
    for n in ALL:
        board.servo[n] += 100 * n
    board.until(lambda f: all(abs(f.servos[n].position - board.servo[n]) <= 2 for n in ALL), 4.0)
    moved = {n: s - before[n] for n, s in board.shafts().items()}
    assert moved == pytest.approx({n: 100 * n for n in ALL}, abs=4)


def test_multi_turn_servo_goes_round_and_comes_back(board):
    before = board.shafts()[Z]
    board.engage()
    start = board.fb.servos[Z].position
    board.servo[Z] = start - 9000  # 2回転以上
    board.until(lambda f: f.servos[Z].position <= start - 8990, 5.0)
    assert board.shafts()[Z] - before == pytest.approx(-9000, abs=5)
    # 一度止めて力を抜き、手で少し動かし、入れ直しても、位置の数え方が続いている
    board.move, board.hold = False, ()
    board.until(lambda f: not f.servos[Z].active, 1.0)
    board.do(f'push {Z} 700')
    time.sleep(0.2)
    here = board.shafts()[Z]
    board.engage()
    time.sleep(0.3)
    assert board.shafts()[Z] == pytest.approx(here, abs=2)
    assert board.fb.servos[Z].position == pytest.approx(start - 9000 + 700, abs=5)
    board.servo[Z] = start
    board.until(lambda f: abs(f.servos[Z].position - start) < 3, 5.0)
    assert board.shafts()[Z] == pytest.approx(before, abs=8)


def test_speed_limit(board):
    board.engage()
    p0, t0 = board.fb.servos[Z].position, time.monotonic()
    board.servo[Z] = p0 + 6000
    t = board.until(lambda f: f.servos[Z].position >= p0 + 5900, 4.0) - t0
    assert t > 5900 / 3000 * 0.95  # STS_SERVOS の速さ 3000 step/s


def test_servo_that_restarted_is_not_driven(board):
    """サーボだけ電源が入り直すと、中の回転数がずれる。気づかずに目標を送ると1回転以上走る。"""
    board.engage()
    start = board.fb.servos[Z].position
    board.servo[Z] = start + 9000
    board.until(lambda f: f.servos[Z].position > start + 5000, 4.0)  # 1回転より先で、まだ動いている途中
    board.do(f'servo_off {Z}')
    before = board.shafts()[Z]
    time.sleep(0.03)
    board.do(f'servo_on {Z}')
    board.until(lambda f: f.servos[Z].fault, 0.5)
    assert '電源が入り直した' in board.fb.fault_reason and board.fb.servos[1].active
    time.sleep(0.5)
    assert board.shafts()[Z] == pytest.approx(before, abs=2)
    board.move, board.hold = False, ()  # 力を抜く指示で解ける
    board.until(lambda f: not f.servos[Z].fault, 1.0)


def test_servo_lost(board):
    board.engage()
    board.do('servo_off 4')
    board.until(lambda f: f.servos[4].fault and not f.servos[4].online, 1.0)
    assert '返事が途絶えた' in board.fb.fault_reason
    board.do('servo_on 4')
    board.until(lambda f: f.servos[4].online, 1.0)
    time.sleep(0.2)
    assert board.fb.servos[4].fault and not board.fb.servos[4].active


def test_a_few_lost_packets_are_not_a_fault(board):
    board.engage()
    start = board.fb.servos[Z].position
    board.servo[Z] = start + 2000
    for _ in range(4):
        board.do('drop 2')
        time.sleep(0.15)
    board.until(lambda f: abs(f.servos[Z].position - start - 2000) < 3, 2.0)
    assert not any(s.fault for s in board.fb.servos.values())


def test_servo_own_fault(board):
    board.engage()
    board.do('status 6 32')
    board.until(lambda f: f.servos[6].fault, 0.5)
    assert 'かけすぎ' in board.fb.fault_reason


def test_wrong_turn_setting_gets_no_torque(sim_path):
    b = Board(sim_path, f'single {Z} 1\n')
    try:
        b.hold = set(ALL)
        b.until(lambda f: f.servos[Z].fault and f.servos[1].active, 3.0)
        assert '設定' in b.fb.fault_reason and not b.fb.servos[Z].active
    finally:
        b.close()


# ---------------- 途絶 ----------------

def _moving(board):
    board.engage()
    board.vel = {1: 3.0, 2: -2.0}
    board.servo[Z] += 20000
    z = board.fb.servos[Z].position
    board.until(lambda f: f.motors[1].velocity > 2.5 and f.servos[Z].position > z + 500, 2.0)


def _assert_stopped(board):
    z = board.fb.servos[Z].position
    time.sleep(0.4)
    f = board.fb
    assert f.latched and not f.moving_allowed and abs(f.servos[Z].position - z) <= 2
    assert all(f.motors[m].state == 15 for m in (1, 2)), f
    assert all(f.servos[n].active for n in ALL)  # サーボは力を入れたまま止まる


def test_dead_node_is_noticed_even_if_ros2can_keeps_resending(board):
    _moving(board)
    board.alive = False  # 同じフレームは届き続ける
    t = time.monotonic()
    assert 0.2 < board.until(lambda f: not f.moving_allowed, 1.0) - t < 0.45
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
    サーボの力も抜いてはいけない。"""
    _moving(board)
    board.alive = False
    time.sleep(0.6)
    board.zeros = True
    time.sleep(zeros_sec)
    board.zeros, board.alive = False, True
    time.sleep(0.3)
    _assert_stopped(board)


# ---------------- sts_tool ----------------

class Pipe:
    """host_sim --sts-only（サーボの線だけ）を、pyserial の Serial の代わりにする。"""

    def __init__(self, path):
        self.p = subprocess.Popen([path, '--sts-only'], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os.set_blocking(self.p.stdout.fileno(), False)

    def write(self, b): self.p.stdin.write(b)
    def read(self, n): time.sleep(0.001); return self.p.stdout.read(n) or b''
    def reset_input_buffer(self): self.p.stdout.read(4096)


def test_sts_tool(sim_path, capsys):
    pipe = Pipe(sim_path)
    bus = sts_tool.Bus(pipe)

    def tool(*argv):
        code = sts_tool.run(bus, sts_tool.parse(list(argv)))
        return code, capsys.readouterr().out
    try:
        code, out = tool('scan')
        assert code == 0 and [line.split()[1] for line in out.splitlines()] == [str(n) for n in ALL]
        assert '多回転' in out.splitlines()[1] and '1回転' in out.splitlines()[0]
        assert tool('set-id', '--id', '1', '--new-id', '2')[0] == 1  # 既にいる番号
        assert tool('set-id', '--id', '1', '--new-id', '12')[0] == 0
        assert tool('read', '--id', '1')[0] == 1 and tool('read', '--id', '12')[0] == 0
        code, out = tool('multi-turn', '--id', '12', '--on')
        assert code == 0 and '多回転' in out
        code, out = tool('multi-turn', '--id', '12', '--off')
        assert code == 0 and '1回転' in out
        for n in ('4', '2'):  # 1回転と多回転
            before = sts_tool.decode(*bus.read(int(n), 56, 2))
            assert tool('nudge', '--id', n, '--steps', '-80')[0] == 0
            after = sts_tool.decode(*bus.read(int(n), 56, 2))
            assert after - (2048 if n == '2' else before) == pytest.approx(-80, abs=2)
            assert bus.read(int(n), 40, 1) == b'\0'
        with pytest.raises(SystemExit):
            sts_tool.parse(['nudge', '--id', '2', '--steps', '4000'])
    finally:
        pipe.p.kill()
