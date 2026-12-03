#!/usr/bin/env python3
"""通しの確認: /joy → robot_node → 本物の ros2can → 擬似端末 → 本物のファームのソース（host_sim）。

  source <ワークスペース>/install/setup.bash
  python3 test/e2e_ros2can.py      （約50秒。実機はつながないこと）

pytest では動かない（ros2can と PyQt5 が要り、時間もかかるため）。壊し方ごとに「止まる」「勝手に動き出さない」を見る。
"""
import fcntl
import os
import pty
import signal
import subprocess
import sys
import termios
import threading
import time
import tty

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.setdefault('ROS_DOMAIN_ID', '87')

import rclpy  # noqa: E402
from sensor_msgs.msg import Joy  # noqa: E402
from std_msgs.msg import Int16MultiArray, String  # noqa: E402

from ritsumaycan_control import slots  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SIM = os.path.join(HERE, '..', '..', 'firmware', 'ritsumaycan_211', 'host_sim')
# ros2can は /dev/ttyUSB* と /dev/ttyACM* しか探さないので、探す先だけ擬似端末に差し替えて起動する
ROS2CAN = '''
import sys
import ros2can.hardware_manager as h
from ros2can.main import main
port = sys.argv.pop()
h.list_serial_ports = lambda: [port]
sys.exit(main(['ros2can', '--nogui']))
'''


class Rig:
    def __init__(self):
        subprocess.run(['make', '-s'], cwd=SIM, check=True)
        master, slave = pty.openpty()
        tty.setraw(master)
        tty.setraw(slave)
        self.port = os.ttyname(slave)
        self._slave = slave  # 開いたままにして、ros2can が閉じても擬似端末が消えないようにする
        self.sim = subprocess.Popen([os.path.join(SIM, 'ritsumaycan_sim')], stdin=master, stdout=master)
        rclpy.init()
        self.node = rclpy.create_node('e2e')
        self.joy = self.node.create_publisher(Joy, 'joy', 10)
        self.fb, self.fb_time, self.status = None, 0.0, ''
        self.node.create_subscription(Int16MultiArray, 'serial_rx_211', self._on_rx, 10)
        self.node.create_subscription(String, 'ritsumaycan/status', lambda m: setattr(self, 'status', m.data), 10)
        self.axes, self.buttons = [0.0] * 8, [0] * 13
        self.node.create_timer(0.05, lambda: self.joy.publish(Joy(axes=self.axes, buttons=self.buttons)))
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        self.procs = {}

    def _on_rx(self, m):
        self.fb, self.fb_time = slots.decode_feedback(m.data), time.monotonic()

    def start(self, name):
        cmd = {'ros2can': [sys.executable, '-c', ROS2CAN, self.port],
               'robot': [sys.executable, '-m', 'ritsumaycan_control.robot_node', '--ros-args', '-p', 'mode:=taiken']}
        out = subprocess.DEVNULL if name == 'ros2can' else None
        self.procs[name] = subprocess.Popen(cmd[name], stdout=out)

    def kill(self, name, sig=signal.SIGKILL):
        self.procs[name].send_signal(sig)
        self.procs[name].wait(5)
        # ros2can が掛けた排他は、実機の USB なら閉じた時に外れる。ここでは擬似端末を開いたままなので外しておく
        fcntl.ioctl(self._slave, termios.TIOCNXCL)

    def press(self, index, sec):
        self.buttons[index] = 1
        time.sleep(sec)
        self.buttons[index] = 0
        time.sleep(0.2)

    def moving(self):
        z, t = self.fb.servos[2].position, time.monotonic()
        while time.monotonic() - t < 0.06:  # サーボの位置は20msごとに更新される
            time.sleep(0.005)
        return abs(self.fb.motors[1].velocity) > 0.5 or abs(self.fb.servos[2].position - z) > 3

    def wait(self, what, cond, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.fb and cond():
                print(f'  OK  {what}（{time.monotonic() - t0:.2f} 秒）', flush=True)
                return
            time.sleep(0.01)
        raise SystemExit(f'  NG  {what}: {timeout}秒以内に起きない\n      {self.status}\n      {self.fb}')

    def stays_still(self, what, sec=2.0):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            if self.moving():
                raise SystemExit(f'  NG  {what}: 動いた {self.fb}')
            time.sleep(0.01)
        print(f'  OK  {what}（{sec:.0f} 秒間）', flush=True)

    def holding(self, what):
        if not all(s.active for s in self.fb.servos.values()):
            raise SystemExit(f'  NG  {what}: {self.fb}')
        print(f'  OK  {what}', flush=True)

    def hold_controls(self):
        self.axes[1], self.axes[4] = 1.0, -1.0  # 左スティック上（r） + 右スティック下（Z）

    def release_controls(self):
        self.axes[1], self.axes[4] = 0.0, 0.0

    def begin_driving(self):
        self.release_controls()
        time.sleep(0.3)
        self.press(8, 1.3)  # SHARE 長押しで原点セット（返事が途絶えるたびに消える）
        self.wait('始動できる状態になる', lambda: '始動できます' in self.status, 10.0)
        self.press(9, 1.3)
        self.hold_controls()
        z = self.fb.servos[2].position
        self.wait('スティックで腕と手先が動く',
                  lambda: self.fb.motors[1].velocity > 3.5 and self.fb.servos[2].position < z - 200, 3.0)


def main():
    r = Rig()
    try:
        print('起動', flush=True)
        r.start('ros2can')
        r.start('robot')
        r.hold_controls()
        r.wait('ros2can がつながる', lambda: r.fb.link_alive, 15.0)
        r.stays_still('始動の前は、入力があっても動かない')
        r.begin_driving()

        print('操作ノードを強制終了（ros2can は最後の指令を送り直し続ける）', flush=True)
        r.kill('robot')
        r.wait('止まる', lambda: not r.moving(), 1.0)
        r.start('robot')
        r.stays_still('ノードを起動し直しても、入力だけでは動かない', 3.0)
        r.holding('手先は落とさない')
        r.begin_driving()

        print('ros2can を強制終了', flush=True)
        r.kill('ros2can')
        time.sleep(1.0)
        r.start('ros2can')
        t = time.monotonic()
        r.wait('ros2can がつながり直す', lambda: r.fb_time > t and r.fb.link_alive, 15.0)
        r.stays_still('つながり直しても、入力だけでは動かない', 3.0)
        r.holding('手先は落とさない')
        r.begin_driving()

        print('操作ノードを Ctrl+C（SIGINT が2回届いても）', flush=True)
        r.procs['robot'].send_signal(signal.SIGINT)
        time.sleep(0.02)
        r.kill('robot', signal.SIGINT)
        r.wait('止まる', lambda: not r.moving(), 1.0)
        r.holding('手先は落とさない')
        print('全部 OK')
    finally:
        for p in [*r.procs.values(), r.sim]:
            p.kill()
        rclpy.shutdown()
        time.sleep(0.2)


if __name__ == '__main__':
    main()
