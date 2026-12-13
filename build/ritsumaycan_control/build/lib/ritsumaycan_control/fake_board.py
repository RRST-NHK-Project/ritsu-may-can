"""実機なしで試すためのノード。ros2can と ESP32 の代わりをする。

中身は firmware/ritsumaycan_211/host_sim（本物のファームのソースを PC 用にビルドした物）で、
このノードは ros2can と同じように serial_tx_<ID> / serial_rx_<ID> とつなぐだけ。
"""
from __future__ import annotations

import os
import signal
import subprocess

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16MultiArray

from . import slots


class FakeBoard(Node):
    def __init__(self):
        super().__init__('fake_board')
        path = os.path.expanduser(self.declare_parameter('sim_path', '').value)
        device_id = self.declare_parameter('device_id', 211).value
        if not os.access(path, os.X_OK):
            raise SystemExit(f'sim_path がありません: {path!r}（host_sim で make したファイルを指定する）')
        self._sim = subprocess.Popen([path], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        os.set_blocking(self._sim.stdout.fileno(), False)
        self._buf = bytearray()
        self._id = device_id
        self._last = [0] * slots.SLOT_COUNT
        self._pub = self.create_publisher(Int16MultiArray, f'serial_rx_{device_id}', 10)
        self.create_subscription(Int16MultiArray, f'serial_tx_{device_id}', self._on_tx, 1)
        self.create_timer(0.005, self._read)
        self.create_timer(0.05, lambda: self._write(self._last))  # ros2can --nogui は最後の指令を20Hzで送り直す

    def _on_tx(self, msg: Int16MultiArray) -> None:
        self._last = list(msg.data)
        self._write(self._last)

    def _write(self, data) -> None:
        self._sim.stdin.write(slots.encode_frame(self._id, data))

    def _read(self) -> None:
        chunk = self._sim.stdout.read(65536)
        if chunk:
            self._buf += chunk
        for _, data in slots.pop_frames(self._buf):
            self._pub.publish(Int16MultiArray(data=data))

    def close(self) -> None:
        self._sim.terminate()


def main() -> None:
    rclpy.init()
    node = FakeBoard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl+C は端末と launch の両方から届く
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
