"""Ritsu may CAN の操作ノード。/joy と ESP32 の返事を Controller に渡し、指令を 50Hz で送る。

  購読  joy (sensor_msgs/Joy)、serial_rx_<ID> (std_msgs/Int16MultiArray、ros2can が出す)
  配信  serial_tx_<ID> (std_msgs/Int16MultiArray)、ritsumaycan/status (std_msgs/String、2Hz)

指令を出すノードは1つだけにする（2つ起動すると、互いの指令を上書きし合う）。
"""
from __future__ import annotations

import os
import signal
import sys
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy
from std_msgs.msg import Int16MultiArray, String

from . import config, slots
from .controller import Controller

RATE_HZ = 50.0


class RobotNode(Node):
    def __init__(self):
        super().__init__('ritsumaycan')
        default = os.path.join(get_package_share_directory('ritsumaycan_control'), 'config', 'robot.yaml')
        path = self.declare_parameter('config_file', default).value
        mode = self.declare_parameter('mode', 'chosei').value
        cfg = config.load(path)
        self.controller = Controller(cfg, mode)

        self._tx = self.create_publisher(Int16MultiArray, f'serial_tx_{cfg.device_id}', 1)
        self._status = self.create_publisher(String, 'ritsumaycan/status', 1)
        self.create_subscription(Int16MultiArray, f'serial_rx_{cfg.device_id}', self._on_rx, 10)
        self.create_subscription(Joy, 'joy', self._on_joy, 10)
        self.create_timer(1.0 / RATE_HZ, self._on_timer)
        self.create_timer(0.5, self._on_status)
        self.get_logger().info(f'設定 {path} / mode={mode} / ESP32 の番号 {cfg.device_id}')

    def _on_joy(self, msg: Joy) -> None:
        self.controller.on_joy(msg.axes, msg.buttons, time.monotonic())

    def _on_rx(self, msg: Int16MultiArray) -> None:
        if len(msg.data) == slots.SLOT_COUNT:
            self.controller.on_feedback(msg.data, time.monotonic())

    def _on_timer(self) -> None:
        self._tx.publish(Int16MultiArray(data=self.controller.tick(time.monotonic())))
        log = self.get_logger()
        for level, text in self.controller.events:
            # 同じ行から違う重さで出すと rclpy が例外を出すので、分けて書く
            if level == 'error':
                log.error(text)
            elif level == 'warn':
                log.warn(text)
            else:
                log.info(text)
        self.controller.events.clear()

    def _on_status(self) -> None:
        self._status.publish(String(data=self.controller.status(time.monotonic())))

    def send_stop(self) -> None:
        for _ in range(5):
            self._tx.publish(Int16MultiArray(data=self.controller.shutdown_command()))
            time.sleep(0.02)


def main() -> int:
    # rclpy に Ctrl+C を任せると、先に通信が切れて「止める」を送れない。自分で受けて、送ってから切る
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def on_signal(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    try:
        node = RobotNode()
    except (config.ConfigError, ValueError, OSError) as e:
        print(f'設定の誤りで起動できません: {e}', file=sys.stderr)
        rclpy.shutdown()
        return 1
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # 端末の Ctrl+C では、端末と launch の両方から SIGINT が届く。2回目で送信を途切れさせない
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.send_stop()
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
