"""Ritsu may CAN の操作ノード。/joy と ESP32 の返事を Controller に渡し、指令を 50Hz で送る。

  購読  joy (sensor_msgs/Joy)、serial_rx_<ID> (std_msgs/Int16MultiArray、ros2can が出す)
  配信  serial_tx_<ID> (std_msgs/Int16MultiArray)、ritsumaycan/status (std_msgs/String、2Hz)
  <ID> は基板ごと（DAMIAO の基板 = robot.yaml の device_id、手先の基板 = hand_device_id）。

指令を出すノードは1つだけにする（2つ起動すると、互いの指令を上書きし合う）。
同じ serial_tx_<ID> に指令を出す robot_node がほかにも見つかったら、止めて始動させない（両方とも止まる）。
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
CONFLICT_CHECK_SEC = 1.0
CONFLICT_CONFIRM = 2       # 二重起動とみなすまでに、続けて見つかる回数


class RobotNode(Node):
    def __init__(self):
        super().__init__('ritsumaycan')
        default = os.path.join(get_package_share_directory('ritsumaycan_control'), 'config', 'robot.yaml')
        path = self.declare_parameter('config_file', default).value
        mode = self.declare_parameter('mode', 'chosei').value
        cfg = config.load(path)
        self.controller = Controller(cfg, mode)

        ids = self.controller.boards
        self._tx = {d: self.create_publisher(Int16MultiArray, f'serial_tx_{d}', 1) for d in ids}
        self._status = self.create_publisher(String, 'ritsumaycan/status', 1)
        for d in ids:
            self.create_subscription(Int16MultiArray, f'serial_rx_{d}', lambda msg, d=d: self._on_rx(msg, d), 10)
        self.create_subscription(Joy, 'joy', self._on_joy, 10)
        self.create_timer(1.0 / RATE_HZ, self._on_timer)
        self.create_timer(0.5, self._on_status)
        self._conflict_seen = 0
        self.create_timer(CONFLICT_CHECK_SEC, self._check_other_nodes)
        names = '、'.join(f'{d}（{"DAMIAO" if d == cfg.device_id else "手先"}）' if len(ids) > 1 else str(d) for d in ids)
        self.get_logger().info(f'設定 {path} / mode={mode} / ESP32 の番号 {names}')

    def _on_joy(self, msg: Joy) -> None:
        self.controller.on_joy(msg.axes, msg.buttons, time.monotonic())

    def _on_rx(self, msg: Int16MultiArray, device_id: int) -> None:
        if len(msg.data) == slots.SLOT_COUNT:
            self.controller.on_feedback(msg.data, time.monotonic(), device_id)

    def _publish(self, cmd) -> None:
        for d, data in self.controller.commands(cmd).items():
            self._tx[d].publish(Int16MultiArray(data=data))

    def _on_timer(self) -> None:
        self._publish(self.controller.tick(time.monotonic()))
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

    def _same_nodes(self, topic: str) -> int:
        me = self.get_name()
        return sum(1 for i in self.get_publishers_info_by_topic(topic) if i.node_name == me)

    def _check_other_nodes(self) -> None:
        # 同じ名前のノード（robot_node）が同じ serial_tx_<ID> に指令を出していたら、二重起動とみなす。
        # ros2can も起動の途中で一瞬だけ serial_tx に出す側として現れるので、名前で見分け、
        # CONFLICT_CONFIRM 回続けて見つかった時だけ止める
        others = [d for d in self._tx if self._same_nodes(f'serial_tx_{d}') > 1]
        self._conflict_seen = self._conflict_seen + 1 if others else 0
        text = (f'serial_tx_{others[0]} に指令を出す robot_node がほかにもある（二重起動。片方を止める）'
                if self._conflict_seen >= CONFLICT_CONFIRM else None)
        if text != self.controller.conflict:
            if text:
                self.get_logger().error(text)
            else:
                self.get_logger().info('指令を出すノードが1つに戻りました')
        self.controller.set_conflict(text)

    def _on_status(self) -> None:
        self._status.publish(String(data=self.controller.status(time.monotonic())))

    def send_stop(self) -> None:
        for _ in range(5):
            self._publish(self.controller.shutdown_command())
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
