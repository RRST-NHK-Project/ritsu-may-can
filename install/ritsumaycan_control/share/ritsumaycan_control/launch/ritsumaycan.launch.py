"""Ritsu may CAN をまとめて起動する。

  ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=chosei     調整（既定）
  ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=ude        手先の腕を1本ずつ調整
  ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=taiken     来場者の体験
  ros2 launch ritsumaycan_control ritsumaycan.launch.py mode:=jitsuen    部員の実演
  ... sim:=<host_sim/ritsumaycan_sim の場所>                             実機なしで試す（手先の基板は同じ場所の
                                                                        ritsumaycan_sim_hand を使う）
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    mode = LaunchConfiguration('mode').perform(context)
    sim = LaunchConfiguration('sim').perform(context)
    config_file = LaunchConfiguration('config_file').perform(context)

    params = [{'mode': mode}]
    if config_file:
        params.append({'config_file': config_file})
    robot = Node(package='ritsumaycan_control', executable='robot_node', name='ritsumaycan',
                 output='screen', parameters=params)
    if sim:
        # 基板が2枚の設定なら、手先の基板の代わりも起動する
        from ament_index_python.packages import get_package_share_directory
        from ritsumaycan_control import config
        cfg = config.load(config_file or os.path.join(
            get_package_share_directory('ritsumaycan_control'), 'config', 'robot.yaml'))
        boards = [(cfg.device_id, sim)]
        if cfg.hand_device_id != cfg.device_id:
            boards.append((cfg.hand_device_id, sim + '_hand'))
        board = [Node(package='ritsumaycan_control', executable='fake_board', name=f'fake_board_{d}', output='screen',
                      parameters=[{'sim_path': path, 'device_id': d}]) for d, path in boards]
    else:
        try:
            ros2can = os.path.join(get_package_prefix('ros2can'), 'lib', 'ros2can', 'ros2can')
        except PackageNotFoundError:
            raise RuntimeError('ros2can が見つかりません。同じワークスペースに入れてビルドしてください（README 参照）')
        # 画面を描き続けるので表示は捨てる。exec にして、Ctrl+C が ros2can に直接届くようにする
        board = [ExecuteProcess(cmd=[f'exec "{ros2can}" --nogui > /dev/null'], shell=True, name='ros2can')]
    return [
        *board,
        # autorepeat_rate: 入力に変化が無くても /joy を送り直す。操作ノードはこれで生存を確かめている
        Node(package='joy', executable='joy_node', name='joy_node', output='screen',
             parameters=[{'autorepeat_rate': 20.0, 'deadzone': 0.05}]),
        robot,
        # 設定の誤りなどで操作ノードが終わったら、残りも終える
        RegisterEventHandler(OnProcessExit(target_action=robot, on_exit=[EmitEvent(event=Shutdown())])),
    ]


def generate_launch_description():
    return LaunchDescription([
        # 同じ Wi-Fi の他の PC の /joy を拾わないように、この PC の中だけで通信する
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
        DeclareLaunchArgument('mode', default_value='chosei', description='chosei / ude / taiken / jitsuen'),
        DeclareLaunchArgument('config_file', default_value='', description='robot.yaml の場所（省略で標準の物）'),
        DeclareLaunchArgument('sim', default_value='', description='host_sim/ritsumaycan_sim の場所（書くと実機なしで動く）'),
        OpaqueFunction(function=_setup),
    ])
