from glob import glob

from setuptools import find_packages, setup

package_name = 'ritsumaycan_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RRST NHK Project',
    maintainer_email='rrst@example.com',
    description='キャチロボ2026 Ritsu may CAN を PS4 コントローラで動かすパッケージ',
    license='MIT',
    tests_require=['pytest'],  # 無いと colcon test が pytest を使わない
    entry_points={
        'console_scripts': [
            'robot_node = ritsumaycan_control.robot_node:main',
            'fake_board = ritsumaycan_control.fake_board:main',
            'sts_tool = ritsumaycan_control.sts_tool:main',
        ],
    },
)
