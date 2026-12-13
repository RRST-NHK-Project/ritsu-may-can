"""基板が名乗る番号（DEVICE_ID）と CAN の状態を読み、入っているビルドを当てる。基板には何も送らない。

  ros2 run ritsumaycan_control whoami                  /dev/serial/by-id/ の基板を全部読む
  ros2 run ritsumaycan_control whoami <ポート> ...      指定したポートだけ読む

書き込んだ直後に毎回使う。2026-12-13 は、CAN の線がささった基板に env:hand（CAN なし）が入っていたのに
気づかず、配線を何時間も探した。ros2can は止めてから使う（ポートを取り合う）。

基板は 5ms ごとに [0xAA][番号][48][int16×24 ビッグエンディアン][XOR] を送っているので、読むだけで分かる。
番号だけでは env:hand と env:one を見分けられない（どちらも 212）ので、CAN の状態も見る。
"""
from __future__ import annotations

import glob
import os
import sys
import time
from typing import Callable, List, Optional, Tuple

from . import slots

# config.hpp の BASE_DEVICE_ID・HAND_DEVICE_ID と同じ値（test_firmware_match.py で照合している）
BASE_ID = 211
HAND_ID = 212


def guess_build(device_id: int, can_state: int) -> str:
    """番号と CAN の状態（0=停止）から、入っているビルドを当てる。"""
    can_on = can_state != 0
    if device_id == BASE_ID and can_on:
        return 'env:base（DAMIAO 用）'
    if device_id == HAND_ID and not can_on:
        return 'env:hand（手先用）'
    if device_id == HAND_ID and can_on:
        return 'env:one（1枚で全部）'
    return '不明（このリポジトリのファームではないか、番号が違う）'


def read_frame(read: Callable[[int], bytes], timeout: float = 1.0) -> Optional[Tuple[int, List[int]]]:
    """read(n) を繰り返してフレームを1つ取り出す。timeout 秒たっても来なければ None。"""
    buf = bytearray()
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        chunk = read(256)
        if chunk:
            buf += chunk
        frames = slots.pop_frames(buf)
        if frames:
            return frames[-1]
    return None


def describe(device_id: int, data: List[int]) -> str:
    fb = slots.decode_feedback(data)
    link = '届いている' if fb.link_alive else '来ていない'
    return f'番号 {device_id}  {guess_build(device_id, fb.can.state)}  CAN: {fb.can.text()}  PC からの指令: {link}'


def _read_port(port: str) -> Optional[Tuple[int, List[int]]]:
    import serial  # ROS の試験から import した時に pyserial を要らなくするため、ここで読む
    for dtr in (False, True):  # まずは DTR・RTS を立てずに開く（開いた時に ESP32 をリセットしない）
        s = serial.Serial()
        s.port, s.baudrate, s.timeout = port, 115200, 0.05
        s.dtr, s.rts = dtr, False
        s.open()
        try:
            got = read_frame(s.read)
        finally:
            s.close()
        if got is not None:
            return got
    return None


def ros2can_running() -> bool:
    """ros2can が動いているか。動いている時に読むと、フレームを取り合って運転中の返事が途絶えることがある。"""
    for d in glob.glob('/proc/[0-9]*'):
        try:
            with open(os.path.join(d, 'cmdline'), 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if 'ros2can' in cmd and 'whoami' not in cmd:
            return True
    return False


def main(argv: Optional[List[str]] = None) -> int:
    import serial
    args = sys.argv[1:] if argv is None else argv
    if any(a in ('-h', '--help') for a in args):
        print(__doc__)
        return 0
    if ros2can_running():
        print('ros2can が動いています。止めてから使ってください（launch も、ros2can の画面も）')
        return 1
    ports = args or sorted(glob.glob('/dev/serial/by-id/*'))
    if not ports:
        print('基板が見つかりません（/dev/serial/by-id/ が空）')
        return 1
    rc = 0
    for port in ports:
        name = os.path.basename(port)
        try:
            got = _read_port(port)
        except serial.SerialException as e:
            print(f'{name}: 開けません（{e}）')
            rc = 1
            continue
        if got is None:
            print(f'{name}: 1秒待ってもフレームが来ません')
            rc = 1
        else:
            print(f'{name}: {describe(*got)}')
    return rc


if __name__ == '__main__':
    sys.exit(main())
