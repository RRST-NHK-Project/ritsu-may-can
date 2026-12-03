"""ESP32 とやり取りする24個の int16 の組み立てと読み取り。

割り当ての表は firmware/ritsumaycan_211/src/frame_data.hpp（Damiao の6個は damiao.cpp 先頭）。
両方を同時に直すこと。test/test_firmware_sim.py が本物のファームのソースとつないで確かめる。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple

SLOT_COUNT = 24
SLOTS_PER_MOTOR = 6
MAX_MOTORS = 3

SLOT_SERVO = 18
SLOT_DC1 = 19
SLOT_SWITCH = 21
SLOT_FLAGS = 22
SLOT_HEARTBEAT = 23

HEARTBEAT_MAX = 30000

MODE_DISABLE = 0
MODE_VEL = 1

POS_SCALE = 0.001  # rad
VEL_SCALE = 0.01   # rad/s
TORQUE_SCALE = 0.001  # N·m
POS_WRAP = 25.0    # 位置の返事は ±12.5rad で一周する

STATE_DISABLED = 0
STATE_ENABLED = 1
STATE_NAMES = {
    0: '脱力', 1: '有効', 5: 'センサ読み取りエラー', 6: 'パラメータ読み取りエラー',
    7: '暴走を見つけて停止（モータと配線を点検する）', 8: '過電圧', 9: '低電圧', 10: '過電流',
    11: 'MOS過熱', 12: 'コイル過熱', 13: '通信喪失', 14: '過負荷', 15: 'ESP32が停止中',
}


def _i16(value: float) -> int:
    return max(-32768, min(32767, int(round(value))))


def next_heartbeat(value: int) -> int:
    """1〜30000 を回る。0 は「PCが生きていない」の意味なので使わない。"""
    return value % HEARTBEAT_MAX + 1


def encode_command(heartbeat: int, motor_vel: Dict[int, float] | None = None,
                   servo_deg: float = 0.0, duty_percent: Sequence[float] = (0.0, 0.0),
                   io_enable: bool = False) -> List[int]:
    """指令24個を作る。motor_vel は {モータ番号: 速度[rad/s]}。載せなかったモータは脱力。"""
    out = [0] * SLOT_COUNT
    for motor, vel in (motor_vel or {}).items():
        base = (motor - 1) * SLOTS_PER_MOTOR
        out[base] = MODE_VEL
        out[base + 1] = _i16(vel / VEL_SCALE)
    if io_enable:
        out[SLOT_SERVO] = _i16(servo_deg * 10)
        out[SLOT_DC1] = _i16(duty_percent[0] * 10)
        out[SLOT_DC1 + 1] = _i16(duty_percent[1] * 10)
        out[SLOT_FLAGS] = 1
    out[SLOT_HEARTBEAT] = heartbeat
    return out


@dataclass
class MotorFeedback:
    state: int
    counter: int
    position: float  # ±12.5rad で一周した値
    velocity: float
    torque: float


@dataclass
class Feedback:
    motors: Dict[int, MotorFeedback]
    servo_deg: float | None  # まだ出していなければ None
    duty_percent: Tuple[float, float]
    switches: Dict[str, bool]
    link_alive: bool
    io_enabled: bool
    io_latched: bool
    heartbeat: int


def decode_feedback(data: Sequence[int]) -> Feedback:
    if len(data) != SLOT_COUNT:
        raise ValueError(f'スロットが{SLOT_COUNT}個ではありません: {len(data)}個')
    motors = {}
    for i in range(MAX_MOTORS):
        s = data[i * SLOTS_PER_MOTOR:(i + 1) * SLOTS_PER_MOTOR]
        motors[i + 1] = MotorFeedback(s[0], s[1], s[3] * POS_SCALE, s[4] * VEL_SCALE, s[5] * TORQUE_SCALE)
    flags = data[SLOT_FLAGS]
    return Feedback(
        motors=motors,
        servo_deg=None if data[SLOT_SERVO] < 0 else data[SLOT_SERVO] / 10,
        duty_percent=(data[SLOT_DC1] / 10, data[SLOT_DC1 + 1] / 10),
        switches={'sw2': bool(data[SLOT_SWITCH] & 1), 'sw3': bool(data[SLOT_SWITCH] & 2)},
        link_alive=bool(flags & 1), io_enabled=bool(flags & 2), io_latched=bool(flags & 4),
        heartbeat=data[SLOT_HEARTBEAT])


# ---- USBシリアルのフレーム（ros2can の frame_codec.py と同じ形。実機では ros2can が受け持つ） ----

def encode_frame(device_id: int, data: Sequence[int]) -> bytes:
    body = bytes([device_id, SLOT_COUNT * 2]) + b''.join((v & 0xFFFF).to_bytes(2, 'big') for v in data)
    checksum = 0
    for b in body:
        checksum ^= b
    return b'\xaa' + body + bytes([checksum])


def pop_frames(buf: bytearray) -> List[Tuple[int, List[int]]]:
    """buf の先頭から読めるだけフレームを取り出す（読んだ分は buf から消える）。"""
    size = 4 + SLOT_COUNT * 2
    frames = []
    while len(buf) >= size:
        checksum = 0
        for b in buf[1:size]:
            checksum ^= b
        if buf[0] != 0xAA or buf[2] != SLOT_COUNT * 2 or checksum != 0:
            del buf[0]
            continue
        frames.append((buf[1], [int.from_bytes(buf[i:i + 2], 'big', signed=True)
                                for i in range(3, size - 1, 2)]))
        del buf[:size]
    return frames
