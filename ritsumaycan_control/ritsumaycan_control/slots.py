"""ESP32 とやり取りする24個の int16 の組み立てと読み取り。

割り当ての表は firmware/ritsumaycan_211/src/frame_data.hpp（Damiao の6個は damiao.cpp 先頭）。
両方を同時に直すこと。test/test_firmware_sim.py が本物のファームのソースとつないで確かめる。
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, Iterable, List, Sequence, Tuple

SLOT_COUNT = 24
SLOTS_PER_MOTOR = 6
MAX_MOTORS = 2
MAX_SERVOS = 8

SLOT_SERVO = 12
SLOT_SERVO_STATE = 20
SLOT_SERVO_MASK = 21
SLOT_FLAGS = 22
SLOT_HEARTBEAT = 23

HEARTBEAT_MAX = 30000
SERVO_STEPS = 4096  # サーボ1回転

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


# 止めたサーボの理由。ファームの sts_task.hpp の StsFault と一致させること
SERVO_FAULTS = {
    1: '返事が途絶えた（電源・線・ID）', 2: '動かしている間に電源が入り直した', 3: '多回転の設定がファームの表と合わない',
    4: '回転数の数え直しに失敗した', 5: '電圧の異常', 6: 'エンコーダの異常', 7: '熱すぎる', 8: '電流の流れすぎ', 9: '力のかけすぎ',
}


def _i16(value: float) -> int:
    return max(-32768, min(32767, int(round(value))))


def next_heartbeat(value: int) -> int:
    """1〜30000 を回る。0 は「PCが生きていない」の意味なので使わない。"""
    return value % HEARTBEAT_MAX + 1


def encode_command(heartbeat: int, motor_vel: Dict[int, float] | None = None,
                   servo_steps: Dict[int, float] | None = None, servo_hold: Iterable[int] = (),
                   servo_move: bool = False) -> List[int]:
    """指令24個を作る。

    motor_vel    {モータ番号: 速度[rad/s]}。載せなかったモータは脱力
    servo_steps  {サーボ番号: 目標[step]}
    servo_hold   力を入れておくサーボの番号。載せなかったサーボは力が抜ける
    servo_move   目標へ動かしてよいか。False なら今の位置で止まっている
    """
    out = [0] * SLOT_COUNT
    for motor, vel in (motor_vel or {}).items():
        base = (motor - 1) * SLOTS_PER_MOTOR
        out[base] = MODE_VEL
        out[base + 1] = _i16(vel / VEL_SCALE)
    for servo, steps in (servo_steps or {}).items():
        out[SLOT_SERVO + servo - 1] = _i16(steps)
    out[SLOT_SERVO_MASK] = sum(1 << (n - 1) for n in servo_hold)
    out[SLOT_FLAGS] = int(servo_move)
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
class ServoFeedback:
    position: int    # [step]。ESP32 が折り返しをつないだ値
    online: bool
    active: bool     # 力を入れて位置を保っている
    fault: bool


@dataclass
class Feedback:
    motors: Dict[int, MotorFeedback]
    servos: Dict[int, ServoFeedback]
    fault_reason: str       # 止めたサーボのうち、番号が一番小さい物の理由
    hottest: int            # 一番熱いサーボの温度 [℃]
    link_alive: bool
    moving_allowed: bool
    latched: bool
    heartbeat: int


def decode_feedback(data: Sequence[int]) -> Feedback:
    if len(data) != SLOT_COUNT:
        raise ValueError(f'スロットが{SLOT_COUNT}個ではありません: {len(data)}個')
    motors = {}
    for i in range(MAX_MOTORS):
        s = data[i * SLOTS_PER_MOTOR:(i + 1) * SLOTS_PER_MOTOR]
        motors[i + 1] = MotorFeedback(s[0], s[1], s[3] * POS_SCALE, s[4] * VEL_SCALE, s[5] * TORQUE_SCALE)
    state, mask, flags = (data[i] & 0xFFFF for i in (SLOT_SERVO_STATE, SLOT_SERVO_MASK, SLOT_FLAGS))
    servos = {i + 1: ServoFeedback(data[SLOT_SERVO + i], bool(state >> (i + 8) & 1), bool(state >> i & 1),
                                   bool(mask >> i & 1)) for i in range(MAX_SERVOS)}
    return Feedback(motors=motors, servos=servos, fault_reason=SERVO_FAULTS.get(flags >> 8, ''), hottest=mask >> 8,
                    link_alive=bool(flags & 1), moving_allowed=bool(flags & 2), latched=bool(flags & 4),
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
