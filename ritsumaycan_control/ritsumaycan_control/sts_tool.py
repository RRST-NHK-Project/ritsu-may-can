"""Feetech STS サーボの ID を調べ、設定する道具。サーボの USB 変換基板を PC に直接つないで使う（ROS 不要）。

  ros2 run ritsumaycan_control sts_tool scan                        つながっているサーボを探す（読むだけ）
  ros2 run ritsumaycan_control sts_tool read  --id 2                主な値を読む
  ros2 run ritsumaycan_control sts_tool nudge --id 2 --steps 100    今の位置から少しだけ動かす（どのサーボか見分ける）
  ros2 run ritsumaycan_control sts_tool release --id 2              力を抜く
  ros2 run ritsumaycan_control sts_tool set-id --id 1 --new-id 2    ID を書き換えて保存する
  ros2 run ritsumaycan_control sts_tool multi-turn --id 2 --on      多回転にして保存する（Z と押し込み）。--off で戻す

工場出荷はどれも ID 1 なので、ID を書き換える時は1個だけつなぐこと。
"""
from __future__ import annotations

import argparse
import sys
import time
from typing import Optional

READ, WRITE = 0x02, 0x03
STEPS = 4096


def decode(lo: int, hi: int) -> int:
    v = (hi & 0x7F) << 8 | lo
    return -v if hi & 0x80 else v


def encode(v: int) -> bytes:
    return bytes([abs(v) & 0xFF, abs(v) >> 8 & 0x7F | (0x80 if v < 0 else 0)])


def packet(servo_id: int, inst: int, params: bytes) -> bytes:
    body = bytes([servo_id, len(params) + 2, inst]) + params
    return b'\xff\xff' + body + bytes([~sum(body) & 0xFF])


class Bus:
    def __init__(self, port):
        self.port = port  # read(n)・write(b)・reset_input_buffer() を持つ物（pyserial の Serial）

    def _ask(self, servo_id: int, inst: int, params: bytes, n: int, timeout: float = 0.02) -> Optional[bytes]:
        self.port.reset_input_buffer()
        sent = packet(servo_id, inst, params)
        self.port.write(sent)
        buf, end = b'', time.monotonic() + timeout
        while time.monotonic() < end:
            buf += self.port.read(64)
            body = buf[len(sent):] if buf.startswith(sent) else buf  # 送った物が自分にも聞こえる線
            for i in range(len(body) - n - 5):
                p = body[i:i + n + 6]
                if p[:2] == b'\xff\xff' and p[2] == servo_id and p[3] == n + 2 and p[-1] == ~sum(p[2:-1]) & 0xFF:
                    return p[5:-1]
        return None

    def read(self, servo_id: int, addr: int, n: int) -> Optional[bytes]:
        return self._ask(servo_id, READ, bytes([addr, n]), n)

    def write(self, servo_id: int, addr: int, data: bytes) -> bool:
        return self._ask(servo_id, WRITE, bytes([addr]) + data, 0) is not None

    def save(self, servo_id: int, addr: int, data: bytes, new_id: Optional[int] = None) -> bool:
        """電源を切っても残る場所へ書く（書き込みの鍵 55 を開けて、書いて、閉める）。読み直して確かめる。"""
        if not (self.write(servo_id, 40, b'\x00') and self.write(servo_id, 55, b'\x00')):
            return False
        self.write(servo_id, addr, data)  # ID を変えた時の返事は、新旧どちらの ID で来るか分からないので見ない
        time.sleep(0.05)
        now = servo_id if new_id is None else new_id
        return self.write(now, 55, b'\x01') and self.read(now, addr, len(data)) == data


def describe(bus: Bus, servo_id: int) -> Optional[str]:
    cfg, now = bus.read(servo_id, 3, 32), bus.read(servo_id, 40, 31)
    if cfg is None or now is None:
        return None
    multi = cfg[6:10] == b'\0\0\0\0'
    return (f'ID {servo_id:3d}  型番コード {cfg[0]}.{cfg[1]}  位置 {decode(now[16], now[17]):5d} step  '
            f'{"多回転" if multi else "1回転"}  動作モード {cfg[30]}  力 {"入" if now[0] == 1 else "切"}  '
            f'{now[22] / 10:.1f} V  {now[23]} ℃  故障 {now[25]}')


def run(bus: Bus, args) -> int:
    if args.command == 'scan':
        found = [t for t in (describe(bus, i) for i in range(1, args.max_id + 1)) if t]
        print('\n'.join(found) if found else '返事なし（サーボの電源・線・基板のジャンパを確認）')
        return 0 if found else 1
    text = describe(bus, args.id)
    if text is None:
        print(f'ID {args.id} が返事をしないので中止')
        return 1
    if args.command == 'read':
        print(text)
        return 0
    ok = False
    if args.command == 'release':
        ok = bus.write(args.id, 40, b'\x00')
    elif args.command == 'nudge':
        # 目標は「力を入れた時の位置」から数える。多回転でも、先に今の位置へ数え直してから動かす
        bus.write(args.id, 40, b'\x00')
        if bus.read(args.id, 9, 4) == b'\0\0\0\0':
            bus.write(args.id, 40, bytes([128]))
            time.sleep(0.05)
        p = bus.read(args.id, 56, 2)
        if p is None:
            print('位置が読めないので中止')
            return 1
        here = decode(*p)
        # 加速・目標・時間・速さ（約26度/秒）。先に今の位置で力を入れ、それから動かす
        ok = all(bus.write(args.id, 41, b'\x14' + encode(g) + b'\0\0' + encode(300)) for g in (here, here + args.steps))
        time.sleep(abs(args.steps) / 300 + 0.5)
        ok = bus.write(args.id, 40, b'\x00') and ok
    elif args.command == 'set-id':
        if bus.read(args.new_id, 5, 1) is not None:
            print(f'ID {args.new_id} のサーボが既にいるので中止')
            return 1
        ok = bus.save(args.id, 5, bytes([args.new_id]), args.new_id)
        args.id = args.new_id
    elif args.command == 'multi-turn':
        ok = bus.save(args.id, 9, b'\0\0' + (b'\0\0' if args.on else encode(STEPS - 1)))
    print(('できました  ' if ok else '失敗しました  ') + (describe(bus, args.id) or '返事なし'))
    return 0 if ok else 1


def parse(argv=None):
    def steps(s):
        v = int(s)
        if not -500 <= v <= 500:
            raise argparse.ArgumentTypeError('-500〜500（約44度まで）')
        return v

    def servo_id(s):
        v = int(s)
        if not 0 <= v <= 253:
            raise argparse.ArgumentTypeError('0〜253')
        return v

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyACM0')
    sub = ap.add_subparsers(dest='command', required=True)
    sub.add_parser('scan').add_argument('--max-id', type=servo_id, default=20)
    for name in ('read', 'nudge', 'release', 'set-id', 'multi-turn'):
        p = sub.add_parser(name)
        p.add_argument('--id', type=servo_id, required=True)
        if name == 'nudge':
            p.add_argument('--steps', type=steps, default=100)
        if name == 'set-id':
            p.add_argument('--new-id', type=servo_id, required=True)
        if name == 'multi-turn':
            g = p.add_mutually_exclusive_group(required=True)
            g.add_argument('--on', action='store_true')
            g.add_argument('--off', dest='on', action='store_false')
    return ap.parse_args(argv)


def main() -> int:
    import serial
    args = parse()
    try:
        port = serial.Serial(args.port, 1000000, timeout=0.002)
    except serial.SerialException as e:
        print(f'{args.port} を開けません。変換基板の USB と --port を確認してください: {e}', file=sys.stderr)
        return 1
    with port:
        return run(Bus(port), args)


if __name__ == '__main__':
    sys.exit(main())
