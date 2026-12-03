/*====================================================================
<sts_bus.hpp>
Feetech STS サーボとのやり取り（1本の線を共有する TTL シリアル、1Mbps）。

フレーム: FF FF ID 長さ 命令 引数… チェックサム。返事は命令の所がエラー。2バイトの値は下位が先、
負の値は2の補数でなく bit15 が符号。資料: docs.waveshare.com の ST Servo Memory Map / Servo Communication Protocol

Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once
#include <stdint.h>

// レジスタの番地
namespace sts {
constexpr uint8_t MIN_ANGLE = 9;   // 2バイト。多回転では 0
constexpr uint8_t MODE = 33;       // 0=位置
constexpr uint8_t TORQUE = 40;     // 0=脱力 1=有効 128=今の位置を2048にする（回転数も数え直し）
constexpr uint8_t ACC = 41;        // 8.7 deg/s^2 単位。0=最大
constexpr uint8_t GOAL = 42;       // 2バイト。書くと、TORQUE が0でも力が入る（実機での報告: go-st3215）
constexpr uint8_t TORQUE_LIMIT = 48;
constexpr uint8_t PRESENT = 56;    // 2バイト。多回転でも 0〜4095 で折り返す（同上）
constexpr uint8_t TEMPERATURE = 63;
constexpr uint8_t STATUS = 65;     // bit0=電圧 1=エンコーダ 2=温度 3=電流 5=過負荷

constexpr int STEPS = 4096; // 1回転
} // namespace sts

void stsBusInit();

// id の addr から len バイト読む。返事が無い・壊れていれば false
bool stsRead(uint8_t id, uint8_t addr, uint8_t *out, uint8_t len);

// id の addr に len バイト書く。書けたという返事があれば true
bool stsWrite(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len);

// count 個のサーボへ、目標と速さをまとめて書く（返事は無い）
void stsSyncGoal(const uint8_t *ids, const int32_t *goals, const uint16_t *speeds, int count);

inline int32_t stsDecode(uint8_t lo, uint8_t hi) {
    const int32_t v = ((hi & 0x7F) << 8) | lo;
    return (hi & 0x80) ? -v : v;
}
inline void stsEncode(int32_t v, uint8_t *out) {
    const uint16_t mag = (uint16_t)(v < 0 ? -v : v) & 0x7FFF;
    out[0] = mag & 0xFF;
    out[1] = (mag >> 8) | (v < 0 ? 0x80 : 0);
}
