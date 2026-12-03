/*====================================================================
<sts_task.cpp>  手先のシリアルサーボを動かすタスク（20ms ごと）

■ 1周期でやること
  1. 全サーボのレジスタ 40〜70 を1個ずつ読む（位置・力の状態・目標・温度・故障）
  2. 力を入れる / 抜く（PC の指示どおり）
  3. 動かしてよい時だけ、目標へ速さの上限を守って近づけ、まとめて書く

■ 勝手に動かないための決まり
  ・力を入れる前に、目標を「今の位置」にそろえる。STS は目標を書くだけで力が入るので、
    古い目標を送るとそこへ飛んでいく。
  ・多回転のサーボは、位置の返事が 0〜4095 で折り返すのに、目標は中の回転数で数える。
    回転数は外から読めないので、力を入れるたびに「今の位置 = 2048」に数え直させ（TORQUE に128）、
    ESP32 が持つ続きの位置との差を覚えておく。
  ・サーボだけ電源が入り直すと回転数がずれ、次の目標で1回転以上走る。毎周期、書く直前に
    「力が入っているか」「目標が書いた値のままか」を確かめ、違えば書かずに止める。
    返事が無かった周期も書かない（起動し直している最中かもしれない）。
  ・PC の途絶では、動きを止めて力は入れたままにする（脱力すると Z が落ち、ワークも落ちる）。
    通信が戻っても、PC が一度「動かさない」を送るまで動かない。
  ・止めたサーボ（故障）は、PC がそのサーボの力を抜く指示を送ると解除される。

Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "sts_task.hpp"
#include "config.hpp"
#include "frame_data.hpp"
#include "serial_task.hpp"
#include "sts_bus.hpp"
#include <Arduino.h>
#include <algorithm>
#include <cmath>

namespace {

constexpr uint32_t PERIOD_MS = 20;
constexpr int LOST_READS = 5;        // 続けてこの回数読めなければ途絶
constexpr int CALIBRATE_SLACK = 20;  // 数え直した直後の 2048 からのずれの許し [step]
constexpr uint8_t GOAL_ACC = 50;     // 加速の上限（50 = 435 deg/s^2）

struct Config {
    uint8_t id;
    bool multi;
    int16_t min, max;
    uint16_t speed, torque;
};
constexpr Config kServos[] = STS_SERVOS;
constexpr int kCount = sizeof(kServos) / sizeof(kServos[0]);
static_assert(kCount <= MAX_SERVOS, "STS_SERVOS は8行まで");

struct Servo {
    bool online = false;
    bool fresh = false;         // この周期に返事があった
    bool torque = false;        // サーボが「力が入っている」と返した
    bool active = false;        // こちらが力を入れて、位置を保っている
    StsFault fault = STS_OK;
    int misses = 0;
    int32_t raw = 0;            // サーボが返した位置 0〜4095
    int32_t pos = 0;            // 折り返しをつないだ位置（PC とやり取りする値）
    int32_t shift = 0;          // pos - サーボの中の数え方
    float cmd = 0;              // 今の目標（pos の数え方）
    int32_t written = 0;        // サーボに最後に書いた目標
    int32_t confirmed = 0;      // サーボが持っていると確かめた目標（まとめて書く命令は返事が無く、抜けることがある）
    uint8_t temperature = 0;
};
Servo g_servo[kCount];
bool g_latched = true; // 起動直後は、PC が「動かさない」を送るまで動かさない

StsFault faultOf(uint8_t status) {
    return status & 0x01 ? STS_VOLTAGE
         : status & 0x02 ? STS_ENCODER
         : status & 0x04 ? STS_HEAT
         : status & 0x08 ? STS_CURRENT
         : status & 0x20 ? STS_OVERLOAD : STS_OK;
}

void stop(Servo &s, StsFault why) {
    s.active = false;
    s.fault = why;
}

bool writeByte(const Config &c, uint8_t addr, uint8_t v) { return stsWrite(c.id, addr, &v, 1); }

void poll(const Config &c, Servo &s) {
    uint8_t d[31]; // 40〜70
    s.fresh = false;
    if (!stsRead(c.id, sts::TORQUE, d, sizeof(d))) {
        if (++s.misses >= LOST_READS) {
            if (s.active) {
                stop(s, STS_LOST);
            }
            s.online = false;
        }
        return;
    }
    s.misses = 0;
    const auto reg = [&d](uint8_t addr) { return &d[addr - sts::TORQUE]; };
    const int32_t raw = stsDecode(reg(sts::PRESENT)[0], reg(sts::PRESENT)[1]);
    if (!s.online || !c.multi) {
        s.pos = raw; // 1回転のサーボは返事がそのまま角度。多回転は、つながった時から数え始める
    } else {
        const int32_t d1 = (raw - s.raw) % sts::STEPS;
        s.pos += d1 > sts::STEPS / 2 ? d1 - sts::STEPS : d1 < -sts::STEPS / 2 ? d1 + sts::STEPS : d1;
    }
    s.raw = raw;
    s.online = s.fresh = true;
    s.torque = *reg(sts::TORQUE) == 1;
    s.temperature = *reg(sts::TEMPERATURE);
    if (!s.active) {
        return;
    }
    const int32_t goal = stsDecode(reg(sts::GOAL)[0], reg(sts::GOAL)[1]);
    if (goal == s.written) {
        s.confirmed = goal;
    }
    if (!s.torque || goal != s.confirmed) {
        stop(s, STS_RESTARTED);
    } else if (const StsFault f = faultOf(*reg(sts::STATUS))) {
        stop(s, f);
    }
}

// 今の位置のまま力を入れる。動かない。
void engage(const Config &c, Servo &s) {
    uint8_t limits[4], mode;
    if (!stsRead(c.id, sts::MIN_ANGLE, limits, 4) || !stsRead(c.id, sts::MODE, &mode, 1)) {
        return; // 次の周期でやり直す。読めないままなら途絶になる
    }
    const bool multi = !limits[0] && !limits[1] && !limits[2] && !limits[3];
    if (mode != 0 || multi != c.multi) {
        stop(s, STS_SETTINGS);
        return;
    }
    if (!writeByte(c, sts::TORQUE, 0)) {
        return;
    }
    uint8_t p[2];
    if (c.multi) {
        writeByte(c, sts::TORQUE, 128); // 返事が来ないことがあっても、結果は次の読み取りで確かめる
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (!stsRead(c.id, sts::PRESENT, p, 2)) {
        return;
    }
    const int32_t now = stsDecode(p[0], p[1]);
    if (c.multi && std::abs(now - sts::STEPS / 2) > CALIBRATE_SLACK) {
        writeByte(c, sts::TORQUE, 0);
        stop(s, STS_CALIBRATE);
        return;
    }
    s.raw = now;
    s.shift = c.multi ? s.pos - now : 0;
    s.pos = now + s.shift;
    s.cmd = s.pos;
    s.written = s.confirmed = now;

    uint8_t t[2], g[7] = {GOAL_ACC};
    stsEncode(c.torque, t);
    stsEncode(now, g + 1);
    stsEncode(c.speed, g + 5);
    if (stsWrite(c.id, sts::TORQUE_LIMIT, t, 2) && stsWrite(c.id, sts::ACC, g, 7) && writeByte(c, sts::TORQUE, 1)) {
        s.active = true;
    }
}

void release(const Config &c, Servo &s) {
    if (!s.torque || writeByte(c, sts::TORQUE, 0)) {
        s.active = s.torque = false;
        s.fault = STS_OK;
    }
}

} // namespace

void stsInit() { stsBusInit(); }

void stsTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_ms = millis();
    uint32_t cycle = 0;
    while (1) {
        cycle++;
        // 生きているかを先に調べ、その後でスロットを写す。逆にすると、途絶の後に届いた最初の
        // フレームで「古い0 + 生きている」の組み合わせを読み、止めたままが勝手に外れる。
        const bool alive = serialCommandAlive();
        int16_t rx[Rx16NUM];
        serialSnapshotRx(rx);
        const bool want_move = rx[SLOT_FLAGS] & FLAG_CMD_MOVE;
        if (!alive) {
            g_latched = true;
        } else if (!want_move) {
            g_latched = false;
        }
        const bool move = alive && want_move && !g_latched;

        const uint32_t now_ms = millis();
        const float dt = std::min<uint32_t>(now_ms - last_ms, 100) / 1000.0f;
        last_ms = now_ms;

        uint8_t ids[kCount];
        int32_t goals[kCount];
        uint16_t speeds[kCount];
        int n = 0;
        for (int i = 0; i < kCount; i++) {
            const Config &c = kServos[i];
            Servo &s = g_servo[i];
            // つながっていないサーボは1周期に1個だけ探す（返事を待つ時間で、他のサーボが遅れるため）
            if (s.online || cycle % kCount == (uint32_t)i) {
                poll(c, s);
            }
            if (alive && s.fresh) { // 途絶している間は、力の入り切りを変えない
                const bool hold = (rx[SLOT_SERVO_MASK] >> i) & 1;
                if (!hold && (s.torque || s.active || s.fault)) {
                    release(c, s);
                } else if (hold && !s.active && !s.fault && !g_latched) {
                    engage(c, s);
                }
            } else if (alive && !s.online && !((rx[SLOT_SERVO_MASK] >> i) & 1)) {
                s.fault = STS_OK;
            }
            if (s.active && s.fresh && move) {
                float want = rx[SLOT_SERVO + i];
                if (!c.multi) {
                    want = std::min<float>(std::max<float>(want, c.min), c.max);
                }
                const float step = c.speed * dt;
                s.cmd += std::min(std::max(want - s.cmd, -step), step);
                s.written = lroundf(s.cmd) - s.shift;
                ids[n] = c.id;
                goals[n] = s.written;
                speeds[n++] = c.speed;
            }
        }
        stsSyncGoal(ids, goals, speeds, n);

        int16_t out[Tx16NUM - SLOT_SERVO] = {0};
        uint16_t state = 0, mask = 0;
        uint8_t hottest = 0;
        StsFault first = STS_OK;
        for (int i = 0; i < kCount; i++) {
            const Servo &s = g_servo[i];
            out[i] = (int16_t)std::min<int32_t>(std::max<int32_t>(s.pos, INT16_MIN), INT16_MAX);
            state |= (s.active << i) | (s.online << (i + 8));
            mask |= (s.fault != STS_OK) << i;
            first = first ? first : s.fault;
            hottest = s.online ? std::max(hottest, s.temperature) : hottest;
        }
        out[SLOT_SERVO_STATE - SLOT_SERVO] = (int16_t)state;
        out[SLOT_SERVO_MASK - SLOT_SERVO] = (int16_t)(mask | hottest << 8);
        out[SLOT_FLAGS - SLOT_SERVO] = (int16_t)((alive ? FLAG_FB_LINK_ALIVE : 0) | (move ? FLAG_FB_MOVING_ALLOWED : 0) |
                                                 (g_latched ? FLAG_FB_LATCHED : 0) | first << 8);
        out[SLOT_HEARTBEAT - SLOT_SERVO] = rx[SLOT_HEARTBEAT];
        serialWriteTx(SLOT_SERVO, out, Tx16NUM - SLOT_SERVO);

        vTaskDelay(1); // 間に合わなかった周期でも、必ず他のタスクに CPU を渡す
        if (xTaskGetTickCount() - last_wake > pdMS_TO_TICKS(PERIOD_MS)) {
            last_wake = xTaskGetTickCount(); // 遅れた分をまとめて取り返そうとしない
        } else {
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
        }
    }
}
