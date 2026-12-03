/*====================================================================
<sts_bus.cpp>  説明は sts_bus.hpp
Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "sts_bus.hpp"
#include "config.hpp"
#include "defs.hpp"
#include "frame_data.hpp"
#include <Arduino.h>
#include <cstring>

namespace {

constexpr uint8_t INST_READ = 0x02;
constexpr uint8_t INST_WRITE = 0x03;
constexpr uint8_t INST_SYNC_WRITE = 0x83;
constexpr uint8_t BROADCAST = 0xFE;
constexpr uint32_t REPLY_TIMEOUT_US = 3000; // 31バイトの返事は約0.4ms。サーボの応答の遅れを足しても余る
constexpr int MAX_PACKET = 80;

uint8_t g_tx[MAX_PACKET];
int g_tx_len = 0;

uint8_t checksum(const uint8_t *from_id, int n) {
    uint8_t sum = 0;
    for (int i = 0; i < n; i++) {
        sum += from_id[i];
    }
    return ~sum;
}

void send(uint8_t id, uint8_t inst, const uint8_t *params, int n) {
    while (Serial1.available()) { // 前の返事の残りや雑音を捨てる
        Serial1.read();
    }
    g_tx[0] = g_tx[1] = 0xFF;
    g_tx[2] = id;
    g_tx[3] = n + 2;
    g_tx[4] = inst;
    memcpy(g_tx + 5, params, n);
    g_tx[5 + n] = checksum(g_tx + 2, n + 3);
    g_tx_len = n + 6;
    Serial1.write(g_tx, g_tx_len);
}

// id からの返事を待ち、引数を out に入れる。線の作りによっては自分が送った物も聞こえるので、
// 送った物とまったく同じ並びが先頭に来たら読み飛ばす。
bool receive(uint8_t id, uint8_t *out, uint8_t len) {
    uint8_t buf[MAX_PACKET * 2];
    int n = 0;
    const uint32_t start = micros();
    while (micros() - start < REPLY_TIMEOUT_US) {
        if (!Serial1.available()) {
            delayMicroseconds(20);
            continue;
        }
        if (n == (int)sizeof(buf)) {
            return false;
        }
        buf[n++] = Serial1.read();
        int from = (n >= g_tx_len && memcmp(buf, g_tx, g_tx_len) == 0) ? g_tx_len : 0;
        for (; from + len + 6 <= n; from++) {
            const uint8_t *p = buf + from;
            if (p[0] == 0xFF && p[1] == 0xFF && p[2] == id && p[3] == len + 2 &&
                p[len + 5] == checksum(p + 2, len + 3)) {
                memcpy(out, p + 5, len);
                return true;
            }
        }
    }
    return false;
}

} // namespace

void stsBusInit() {
    Serial1.setRxBufferSize(512);
    Serial1.begin(STS_BAUD, SERIAL_8N1, STS_RX, STS_TX);
    Serial1.setRxFIFOFull(1); // 1バイトごとに受け取る（溜まるのを待つと返事の締め切りに間に合わない）
}

bool stsRead(uint8_t id, uint8_t addr, uint8_t *out, uint8_t len) {
    const uint8_t params[2] = {addr, len};
    send(id, INST_READ, params, 2);
    return receive(id, out, len);
}

bool stsWrite(uint8_t id, uint8_t addr, const uint8_t *data, uint8_t len) {
    uint8_t params[16];
    params[0] = addr;
    memcpy(params + 1, data, len);
    send(id, INST_WRITE, params, len + 1);
    uint8_t none;
    return receive(id, &none, 0);
}

void stsSyncGoal(const uint8_t *ids, const int32_t *goals, const uint16_t *speeds, int count) {
    if (count <= 0) {
        return;
    }
    uint8_t params[2 + MAX_SERVOS * 7];
    params[0] = sts::GOAL;
    params[1] = 6; // 目標・時間・速さ
    for (int i = 0; i < count; i++) {
        uint8_t *p = params + 2 + i * 7;
        p[0] = ids[i];
        stsEncode(goals[i], p + 1);
        p[3] = p[4] = 0;
        stsEncode(speeds[i], p + 5);
    }
    send(BROADCAST, INST_SYNC_WRITE, params, 2 + count * 7);
}
