/*====================================================================
<local_io.cpp>  基板のピンで直接動かす物（サーボ1・DC 2・スイッチ2）
計算は local_io_logic.hpp、スロットの意味は frame_data.hpp。

Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "local_io.hpp"
#include "config.hpp"
#include "defs.hpp"
#include "frame_data.hpp"
#include "local_io_logic.hpp"
#include "serial_task.hpp"
#include <Arduino.h>

namespace {

constexpr uint32_t PERIOD_MS = 5;

// LEDC は 2ch で1つのタイマーを使うので、周波数の違う MD(0,1) とサーボ(4) を離してある
constexpr uint8_t CH_MD1 = 0;
constexpr uint8_t CH_MD2 = 1;
constexpr uint8_t CH_SERVO = 4;

LocalIoLogic g_logic;

void writeMd(uint8_t channel, uint8_t dir_pin, int duty) {
    digitalWrite(dir_pin, duty > 0 ? HIGH : LOW);
    ledcWrite(channel, (uint32_t)abs(duty) * MD_PWM_MAX / 1000);
}

void writeServo(float deg) {
    static bool attached = false;
    const float us = SERVO_MIN_US + (SERVO_MAX_US - SERVO_MIN_US) * deg / SERVO_FULL_DEG;
    ledcWrite(CH_SERVO, (uint32_t)(us * SERVO_PWM_FREQ * SERVO_PWM_MAX_DUTY / 1000000.0f));
    if (!attached) { // 角度が決まってから初めて線をつなぐ（起動時に0度へ跳ねないように）
        ledcAttachPin(SERVO1, CH_SERVO);
        attached = true;
    }
}

} // namespace

void localIoInit() {
    for (uint8_t pin : {MD1P, MD1D, MD2P, MD2D}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    ledcSetup(CH_MD1, MD_PWM_FREQ, MD_PWM_RESOLUTION);
    ledcSetup(CH_MD2, MD_PWM_FREQ, MD_PWM_RESOLUTION);
    ledcWrite(CH_MD1, 0);
    ledcWrite(CH_MD2, 0);
    ledcAttachPin(MD1P, CH_MD1);
    ledcAttachPin(MD2P, CH_MD2);
    ledcSetup(CH_SERVO, SERVO_PWM_FREQ, SERVO_PWM_RESOLUTION);
    pinMode(SW2, INPUT_PULLUP);
    pinMode(SW3, INPUT_PULLUP);
}

void localIoTask(void *) {
    TickType_t last_wake = xTaskGetTickCount();
    while (1) {
        // 生きているかを先に調べ、その後でスロットを写す。逆にすると、途絶の後に届いた最初の
        // フレームで「古い0 + 生きている」の組み合わせを読み、止めたままが勝手に外れる。
        const bool alive = serialCommandAlive();
        int16_t rx[Rx16NUM];
        serialSnapshotRx(rx);

        LocalIoLogic::Command cmd;
        cmd.link_alive = alive;
        cmd.enable = (rx[SLOT_FLAGS] & FLAG_CMD_IO_ENABLE) != 0;
        cmd.servo_deg = rx[SLOT_SERVO] * 0.1f;
        cmd.duty[0] = rx[SLOT_DC1];
        cmd.duty[1] = rx[SLOT_DC2];
        g_logic.update(cmd, PERIOD_MS);

        writeMd(CH_MD1, MD1D, g_logic.duty(0));
        writeMd(CH_MD2, MD2D, g_logic.duty(1));
        if (g_logic.servoActive()) {
            writeServo(g_logic.servoDeg());
        }

        int16_t switches = 0;
        if (digitalRead(SW2) == LOW) {
            switches |= 0x01;
        }
        if (digitalRead(SW3) == LOW) {
            switches |= 0x02;
        }
        int16_t flags = 0;
        if (alive) {
            flags |= FLAG_FB_LINK_ALIVE;
        }
        if (g_logic.enabled()) {
            flags |= FLAG_FB_IO_ENABLED;
        }
        if (g_logic.latched()) {
            flags |= FLAG_FB_IO_LATCHED;
        }
        const int16_t out[Tx16NUM - SLOT_SERVO] = {
            (int16_t)(g_logic.servoActive() ? lroundf(g_logic.servoDeg() * 10.0f) : -1),
            (int16_t)g_logic.duty(0),
            (int16_t)g_logic.duty(1),
            switches,
            flags,
            rx[SLOT_HEARTBEAT],
        };
        serialWriteTx(SLOT_SERVO, out, Tx16NUM - SLOT_SERVO);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}
