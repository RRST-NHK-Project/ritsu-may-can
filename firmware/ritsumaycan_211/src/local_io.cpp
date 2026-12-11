/*====================================================================
<local_io.cpp>  基板のピンで直接動かす物（PWMサーボ2・DCモータ2・スイッチ1）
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

// LEDC は 2ch で1つのタイマーを使うので、周波数の違う MD(0,1) とサーボ(4,5) を離してある
constexpr uint8_t CH_MD[2] = {0, 1};
constexpr uint8_t PIN_MD_DIR[2] = {MD1D, MD2D};
constexpr uint8_t CH_SERVO[2] = {4, 5};
constexpr uint8_t PIN_SERVO[2] = {SERVO1, SERVO2};

LocalIoLogic g_logic;

void writeMd(int i, int duty) {
    digitalWrite(PIN_MD_DIR[i], duty > 0 ? HIGH : LOW);
    ledcWrite(CH_MD[i], (uint32_t)abs(duty));
}

void writeServo(int i, float us) {
    static bool attached[2] = {false, false};
    ledcWrite(CH_SERVO[i], (uint32_t)(us * SERVO_PWM_FREQ * SERVO_PWM_MAX_DUTY / 1000000.0f));
    if (!attached[i]) { // 角度が決まってから初めて線をつなぐ（起動時に0度へ跳ねないように）
        ledcAttachPin(PIN_SERVO[i], CH_SERVO[i]);
        attached[i] = true;
    }
}

} // namespace

void localIoInit() {
    for (uint8_t pin : {MD1P, MD1D, MD2P, MD2D}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    for (int i = 0; i < 2; i++) {
        ledcSetup(CH_MD[i], MD_PWM_FREQ, MD_PWM_RESOLUTION);
        ledcWrite(CH_MD[i], 0);
        ledcSetup(CH_SERVO[i], SERVO_PWM_FREQ, SERVO_PWM_RESOLUTION);
    }
    ledcAttachPin(MD1P, CH_MD[0]);
    ledcAttachPin(MD2P, CH_MD[1]);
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
        cmd.move = (rx[SLOT_FLAGS] & FLAG_CMD_MOVE) != 0;
        for (int i = 0; i < LocalIoLogic::SERVOS; i++) {
            cmd.servo_on[i] = (rx[SLOT_FLAGS] & (FLAG_CMD_SERVO1 << i)) != 0;
            cmd.servo_deg[i] = rx[SLOT_SERVO + i] * 0.1f;
        }
        for (int i = 0; i < LocalIoLogic::DCS; i++) {
            cmd.dc_mv[i] = rx[SLOT_DC + i];
        }
        g_logic.update(cmd, PERIOD_MS);

        int16_t out[Tx16NUM - SLOT_SERVO] = {0};
        for (int i = 0; i < LocalIoLogic::DCS; i++) {
            writeMd(i, g_logic.duty(i));
            out[SLOT_DC - SLOT_SERVO + i] = (int16_t)g_logic.mv(i);
        }
        for (int i = 0; i < 2; i++) {
            const bool on = i < LocalIoLogic::SERVOS && g_logic.servoActive(i);
            if (on) {
                writeServo(i, g_logic.servoUs(i));
            }
            out[i] = on ? (int16_t)lroundf(g_logic.servoDeg(i) * 10.0f) : -1;
        }
        out[SLOT_SWITCH - SLOT_SERVO] = digitalRead(SW3) == LOW ? 1 : 0;
        out[SLOT_FLAGS - SLOT_SERVO] = (int16_t)((alive ? FLAG_FB_LINK_ALIVE : 0) | (g_logic.moving() ? FLAG_FB_MOVING : 0) |
                                                 (g_logic.latched() ? FLAG_FB_LATCHED : 0));
        out[SLOT_HEARTBEAT - SLOT_SERVO] = rx[SLOT_HEARTBEAT];
        // 17〜21 は CAN の診断(damiao.cpp が書く)なので飛ばす。フラグと生存カウンタは同じ書き込みにまとめる
        serialWriteTx(SLOT_SERVO, out, SLOT_CAN - SLOT_SERVO);
        serialWriteTx(SLOT_FLAGS, &out[SLOT_FLAGS - SLOT_SERVO], Tx16NUM - SLOT_FLAGS);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PERIOD_MS));
    }
}
