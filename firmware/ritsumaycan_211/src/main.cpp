/*====================================================================
Ritsu may CAN（キャチロボ2026）のファームウェア
創機立動基板（SOKI 基板、XIAO ESP32-S3）2枚に、同じソースを役目を変えて書き込む（config.hpp の先頭）。
  CAN : Damiao DM2325・DM3519（CAN線はDamiao専用）      → damiao.cpp（env:base だけ）
  ピン: 手先の PWMサーボ2・DCモータ2・スイッチ1         → local_io.cpp（両方。env:base では何もつながない）
  USB : PC（ros2can）と int16 を24個ずつやり取り        → serial_task.cpp, frame_data.hpp
設定は config.hpp。

Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "config.hpp"
#include "damiao.hpp"
#include "defs.hpp"
#include "local_io.hpp"
#include "serial_task.hpp"
#include <Arduino.h>

void setup() {
    localIoInit(); // 最初に、DCモータの線を0にする

    Serial.begin(115200);
    delay(200);

    pinMode(LED, OUTPUT);
    for (int i = 0; i < 5; i++) {
        digitalWrite(LED, HIGH);
        delay(50);
        digitalWrite(LED, LOW);
        delay(50);
    }

#if USE_DAMIAO
    damiaoInit();
#endif
    xTaskCreate(serialTask, "serialTask", 4096, NULL, 10, NULL);
#if USE_DAMIAO
    xTaskCreate(damiaoTask, "damiaoTask", 4096, NULL, 11, NULL);
#endif
    xTaskCreate(localIoTask, "localIoTask", 4096, NULL, 11, NULL);
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
