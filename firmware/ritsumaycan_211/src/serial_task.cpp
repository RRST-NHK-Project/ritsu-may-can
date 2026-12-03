/*====================================================================
<serial_task.cpp>
・シリアル通信まわりのタスク実装

PCから送信されるデータ構造（フレーム）は以下のとおり．

Frame Structure:
[START_BYTE][DEVICE_ID][LENGTH][DATA...][CHECKSUM]
- START_BYTE: 0xAA
- DEVICE_ID: config.hpp の DEVICE_ID
- LENGTH: Number of data bytes (Tx16NUM * 2)
- DATA: int16 data (big-endian)
- CHECKSUM: XOR of all bytes except START_BYTE

START_BYTE（1バイト）
   - フレームの開始を示す固定値（ROS側とマイコンで揃える）
   - 0xAA

ID（1バイト）
   - 送信元または宛先デバイスID（マイコンごとに異なる値を設定する）
   - 例: DEVICE_ID

LEN（1バイト）
   - データ部分（DATA）の長さ（バイト単位）
   - 例: Tx16NUM * 2（16bitデータをバイト数に換算）

DATA（可変長）
   - 16bit単位のデータ配列
   - Tx16NUM / Rx16NUM の数だけ送信
   - 1つの16bitデータは
        上位バイト: (data >> 8)
        下位バイト: (data & 0xFF)

CHECKSUM（1バイト）
   - フレームの整合性チェック用
   - 計算方法: ID ^ LEN ^ DATA[0] ^ DATA[1] ^ ... ^ DATA[n]

Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "config.hpp"
#include "defs.hpp"
#include "frame_data.hpp"
#include "status_led.hpp"
#include <Arduino.h>
#include <cstring>

static portMUX_TYPE g_frame_lock = portMUX_INITIALIZER_UNLOCKED;

#define START_BYTE 0xAA // ROS側と揃える，基本的に変更する必要はない，フレーム破損時の復帰に使用

// ================= TX =================

uint8_t Tx_8Data[1 + 1 + 1 + Tx16NUM * 2 + 1];
// START + ID + LEN + DATA + CHECKSUM

// ================= RX =================

enum RxState {
    WAIT_START,
    WAIT_ID,
    WAIT_LEN,
    WAIT_DATA,
    WAIT_CHECKSUM
};

RxState rx_state = WAIT_START;

uint8_t rx_id = 0;
uint8_t rx_len = 0;
uint8_t rx_buf[Rx16NUM * 2];
uint8_t rx_index = 0;
uint8_t rx_checksum = 0;

// 生存カウンタが最後に変わった時刻[ms]。g_heartbeat_seen が false の間は一度も来ていない。
static volatile uint32_t g_heartbeat_ms = 0;
static volatile bool g_heartbeat_seen = false;
static int16_t g_heartbeat_last = 0;

bool serialCommandAlive() {
    return g_heartbeat_seen && (millis() - g_heartbeat_ms) <= CMD_TIMEOUT_MS;
}

// 受け取ったフレームの生存カウンタを見る。0（ros2can が起動直後に送る全部0）は数えない。
static void noteHeartbeat(int16_t value) {
    if (value != 0 && value != g_heartbeat_last) {
        g_heartbeat_last = value;
        g_heartbeat_ms = millis();
        g_heartbeat_seen = true;
    }
}

// Rx_16Data全体をロックしてコピーする。モード・目標・生存カウンタが別フレームの値と混ざらないように。
void serialSnapshotRx(int16_t *out) {
    portENTER_CRITICAL(&g_frame_lock);
    std::memcpy(out, (const void *)Rx_16Data, sizeof(int16_t) * Rx16NUM);
    portEXIT_CRITICAL(&g_frame_lock);
}

// Tx_16Dataのstart番目からcount個をロックして書き込む(上と同じ理由)。
void serialWriteTx(int start, const int16_t *values, int count) {
    if (start < 0 || count <= 0 || start + count > Tx16NUM) {
        return;
    }
    portENTER_CRITICAL(&g_frame_lock);
    for (int i = 0; i < count; i++) {
        Tx_16Data[start + i] = values[i];
    }
    portEXIT_CRITICAL(&g_frame_lock);
}

constexpr uint32_t TX_PERIOD_MS = 5; // 送信周期（ミリ秒）

void send_frame();
void receive_frame();

// ================= TASK =================

// 送受信タスク
void serialTask(void *) {
    TickType_t last_tx = xTaskGetTickCount();

    while (1) {
        // RXは毎ループ呼び出す
        receive_frame();

        // TXのみ周期管理
        if (xTaskGetTickCount() - last_tx >= pdMS_TO_TICKS(TX_PERIOD_MS)) {
            send_frame();
            last_tx = xTaskGetTickCount();
        }

        statusLedUpdate();

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

// ================= TX =================
// 送信用関数
void send_frame() {
    int16_t tx_data_snapshot[Tx16NUM] = {0};

    portENTER_CRITICAL(&g_frame_lock);
    std::memcpy(tx_data_snapshot, (const void *)Tx_16Data, sizeof(tx_data_snapshot));
    portEXIT_CRITICAL(&g_frame_lock);

    Tx_8Data[0] = START_BYTE;
    Tx_8Data[1] = DEVICE_ID;
    Tx_8Data[2] = Tx16NUM * 2;

    uint8_t checksum = 0;
    checksum ^= Tx_8Data[1];
    checksum ^= Tx_8Data[2];

    for (int i = 0; i < Tx16NUM; i++) {
        Tx_8Data[3 + i * 2] = (uint8_t)(tx_data_snapshot[i] >> 8);
        Tx_8Data[3 + i * 2 + 1] = (uint8_t)(tx_data_snapshot[i] & 0xFF);
        checksum ^= Tx_8Data[3 + i * 2];
        checksum ^= Tx_8Data[3 + i * 2 + 1];
    }

    Tx_8Data[3 + Tx16NUM * 2] = checksum;

    Serial.write(Tx_8Data, sizeof(Tx_8Data));
}

// ================= RX =================
// 受信用関数
void receive_frame() {
    while (Serial.available()) {
        uint8_t b = Serial.read();

        // 以下ステートマシン，1バイトずつ処理し，状態を遷移させる．
        // １バイトずつ確実にフレームを積み上げる

        switch (rx_state) {

        case WAIT_START: // 同期点を待つ
            if (b == START_BYTE) {
                rx_state = WAIT_ID; // 同期できたら次の状態へ遷移
            }
            break;

        case WAIT_ID:            // IDを受信
            rx_id = b;           // IDを格納
            rx_checksum = b;     // チェックサムを更新
            rx_state = WAIT_LEN; // 次の状態へ遷移
            break;

        case WAIT_LEN:
            rx_len = b;       // データ長を格納
            rx_checksum ^= b; // チェックサムを更新

            if (rx_len > Rx16NUM * 2) {
                rx_state = WAIT_START; // データ長が不正な場合は同期からやり直し
            } else {
                rx_index = 0;
                rx_state = WAIT_DATA; // データ長が問題ない場合は次の状態に遷移
            }
            break;

        case WAIT_DATA:
            rx_buf[rx_index++] = b; // インデックスを更新しながらデータを順番に格納する
            rx_checksum ^= b;       // チェックサムを更新

            if (rx_index >= rx_len) {
                rx_state = WAIT_CHECKSUM; // データの格納が終わったら次の状態に遷移
            }
            break;

        case WAIT_CHECKSUM:
            if (rx_checksum == b && rx_id == DEVICE_ID) { // データが破損していないこと，IDが自機と一致することを確認

                statusLedPulseSerial(); // シリアル受信時にLEDをパルス点灯させる

                // ===== int16 デコード =====
                // 上位・下位で分割されたデータを復元
                int16_t decoded_values[Rx16NUM] = {0};
                for (int i = 0; i < rx_len / 2; i++) {
                    decoded_values[i] =
                        (int16_t)((rx_buf[i * 2] << 8) |
                                  rx_buf[i * 2 + 1]);
                }

                portENTER_CRITICAL(&g_frame_lock);
                std::memcpy((void *)Rx_16Data, decoded_values, sizeof(decoded_values));
                portEXIT_CRITICAL(&g_frame_lock);
                noteHeartbeat(decoded_values[SLOT_HEARTBEAT]);
            }

            rx_state = WAIT_START; // 最初の状態に戻す
            break;
        }
    }
}
