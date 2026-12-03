/*====================================================================
<serial_task.hpp>
・シリアル通信関連のタスクと関数のヘッダーファイル
Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once

#include <Arduino.h>

void serialTask(void *); // 送受信を同時に行うタスク

// PCのノードが生きているか。生存カウンタ（SLOT_HEARTBEAT）が0以外の新しい値に変わった時刻から
// CMD_TIMEOUT_MS 以内ならtrue。
// フレームが届いているだけでは「生きている」としない: ros2can は、指令を出していたノードが
// 落ちても、最後の指令を20Hzで送り直し続けるため（ros2can docs/internals.md 6章）。
bool serialCommandAlive();

// Rx_16Data を排他して写し取る
void serialSnapshotRx(int16_t *out);

// Tx_16Data の start 番目から count 個を排他して書く
void serialWriteTx(int start, const int16_t *values, int count);
