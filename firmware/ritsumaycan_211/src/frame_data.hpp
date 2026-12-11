/*====================================================================
<frame_data.hpp>
PCとやり取りする24個の int16 の割り当て。
PC側 ritsumaycan_control/ritsumaycan_control/slots.py と必ず一致させること
（test/test_firmware_sim.py が、このファームと slots.py をつないで確かめる）。

  番号    PC → ESP32                          ESP32 → PC
  0- 5    モータ1（Damiao。意味は damiao.cpp 先頭の表）
  6-11    モータ2
  12-13   サーボ1・2 の角度 [0.1度]           今出している角度 [0.1度]（まだ出していなければ -1）
  14-15   DC1・2 の電圧 [mV]（±）             今出している電圧 [mV]
  16      （空き）                            bit0=SW3
  17-21   （空き）                            CAN の診断（twai_util.cpp の twaiDiagSlots。2026-12-11 に追加）
                                                17: 状態(0=停止 1=動作中 2=Bus-Off 3=復帰中) + 10×送信待ちの数(99まで)
                                                18: 送信エラーカウンタ  19: 受信エラーカウンタ
                                                20: 起動からのバスエラーの回数(32767まで)
                                                21: Bus-Offから戻した回数(99まで) + 100×ドライバを入れ直した回数(327まで)
  22      bit0=DC とサーボを動かしてよい       bit0=PCの指令が生きている
          bit1・2=サーボ1・2 に信号を出す      bit1=動かしている bit2=止めたまま（ラッチ）
  23      生存カウンタ 1〜30000               最後に受け取った生存カウンタ
          （送るたびに変える。0は無効）

全部0は「全部止める」。ros2can が起動直後に送る全部0は、生存カウンタが0なので
「PCが生きている」とは数えない。

Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once
#include <stdint.h>

#define Tx16NUM 24
#define Rx16NUM 24

#define SLOT_SERVO 12
#define SLOT_DC 14
#define SLOT_SWITCH 16
#define SLOT_CAN 17 // 17〜21 の5個。ESP32 → PC だけ
#define CAN_SLOTS 5
#define SLOT_FLAGS 22
#define SLOT_HEARTBEAT 23

#define FLAG_CMD_MOVE 0x01
#define FLAG_CMD_SERVO1 0x02 // サーボ n は (FLAG_CMD_SERVO1 << (n-1))

#define FLAG_FB_LINK_ALIVE 0x01
#define FLAG_FB_MOVING 0x02
#define FLAG_FB_LATCHED 0x04

extern volatile int16_t Tx_16Data[Tx16NUM];
extern volatile int16_t Rx_16Data[Rx16NUM];
