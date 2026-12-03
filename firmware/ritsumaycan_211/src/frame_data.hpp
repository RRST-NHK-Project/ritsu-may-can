/*====================================================================
<frame_data.hpp>
PCとやり取りする24個の int16 の割り当て。
PC側 ritsumaycan_control/ritsumaycan_control/slots.py と必ず一致させること
（test/test_firmware_sim.py が、このファームと slots.py をつないで確かめる）。

  番号    PC → ESP32                          ESP32 → PC
  0- 5    モータ1（Damiao。意味は damiao.cpp 先頭の表）
  6-11    モータ2
  12-19   サーボ1〜8 の目標 [step]            サーボ1〜8 の位置 [step]
  20      （空き）                            bit0-7=力が入っているサーボ bit8-15=返事があるサーボ
  21      bit0-7=力を入れておくサーボ         bit0-7=止めたサーボ（故障） bit8-15=一番熱いサーボの温度[℃]
  22      bit0=サーボを目標へ動かしてよい     bit0=PCの指令が生きている bit1=動かしている
                                              bit2=止めたまま（ラッチ）
                                              bit8-15=止めたサーボのうち番号が一番小さい物の理由（StsFault）
  23      生存カウンタ 1〜30000               最後に受け取った生存カウンタ
          （送るたびに変える。0は無効）

サーボの位置は、ESP32 が返事をつなぎ合わせて何回転でも数えた値。ESP32 かサーボの電源が
切れると数え直しになる（その時は「返事があるサーボ」が一度落ちる）。

ros2can が起動直後に送る全部0は、生存カウンタが0なので「PCが生きている」とは数えない。

Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once
#include <stdint.h>

#define Tx16NUM 24
#define Rx16NUM 24

#define SLOT_SERVO 12
#define MAX_SERVOS 8
#define SLOT_SERVO_STATE 20
#define SLOT_SERVO_MASK 21
#define SLOT_FLAGS 22
#define SLOT_HEARTBEAT 23

#define FLAG_CMD_MOVE 0x01

#define FLAG_FB_LINK_ALIVE 0x01
#define FLAG_FB_MOVING_ALLOWED 0x02
#define FLAG_FB_LATCHED 0x04

extern volatile int16_t Tx_16Data[Tx16NUM];
extern volatile int16_t Rx_16Data[Rx16NUM];
