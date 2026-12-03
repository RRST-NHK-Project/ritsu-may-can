/*====================================================================
<frame_data.hpp>
PCとやり取りする24個の int16 の割り当て。
PC側 ritsumaycan_control/ritsumaycan_control/slots.py と必ず一致させること
（test/test_firmware_sim.py が、このファームと slots.py をつないで確かめる）。

  番号    PC → ESP32                          ESP32 → PC
  0- 5    モータ1（Damiao。意味は damiao.cpp 先頭の表）
  6-11    モータ2
  12-17   モータ3用の空き
  18      サーボの角度 [0.1度]                今出している角度 [0.1度]（出す前は -1）
  19      DC1 の出力 [0.1%] ±1000             今出している出力 [0.1%]
  20      DC2 の出力 [0.1%] ±1000             今出している出力 [0.1%]
  21      （空き）                            スイッチ bit0=SW2 bit1=SW3
  22      bit0=サーボ・DCを動かしてよい       bit0=PCの指令が生きている
                                              bit1=サーボ・DCが有効 bit2=止めたまま（ラッチ）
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

#define SLOT_SERVO 18
#define SLOT_DC1 19
#define SLOT_DC2 20
#define SLOT_SWITCH 21
#define SLOT_FLAGS 22
#define SLOT_HEARTBEAT 23

#define FLAG_CMD_IO_ENABLE 0x01

#define FLAG_FB_LINK_ALIVE 0x01
#define FLAG_FB_IO_ENABLED 0x02
#define FLAG_FB_IO_LATCHED 0x04

extern volatile int16_t Tx_16Data[Tx16NUM];
extern volatile int16_t Rx_16Data[Rx16NUM];
