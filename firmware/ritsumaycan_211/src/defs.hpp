/*====================================================================
<defs.hpp>  創機立動基板（XIAO ESP32-S3-SMD）のピン
回路図: kicad-ws/XIAO/XIAO ESP32-S3-SMD

Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once

#define LED 21

#define CAN_TX 1
#define CAN_RX 2

// ENC1 コネクタ = DC1 の MD、ENC2 コネクタ = DC2 の MD
#define MD1P 3 // ENC1_A: PWM
#define MD1D 4 // ENC1_B: DIR
#define MD2P 5 // ENC2_A: PWM
#define MD2D 6 // ENC2_B: DIR

// 基板の印字 MULTI1 = サーボ1、MULTI2 = サーボ2、MULTI3 = スイッチ（GNDに落ちるとON）。ピンは E（＋）・S・G（−）
#define SERVO1 7
#define SERVO2 8
#define SW3 9
