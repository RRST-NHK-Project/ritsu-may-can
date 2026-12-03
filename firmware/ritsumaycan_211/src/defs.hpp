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

// ENC1 コネクタ（5V・GND・A・B）= シリアルサーボの基板（TTL の1本線に変える基板）の UART
// 基板によって「TX と RX を交差してつなぐ」物と「同じ名前どうしをつなぐ」物がある。
// 返事が来ない時は、線か、この2つの番号を入れ替える
#define STS_TX 3 // ENC1_A
#define STS_RX 4 // ENC1_B
