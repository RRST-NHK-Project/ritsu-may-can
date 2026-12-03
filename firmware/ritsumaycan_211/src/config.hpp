/*====================================================================
<config.hpp>
Ritsu may CAN（創機立動基板 = SOKI 基板 1枚）の設定。
実機に合わせて変える値はこのファイルに集めてある。【仮】は実機で確かめるまでの値。

PC側 ritsumaycan_control/config/robot.yaml と対になる値がある（DEVICE_ID・モータの台数・
速度の上限・サーボの範囲）。片方だけ変えると test/test_firmware_match.py が落ちる。

ros2can の firmware/xiao-esp32-s3_can2io を元にしている。
Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once
#include <Arduino.h>

// PCとのフレームに入れる番号。トピック名 serial_tx_211 / serial_rx_211 の 211。
// 独ステ(201)などと違う番号にしてある。スロット12以降の意味が違うため、同じ番号にしないこと。
#define DEVICE_ID 211

// ================= Damiao =================
// 1行=1台。上から モータ1、モータ2（PC側 robot.yaml の motor: の番号）。
//   ESC_ID: 1〜15。ESCごとに別の番号（16以上は状態を読み違えるのでビルドで止まる）
//   MST_ID: 返事のCAN ID。ESCごとに別の番号
//   速度の上限[rad/s]: 出力軸。ここより速い指令は丸める
// IDは damiao_ctrl/scripts/dm_usbcan_param.py の scan で調べて合わせる。
// 【仮】ID は NHK の決まり（モータn = ESC_ID n, MST_ID 0x20+n）に合わせた値で、実機は未確認。
// 【仮】速度の上限 10rad/s（出力軸 約95rpm）は、機構に付けて回したことが無いための低い値。
//       モータの実力は DM2325 が 45.6、DM3519 が 40（damiao_ctrl 開発ガイド 4.1）。
#define DAMIAO_MOTORS {                              \
    {0x01, 0x021, 10.0f}, /* モータ1: DM2325 */       \
    {0x02, 0x022, 10.0f}, /* モータ2: DM3519 */       \
}

// PCからの指令がこの時間途絶えたら全部止める[ms]。途絶の判定は serial_task.cpp の
// serialCommandAlive()（PCの生存カウンタが進まなくなったら途絶）。
#define CMD_TIMEOUT_MS 300

// モータ自身の通信タイムアウト[ms]。ESP32が固まった・CAN線が抜けた時に、モータが自分で止まる。
#define DAMIAO_MOTOR_TIMEOUT_MS 100

// DAMIAO_MOTORS の3列目を省いた時の速度の上限[rad/s]
#define DAMIAO_MAX_VEL_RADPS 10.0f

// 返事の数値の範囲。ESCのレジスタ 21/22/23 と同じ値にする（dm_usbcan_param.py read で読める）。
#define DAMIAO_P_MAX 12.5f
#define DAMIAO_V_MAX 200.0f
#define DAMIAO_T_MAX 10.0f

// ================= DCモータ（ENC1/ENC2 のコネクタを PWM/DIR 出力に使う） =================
#define MD_PWM_FREQ 20000
#define MD_PWM_RESOLUTION 8
#define MD_PWM_MAX ((1 << MD_PWM_RESOLUTION) - 1)
// 【仮】出力の上限[0.1%]。これより大きい指令は丸める
#define MD_MAX_DUTY 600
// 出力の変わり方の上限[0.1%/ms]。5 なら 0→100% に 200ms。急な反転で電流が跳ねるのを防ぐ
#define MD_SLEW_PER_MS 5.0f

// ================= サーボ（SERVO1 のコネクタ） =================
#define SERVO_PWM_FREQ 50
#define SERVO_PWM_RESOLUTION 14
#define SERVO_PWM_MAX_DUTY ((1 << SERVO_PWM_RESOLUTION) - 1)
// 【仮】パルス幅と角度の対応。サーボの型番が分かったら合わせる
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500
#define SERVO_FULL_DEG 270.0f
// 【仮】動かしてよい範囲[度]。機構に当たらない範囲まで狭める
#define SERVO_MIN_DEG 0.0f
#define SERVO_MAX_DEG 270.0f
// 動く速さの上限[度/秒]
#define SERVO_SPEED_DPS 180.0f

// ================= LED =================
#define ENABLE_LED 1
