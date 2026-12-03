/*====================================================================
<config.hpp>
Ritsu may CAN（創機立動基板 = SOKI 基板 1枚）の設定。
実機に合わせて変える値はこのファイルに集めてある。【仮】は実機で確かめるまでの値。

PC側 ritsumaycan_control/config/robot.yaml と対になる値がある（DEVICE_ID・モータの台数・
速度の上限・サーボの個数と多回転）。片方だけ変えると test/test_firmware_match.py が落ちる。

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
// 【仮】速度の上限 10rad/s（r で約150mm/s、θ で約190度/s）は、機構に付けて回したことが無いための低い値。
//       モータの実力は DM2325 が 45.6、DM3519 が 40（damiao_ctrl 開発ガイド 4.1）。
#define DAMIAO_MOTORS {                                      \
    {0x01, 0x021, 10.0f}, /* モータ1: DM2325 腕の伸縮r */    \
    {0x02, 0x022, 10.0f}, /* モータ2: DM3519 根本の回転θ */  \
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

// ================= 手先のシリアルサーボ（Feetech STS3215 / STS3032） =================
// 1行=1個。上から サーボ1、サーボ2 …（PC側 robot.yaml の servo: の番号。最大8個）。
//   ID:        サーボに書き込んである番号。sts_tool の scan で調べる
//   多回転:    true なら1回転より多く回る（Z と押し込み）。サーボ側の角度の下限・上限を両方0にしておくこと
//              （sts_tool の multi-turn --on）。設定が合わないサーボには力を入れない
//   最小・最大: 動かしてよい範囲[step]（4096 = 1回転）。多回転のサーボでは使わない（範囲は PC が原点から見る）
//   速さ:      上限[step/s]。PC がどんな目標を送っても、これより速くは動かさない
//   力:        上限[0.1%]。挟んだ時の強さと、押し続けた時の発熱を決める
// 【仮】ID は並び順、範囲・速さ・力は実機で未確認。役割は CAD（2026-12-03 書き出し）から読んだもの。
//                  ID  多回転 最小  最大  速さ  力
#define STS_SERVOS {                                                              \
    {1, false,    0, 4095, 1000, 500}, /* サーボ1: 手首の回転       STS3215 */     \
    {2, true,     0,    0, 3000, 800}, /* サーボ2: 手先の上下 Z     STS3215 */     \
    {3, true,     0,    0, 3000, 500}, /* サーボ3: ワークの押し込み STS3215 */     \
    {4, false,    0, 4095, 1000, 400}, /* サーボ4: 右ハンドの旋回   STS3215 */     \
    {5, false,    0, 4095, 1000, 400}, /* サーボ5: 左ハンドの旋回   STS3215 */     \
    {6, false,    0, 4095, 1000, 400}, /* サーボ6: 中央ハンドの起こし STS3032 */   \
    {7, false,    0, 4095, 1000, 400}, /* サーボ7: 右ハンドの起こし   STS3032 */   \
    {8, false,    0, 4095, 1000, 400}, /* サーボ8: 左ハンドの起こし   STS3032 */   \
}

#define STS_BAUD 1000000 // サーボの工場出荷値

// ================= LED =================
#define ENABLE_LED 1
