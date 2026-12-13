/*====================================================================
<config.hpp>
Ritsu may CAN（創機立動基板 = SOKI 基板 2枚）の設定。
実機に合わせて変える値はこのファイルに集めてある。【仮】は実機で確かめるまでの値。

PC側 ritsumaycan_control/config/robot.yaml と対になる値がある（DEVICE_ID・モータの台数・
速度の上限・サーボの範囲）。片方だけ変えると test/test_firmware_match.py が落ちる。

ros2can の firmware/xiao-esp32-s3_can2io を元にしている。
Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once
#include <Arduino.h>

// 基板は2枚。同じソースを、platformio.ini の env で役目を変えて書き込む（2026-12-12 に2枚に分けた）。
//   env:base  DAMIAO の基板。CAN で DAMIAO を動かす。ピンの物（DC・サーボ）も動くが、何もつながない
//   env:hand  手先の基板。DC・サーボ・スイッチだけ。CAN は使わない（ドライバも入れない）
//   env:one   手先の基板（ID 212 のまま）に CAN も入れ、1枚で全部動かす（2026-12-13、DAMIAO の基板が USB に出てこなくなったため）
// PCとのフレームに入れる番号。トピック名 serial_tx_211 / serial_rx_211 の 211。
// 独ステ(201)などと違う番号にしてある。スロット12以降の意味が違うため、同じ番号にしないこと。
#define BASE_DEVICE_ID 211
#define HAND_DEVICE_ID 212
#if defined(RITSUMAYCAN_HAND)
#define DEVICE_ID HAND_DEVICE_ID
#define USE_DAMIAO 0
#elif defined(RITSUMAYCAN_ONE)
#define DEVICE_ID HAND_DEVICE_ID
#define USE_DAMIAO 1
#else
#define DEVICE_ID BASE_DEVICE_ID
#define USE_DAMIAO 1
#endif

// ================= Damiao =================
// 1行=1台。上から モータ1、モータ2（PC側 robot.yaml の motor: の番号）。
//   ESC_ID: 1〜15。ESCごとに別の番号（16以上は状態を読み違えるのでビルドで止まる）
//   MST_ID: 返事のCAN ID。ESCごとに別の番号
//   速度の上限[rad/s]: 出力軸。ここより速い指令は丸める
// IDは damiao_ctrl/scripts/dm_usbcan_param.py の scan で調べて合わせる。
// 【仮】ID は NHK の決まり（モータn = ESC_ID n, MST_ID 0x20+n）に合わせた値で、実機は未確認。
// 速度の上限は、PC 側の不具合で速い指令が出ても止められるよう、robot.yaml の max_vel の少し上にする。
//   r:  13 rad/s（約195 mm/s。max_vel 180 mm/s の約1.08倍）
//   θ:  3 rad/s（約57度/s。max_vel 45度/s の約1.3倍。2026-12-13 に 10 から下げた）
//   θ を速くする時は、robot.yaml の max_vel と fw_max_vel も上げ、controller.py の位置の折り返し
//   （ギヤ手前の角度は出力軸の約19倍で回る。返事 50Hz の1周期で 12.5 rad を超えると読み違える）も見直すこと。
//   モータの実力は DM2325 が 45.6、DM3519 が 40（damiao_ctrl 開発ガイド 4.1）。
#define DAMIAO_MOTORS {                                      \
    {0x01, 0x021, 13.0f}, /* モータ1: DM2325 腕の伸縮r。13 rad/s で約195 mm/s */ \
    {0x02, 0x022, 3.0f},  /* モータ2: DM3519 根本の回転θ。3 rad/s で約57度/s */ \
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

// ================= 手先: DCモータ（腕の開閉） =================
// ENC1 コネクタ = DC1、ENC2 コネクタ = DC2（A=PWM、B=DIR）。
// モータ: タミヤ 6速ギヤボックスHE（260モーター）をギヤ比 196.7:1 で組み、出力の30歯の歯車で腕の16歯の歯車を回す
// （腕まで約105:1。2026-12-11 の写真から数えた）。位置を測る物は付いていないので、時間で動かす。
// 出す電圧は PC から [mV] で受け取り、MD の電源の電圧で割ってデューティにする。
// MD: Cytron MDD20A（電源 6〜30V。PWM が Low の時はブレーキ）。
// MD の電源: 緊急停止の後ろの 24V に、DCDC を通さず直接つなぐ（2026-12-13 に決めた）。
// DCDC は手先用の基板の XT30（サーボの電源）だけに使う。MD と分けたのは、物をつかんで腕とサーボが
// 同時に力を出した時に、DCDC の上限 5A に届いて電圧が落ちるのを避けるため。
// 腕のモータ（定格3V）には、PWM で平均の電圧を下げてかけている。ファームの誤りでデューティが100% になると
// 24V がかかるので、その時は緊急停止で止める。
// MD の電源の電圧を変えたら、ここも直すこと。ここが実際より低いと、腕には指令より高い電圧がかかる
// （例: ここが 6.5V のまま 24V を入れると、2V の指令で約 7.4V かかる）。
#define MD_SUPPLY_MV 24000     // MD に入れている電源の電圧 [mV]。DC_MAX_MV より低くするとビルドが止まる
#define DC_MAX_MV 3000         // 出してよい電圧の上限 [mV]。260モーターの定格3V（ギヤボックスの箱の性能表も3V）に合わせた。
                               // 止まった時の電流は電圧に比例するので、ここで電流も抑える（2026-12-13 に 4.5V から下げた）
#define DC_SLEW_MV_PER_MS 30.0f // 電圧の変わり方の上限。0→3V に100ms。急な反転で電流が跳ねるのを防ぐ
#define MD_PWM_FREQ 20000
#define MD_PWM_RESOLUTION 8
#define MD_PWM_MAX ((1 << MD_PWM_RESOLUTION) - 1)

// ================= 手先: PWMサーボ =================
// 1行=1個。上から サーボ1（MULTI1 コネクタ）、サーボ2（MULTI2 コネクタ）。手先用の基板（env:hand）につなぐ。PC側 robot.yaml の servo: の番号。
//   パルス幅[us] の最小・最大と、その間で回る角度[度]: サーボの型番に合わせる【仮】
//   動かしてよい範囲[度]: 機構に当たらない範囲まで狭める【仮】
//   速さ[度/秒]: PC がどんな角度を送っても、これより速くは動かさない
//            最小us 最大us 回る角度 範囲の最小 範囲の最大 速さ
#define PWM_SERVOS {                                                                  \
    {500, 2500, 270.0f, 0.0f, 270.0f, 180.0f}, /* サーボ1: 手先の向き（25kg のサーボ） */ \
    {500, 2500, 270.0f, 0.0f, 270.0f, 180.0f}, /* サーボ2: 手先の上下Z */              \
}
#define SERVO_PWM_FREQ 50
#define SERVO_PWM_RESOLUTION 14
#define SERVO_PWM_MAX_DUTY ((1 << SERVO_PWM_RESOLUTION) - 1)

// ================= LED =================
#define ENABLE_LED 1
