/*====================================================================
<sts_task.hpp>  手先のシリアルサーボを動かすタスク
Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once

// 止めた理由（スロット22の上位。PC側 slots.py の SERVO_FAULTS と一致させること）
enum StsFault : unsigned char {
    STS_OK = 0,
    STS_LOST,       // 返事が途絶えた
    STS_RESTARTED,  // 動かしている間に、サーボの電源が切れて入り直した
    STS_SETTINGS,   // 動作モードか、角度の下限・上限の設定が表と合わない
    STS_CALIBRATE,  // 回転数の数え直しに失敗した
    STS_VOLTAGE,    // ここから下はサーボ自身の故障（STATUS）
    STS_ENCODER,
    STS_HEAT,
    STS_CURRENT,
    STS_OVERLOAD,
};

void stsInit();
void stsTask(void *);
