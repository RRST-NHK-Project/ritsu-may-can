/*====================================================================
<local_io.hpp>  基板のピンで直接動かす物（PWMサーボ2・DCモータ2・スイッチ1）
Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once

// DCモータの線を0にし、スイッチの入力を用意する。setup() の最初に呼ぶこと
// （呼ぶまで MD の PWM 線は浮いているため）。
void localIoInit();

void localIoTask(void *);
