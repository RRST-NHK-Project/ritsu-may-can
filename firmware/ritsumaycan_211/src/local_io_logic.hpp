/*====================================================================
<local_io_logic.hpp>
サーボとDCモータの出力を決める計算だけを集めたもの（ピンは触らない）。

止める決まりは Damiao（damiao.cpp）と同じ。
  ・PCの指令が途絶えたら DC を 0 にして「止めたまま（ラッチ）」にする
  ・通信が戻っても動かない。PCが一度「動かさない」(flags bit0 = 0) を送ると解除
  ・サーボは止めた時の角度を保つ（脱力すると、つかんでいる物が落ちるため）

Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once

#include "config.hpp"
#include <algorithm>
#include <cmath>

class LocalIoLogic {
public:
    struct Command {
        bool link_alive;   // PCの指令が生きているか
        bool enable;       // PCが動かしてよいと言っているか
        float servo_deg;
        float duty[2];     // [0.1%] ±1000
    };

    void update(const Command &c, float dt_ms) {
        if (!c.link_alive) {
            latched_ = true;
        } else if (!c.enable) {
            latched_ = false;
        }
        enabled_ = c.link_alive && c.enable && !latched_;

        for (int i = 0; i < 2; i++) {
            if (!enabled_) {
                duty_[i] = 0.0f; // 止める時は待たずに0
                continue;
            }
            const float want = clamp(c.duty[i], -(float)MD_MAX_DUTY, (float)MD_MAX_DUTY);
            const float step = MD_SLEW_PER_MS * dt_ms;
            duty_[i] += clamp(want - duty_[i], -step, step);
        }

        if (enabled_) {
            const float want = clamp(c.servo_deg, SERVO_MIN_DEG, SERVO_MAX_DEG);
            if (!servo_active_) {
                servo_active_ = true; // 初回は今の角度が分からないので、指令の角度へそのまま動く
                servo_deg_ = want;
            } else {
                const float step = SERVO_SPEED_DPS * dt_ms / 1000.0f;
                servo_deg_ += clamp(want - servo_deg_, -step, step);
            }
        }
    }

    bool enabled() const { return enabled_; }
    bool latched() const { return latched_; }
    int duty(int i) const { return (int)std::lround(duty_[i]); } // [0.1%]
    bool servoActive() const { return servo_active_; } // falseの間はサーボへPWMを出さない
    float servoDeg() const { return servo_deg_; }

private:
    static float clamp(float v, float lo, float hi) { return std::min(std::max(v, lo), hi); }

    bool latched_ = true; // 起動直後はPCが0を送るまで動かさない
    bool enabled_ = false;
    float duty_[2] = {0.0f, 0.0f};
    bool servo_active_ = false;
    float servo_deg_ = 0.0f;
};
