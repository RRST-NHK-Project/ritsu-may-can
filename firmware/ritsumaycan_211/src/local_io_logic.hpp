/*====================================================================
<local_io_logic.hpp>
手先のサーボと DC モータの出力を決める計算だけを集めたもの（ピンは触らない）。

止める決まりは Damiao（damiao.cpp）と同じ。
  ・PCの指令が途絶えたら DC を 0 にして「止めたまま（ラッチ）」にする
  ・通信が戻っても動かない。PCが一度「動かさない」(flags bit0 = 0) を送ると解除
  ・サーボは止めた時の角度を保つ（脱力すると、つかんでいる物が落ちるため）
  ・サーボへの信号は、PC が一度「出してよい」と言うまで出さない（起動時に0度へ跳ねないように）。
    途中で「出さない」と言われても、出していた信号は止めない（止めると力が抜ける）

Copyright (c) 2026 RRST NHK Project
SPDX-License-Identifier: MIT
====================================================================*/

#pragma once

#include "config.hpp"
#include <algorithm>
#include <cmath>

struct PwmServoConfig {
    int min_us, max_us;
    float full_deg, min_deg, max_deg, speed_dps;
};
// クラスの外に置く（ESP32 のコンパイラは C++11 で、クラスの中の定数の配列には別に定義が要るため）
static constexpr PwmServoConfig kPwmServos[] = PWM_SERVOS;

class LocalIoLogic {
public:
    static constexpr int SERVOS = sizeof(kPwmServos) / sizeof(kPwmServos[0]);
    static constexpr int DCS = 2;

    struct Command {
        bool link_alive;      // PCの指令が生きているか
        bool move;            // PCが動かしてよいと言っているか
        bool servo_on[SERVOS];
        float servo_deg[SERVOS];
        float dc_mv[DCS];     // ±mV
    };

    void update(const Command &c, float dt_ms) {
        if (!c.link_alive) {
            latched_ = true;
        } else if (!c.move) {
            latched_ = false;
        }
        moving_ = c.link_alive && c.move && !latched_;

        for (int i = 0; i < DCS; i++) {
            if (!moving_) {
                mv_[i] = 0.0f; // 止める時は待たずに0
                continue;
            }
            const float want = clamp(c.dc_mv[i], -(float)DC_MAX_MV, (float)DC_MAX_MV);
            const float step = DC_SLEW_MV_PER_MS * dt_ms;
            mv_[i] += clamp(want - mv_[i], -step, step);
        }

        for (int i = 0; i < SERVOS; i++) {
            const PwmServoConfig &k = kPwmServos[i];
            if (!moving_ || !c.servo_on[i]) {
                continue; // 角度を保つ
            }
            const float want = clamp(c.servo_deg[i], k.min_deg, k.max_deg);
            if (!active_[i]) {
                active_[i] = true; // 初回は今の角度が分からないので、指令の角度へそのまま動く
                deg_[i] = want;
            } else {
                const float step = k.speed_dps * dt_ms / 1000.0f;
                deg_[i] += clamp(want - deg_[i], -step, step);
            }
        }
    }

    bool moving() const { return moving_; }
    bool latched() const { return latched_; }
    int mv(int i) const { return (int)std::lround(mv_[i]); }
    // MD のデューティ（符号つき、±MD_PWM_MAX）
    int duty(int i) const { return (int)std::lround(mv_[i] * MD_PWM_MAX / MD_SUPPLY_MV); }
    bool servoActive(int i) const { return active_[i]; } // false の間はサーボへ信号を出さない
    float servoDeg(int i) const { return deg_[i]; }
    // サーボへ出すパルス幅 [us]
    float servoUs(int i) const {
        const PwmServoConfig &k = kPwmServos[i];
        return k.min_us + (k.max_us - k.min_us) * deg_[i] / k.full_deg;
    }

private:
    static float clamp(float v, float lo, float hi) { return std::min(std::max(v, lo), hi); }

    bool latched_ = true; // 起動直後はPCが0を送るまで動かさない
    bool moving_ = false;
    float mv_[DCS] = {0.0f, 0.0f};
    bool active_[SERVOS] = {};
    float deg_[SERVOS] = {};
};

static_assert(LocalIoLogic::SERVOS >= 1 && LocalIoLogic::SERVOS <= 2, "PWM_SERVOS は1〜2行（SERVO1・SERVO2 コネクタ）");
static_assert(DC_MAX_MV <= MD_SUPPLY_MV, "DC_MAX_MV は MD の電源の電圧より低くする");
