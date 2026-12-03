// Damiao の ESC とモータのふり。damiao.cpp 先頭の「DamiaoのCAN通信」に書かれた決まりをまねる。
// 重さ・摩擦・発熱・配線の不良は再現しない。
#include "fake_esc.hpp"
#include "Arduino.h"
#include "config.hpp"
#include "driver/twai.h"
#include <algorithm>
#include <cstring>
#include <deque>
#include <map>
#include <vector>

namespace {

struct Ids { uint16_t esc_id, mst_id; float max_vel; };
const Ids kIds[] = DAMIAO_MOTORS;
constexpr float ACCEL = 100.0f;        // [rad/s^2] 有効中の加減速
constexpr float COAST = 20.0f;         // [rad/s^2] 脱力中に摩擦で止まる速さ
constexpr float RUNAWAY_VEL = -30.0f;  // 暴走のまね: 指令を無視して逆向きに回る速さ

struct Esc {
    Ids ids{};
    bool power = true;
    bool runaway = false;
    uint8_t state = 0; // 0=脱力 1=有効 13=通信喪失
    uint32_t mode = 0, timeout = 0;
    float pos = 0, vel = 0, target = 0, vel_limit = 0;
    uint32_t last_cmd_ms = 0, last_step_ms = 0;

    void step(uint32_t now) {
        const float dt = (now - last_step_ms) / 1000.0f;
        last_step_ms = now;
        if (state == 1 && timeout > 0 && now - last_cmd_ms > timeout / 20) { // 1 = 50us
            state = 13;
        }
        float want = 0, acc = COAST;
        if (state == 1) {
            acc = ACCEL;
            want = runaway ? RUNAWAY_VEL
                 : mode == 3 ? target
                             : std::clamp(20.0f * (target - pos), -vel_limit, vel_limit);
        }
        vel += std::clamp(want - vel, -acc * dt, acc * dt);
        pos += vel * dt;
    }
    void powerOff() { power = false; state = 0; mode = timeout = 0; pos = vel = target = 0; }
};

std::mutex g_mtx;
std::vector<Esc> g_escs;
std::deque<twai_message_t> g_rx;

uint32_t toUint(float x, float range, int bits) {
    const float n = (std::clamp(x, -range, range) + range) / (2 * range);
    return (uint32_t)(n * ((1u << bits) - 1));
}

void replyState(const Esc &e) {
    const float p = std::remainder(e.pos, 2 * DAMIAO_P_MAX);
    const uint32_t q = toUint(p, DAMIAO_P_MAX, 16), dq = toUint(e.vel, DAMIAO_V_MAX, 12), t = toUint(0, DAMIAO_T_MAX, 12);
    twai_message_t m{};
    m.identifier = e.ids.mst_id;
    m.data_length_code = 8;
    const uint8_t d[8] = {(uint8_t)(e.state << 4 | e.ids.esc_id), (uint8_t)(q >> 8), (uint8_t)q, (uint8_t)(dq >> 4),
                          (uint8_t)((dq & 0xF) << 4 | t >> 8), (uint8_t)t, 30, 30};
    memcpy(m.data, d, 8);
    g_rx.push_back(m);
}

void handle(Esc &e, const twai_message_t &m, uint32_t now) {
    const uint8_t *d = m.data;
    if (m.identifier == 0x7FF) {
        if (d[0] != e.ids.esc_id) return;
        uint32_t v = 0;
        if (d[2] == 0x55) {
            memcpy(&v, d + 4, 4);
            if (d[3] == 10) e.mode = v;
            if (d[3] == 9) e.timeout = v;
        } else if (d[2] == 0x33 && d[3] == 80) {
            memcpy(&v, &e.pos, 4);
        }
        twai_message_t r = m;
        r.identifier = e.ids.mst_id;
        memcpy(r.data + 4, &v, 4);
        g_rx.push_back(r);
    } else if (m.identifier == e.ids.esc_id) {
        if (d[7] == 0xFC && e.state == 0) { e.state = 1; e.target = 0; }
        if (d[7] == 0xFD && e.state == 1) e.state = 0;
        if (d[7] == 0xFB) e.state = 0;
        e.last_cmd_ms = now;
        replyState(e);
    } else if (m.identifier == 0x200u + e.ids.esc_id || m.identifier == 0x100u + e.ids.esc_id) {
        const bool vel_cmd = m.identifier >= 0x200u;
        if (e.mode == (vel_cmd ? 3u : 2u)) { // 制御モードのレジスタと合わない指令は無視される
            memcpy(&e.target, d, 4);
            if (!vel_cmd) memcpy(&e.vel_limit, d + 4, 4);
            e.last_cmd_ms = now;
        }
        replyState(e);
    }
}

void init() {
    if (!g_escs.empty()) return;
    for (const Ids &i : kIds) { Esc e; e.ids = i; e.last_step_ms = millis(); g_escs.push_back(e); }
}

} // namespace

void fakeEscPower(int motor, bool on) {
    std::lock_guard<std::mutex> l(g_mtx);
    init();
    if (on) g_escs.at(motor - 1).power = true; else g_escs.at(motor - 1).powerOff();
}
void fakeEscRunaway(int motor, bool on) {
    std::lock_guard<std::mutex> l(g_mtx);
    init();
    g_escs.at(motor - 1).runaway = on;
}

esp_err_t twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *) {
    std::lock_guard<std::mutex> l(g_mtx);
    init();
    return ESP_OK;
}
esp_err_t twai_driver_uninstall() { return ESP_OK; }
esp_err_t twai_start() { return ESP_OK; }
esp_err_t twai_stop() { return ESP_OK; }
esp_err_t twai_initiate_recovery() { return ESP_OK; }
esp_err_t twai_get_status_info(twai_status_info_t *s) { *s = {TWAI_STATE_RUNNING, 0}; return ESP_OK; }

esp_err_t twai_transmit(const twai_message_t *m, uint32_t) {
    std::lock_guard<std::mutex> l(g_mtx);
    const uint32_t now = millis();
    bool ack = false;
    for (Esc &e : g_escs) {
        if (!e.power) continue;
        ack = true;
        e.step(now);
        handle(e, *m, now);
    }
    return ack ? ESP_OK : ESP_FAIL; // 電源の入ったESCが1台も無ければACKが返らない
}
esp_err_t twai_receive(twai_message_t *m, uint32_t) {
    std::lock_guard<std::mutex> l(g_mtx);
    if (g_rx.empty()) return ESP_FAIL;
    *m = g_rx.front();
    g_rx.pop_front();
    return ESP_OK;
}
