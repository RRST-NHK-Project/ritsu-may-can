// STS サーボのふり。まねしている決まり（docs.waveshare.com のメモリ表と、go-st3215 にある実機での報告）:
//   ・位置の返事は、多回転でも 0〜4095 で折り返す。目標は中の回転数（count）で数える
//   ・電源が入った時、count は返事の値から始まる
//   ・目標を書くと、TORQUE が0でも力が入る
//   ・TORQUE に128を書くと、今の位置が2048になり、count も2048から数え直す
// 重さ・摩擦・発熱・線の雑音は再現しない。
#include "fake_sts.hpp"
#include "Arduino.h"
#include "config.hpp"
#include "sts_bus.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <deque>
#include <vector>

HostSerial1 Serial1;

namespace {

struct Cfg { uint8_t id; bool multi; int16_t min, max; uint16_t speed, torque; };
const Cfg kCfg[] = STS_SERVOS;

struct Servo {
    uint8_t mem[80] = {0};
    bool power = true, blocked = false;
    double shaft = 0;   // 実際の軸の角度 [step]。電源が切れても残る
    double base = 0;    // shaft - count
    uint32_t last_ms = 0;

    int get(int a) const { return stsDecode(mem[a], mem[a + 1]); }
    void put(int a, int v) { stsEncode(v, mem + a); }
    bool multi() const { return get(9) == 0 && get(11) == 0; }
    int reading() const { return (int)std::lround(std::fmod(std::fmod(shaft - get(31), 4096) + 4096, 4096)) % 4096; }
    void boot() {
        std::fill(mem + 40, mem + 80, 0);
        mem[55] = 1;
        put(48, 1000);
        mem[62] = 60;
        mem[63] = 30;
        base = shaft - reading();
    }
    void step() {
        const uint32_t now = millis();
        const double dt = (now - last_ms) / 1000.0;
        last_ms = now;
        if (!power) return;
        if (mem[40] == 1 && !blocked) {
            const double goal = multi() ? get(42) : std::clamp(get(42), get(9), get(11));
            const double v = (get(46) ? get(46) : 3400) * dt;
            const double at = multi() ? shaft - base : reading(); // 1回転のサーボは 0/4095 の境をまたげない
            shaft += std::clamp(goal - at, -v, v);
        }
        put(56, reading());
    }
    void write(int addr, const uint8_t *d, int n) {
        if (addr == 40 && n == 1 && d[0] == 128) {
            put(31, get(31) + reading() - 2048);
            base = shaft - 2048;
            return;
        }
        memcpy(mem + addr, d, n);
        if (addr <= 42 && addr + n > 42) mem[40] = 1;
    }
};

std::recursive_mutex g_mtx;
std::vector<Servo> g_servos;
std::deque<uint8_t> g_out;
bool g_echo = false;
int g_drop_sync = 0;

void init() {
    if (!g_servos.empty()) return;
    int i = 0;
    for (const Cfg &c : kCfg) {
        Servo s;
        s.mem[5] = c.id;
        s.mem[8] = 1;
        s.put(9, 0);
        s.put(11, c.multi ? 0 : 4095);
        s.shaft = 1800 + 100 * i++; // 起動時の角度はばらばら
        s.last_ms = millis();
        s.boot();
        g_servos.push_back(s);
    }
}
Servo &at(int n) { init(); return g_servos.at(n - 1); }

void reply(const Servo &s, const uint8_t *d, int n) {
    std::vector<uint8_t> p = {0xFF, 0xFF, s.mem[5], (uint8_t)(n + 2), s.mem[65]};
    p.insert(p.end(), d, d + n);
    uint8_t sum = 0;
    for (size_t i = 2; i < p.size(); i++) sum += p[i];
    p.push_back(~sum);
    g_out.insert(g_out.end(), p.begin(), p.end());
}

} // namespace

#define LOCKED(body) { std::lock_guard<std::recursive_mutex> l(g_mtx); init(); body }
void fakeStsPower(int n, bool on) LOCKED(Servo &s = at(n); s.step(); if (on && !s.power) s.boot(); s.power = on;)
void fakeStsBlock(int n, bool b) LOCKED(at(n).step(); at(n).blocked = b;)
void fakeStsPush(int n, int steps) LOCKED(at(n).step(); if (at(n).mem[40] != 1) at(n).shaft += steps;)
void fakeStsStatus(int n, int bits) LOCKED(at(n).mem[65] = bits;)
void fakeStsSingleTurn(int n, bool on) LOCKED(at(n).put(11, on ? 4095 : 0);)
void fakeStsEcho(bool on) LOCKED(g_echo = on;)
void fakeStsDropSync(int count) LOCKED(g_drop_sync = count;)
void fakeStsTurns() LOCKED(for (Servo &s : g_servos) { s.step(); fprintf(stderr, "%d ", (int)std::lround(s.shaft)); } fprintf(stderr, "\n");)

int HostSerial1::available() LOCKED(return (int)g_out.size();)
int HostSerial1::read() LOCKED(if (g_out.empty()) return -1; const int b = g_out.front(); g_out.pop_front(); return b;)

size_t HostSerial1::write(const uint8_t *b, size_t len) {
    std::lock_guard<std::recursive_mutex> l(g_mtx);
    init();
    if (g_echo) g_out.insert(g_out.end(), b, b + len);
    uint8_t sum = 0;
    for (size_t i = 2; i + 1 < len; i++) sum += b[i];
    if (len < 6 || (uint8_t)~sum != b[len - 1]) return len;
    const uint8_t id = b[2], inst = b[4];
    const uint8_t *p = b + 5;
    const int n = (int)len - 6;
    if (inst == 0x83 && g_drop_sync > 0) { g_drop_sync--; return len; }
    for (Servo &s : g_servos) {
        if (!s.power) continue;
        if (inst == 0x83) {
            for (int i = 2; i + p[1] < n; i += p[1] + 1) {
                if (p[i] == s.mem[5]) { s.step(); s.write(p[0], p + i + 1, p[1]); }
            }
        } else if (id == s.mem[5]) {
            s.step();
            if (inst == 0x01) reply(s, nullptr, 0);
            if (inst == 0x02 && p[0] + p[1] <= (int)sizeof(s.mem)) reply(s, s.mem + p[0], p[1]);
            if (inst == 0x03) { s.write(p[0], p + 1, n - 1); reply(s, nullptr, 0); }
        }
    }
    return len;
}
