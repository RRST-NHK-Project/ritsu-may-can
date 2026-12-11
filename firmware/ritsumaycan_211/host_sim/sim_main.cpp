// ファーム（../src）を PC で動かす入口。stdin/stdout が USB シリアルの代わりになる。
//   ./ritsumaycan_sim [--control-fd N]
// control-fd に1行ずつ書くと、壊れ方をまねできる:
//   esc_off 2 / esc_on 2     モータ2のESCの電源を切る / 入れる
//   runaway 2 / recover 2    モータ2が指令を無視して逆向きに回る / 元に戻す
//   sw 3 1 / sw 3 0          SW3 を押す / 離す
//   busoff 0                 CAN を Bus-Off にする（ファームが戻して開始し直すまで何も送れない）
//   io 0                     ピンの出力を stderr に1行で出す（MD1・MD2 の向きとデューティ、サーボ1・2 のパルス幅[us]、
//                            つながっていない線は -1）
#include "Arduino.h"
#include "defs.hpp"
#include "fake_esc.hpp"
#include <atomic>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <thread>
#include <unistd.h>

std::recursive_mutex g_critical;
HostSerial Serial;

namespace {
const auto g_t0 = std::chrono::steady_clock::now();
std::atomic<int> g_pin[64];
std::atomic<int> g_ledc[8];       // チャンネルごとのデューティ
std::atomic<int> g_ledc_bits[8];
std::atomic<int> g_ledc_freq[8];
std::atomic<int> g_attached[64];  // ピンにつないだチャンネル（つないでいなければ -1）

void printIo() {
    auto us = [](int pin) {
        const int ch = g_attached[pin];
        return ch < 0 ? -1 : (int)std::lround(g_ledc[ch] * 1e6 / g_ledc_freq[ch] / ((1 << g_ledc_bits[ch]) - 1));
    };
    auto md = [](int pwm, int dir) {
        const int ch = g_attached[pwm];
        return ch < 0 ? -9999 : (g_pin[dir] ? 1 : -1) * g_ledc[ch];
    };
    fprintf(stderr, "%d %d %d %d\n", md(MD1P, MD1D), md(MD2P, MD2D), us(SERVO1), us(SERVO2));
}
uint8_t g_buf[512];
ssize_t g_len = 0, g_idx = 0;

void controlLoop(int fd) {
    FILE *f = fdopen(fd, "r");
    char line[64];
    while (f && fgets(line, sizeof line, f)) {
        char cmd[32];
        int a = 0, b = 0;
        if (sscanf(line, "%31s %d %d", cmd, &a, &b) < 2) continue;
        if (!strcmp(cmd, "esc_off")) fakeEscPower(a, false);
        else if (!strcmp(cmd, "esc_on")) fakeEscPower(a, true);
        else if (!strcmp(cmd, "runaway")) fakeEscRunaway(a, true);
        else if (!strcmp(cmd, "recover")) fakeEscRunaway(a, false);
        else if (!strcmp(cmd, "sw")) g_pin[SW3] = b ? LOW : HIGH; // 押すとGNDに落ちる
        else if (!strcmp(cmd, "busoff")) fakeCanBusOff();
        else if (!strcmp(cmd, "io")) printIo();
        else fprintf(stderr, "unknown: %s", line);
    }
}
} // namespace

uint32_t millis() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - g_t0).count();
}
void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
uint32_t micros() {
    return std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - g_t0).count();
}
void delayMicroseconds(uint32_t us) { std::this_thread::sleep_for(std::chrono::microseconds(us)); }
void pinMode(uint8_t pin, uint8_t mode) { if (mode == INPUT_PULLUP) g_pin[pin] = HIGH; }
void digitalWrite(uint8_t pin, uint8_t v) { g_pin[pin] = v; }
int digitalRead(uint8_t pin) { return g_pin[pin]; }
void ledcSetup(uint8_t ch, double freq, uint8_t bits) { g_ledc_freq[ch] = (int)freq; g_ledc_bits[ch] = bits; }
void ledcAttachPin(uint8_t pin, uint8_t ch) { g_attached[pin] = ch; }
void ledcWrite(uint8_t ch, uint32_t duty) { g_ledc[ch] = (int)duty; }

int HostSerial::available() {
    if (g_idx < g_len) return (int)(g_len - g_idx);
    pollfd p{0, POLLIN, 0};
    if (poll(&p, 1, 0) <= 0) return 0;
    g_len = ::read(0, g_buf, sizeof g_buf);
    g_idx = 0;
    if (g_len <= 0) _exit(0); // 相手がいなくなったら終わる
    return (int)g_len;
}
int HostSerial::read() { return available() ? g_buf[g_idx++] : -1; }
size_t HostSerial::write(const uint8_t *b, size_t n) {
    if (::write(1, b, n) < 0) _exit(0);
    return n;
}

TickType_t xTaskGetTickCount() { return millis(); }
void vTaskDelay(TickType_t t) { delay(t); }
void vTaskDelayUntil(TickType_t *last, TickType_t period) {
    *last += period;
    const int32_t wait = (int32_t)(*last - millis());
    if (wait > 0) delay(wait); else *last = millis();
}
void xTaskCreate(void (*fn)(void *), const char *, uint32_t, void *arg, int, void *) { std::thread(fn, arg).detach(); }

int main(int argc, char **argv) {
    for (auto &a : g_attached) a = -1;
    for (int i = 1; i + 1 < argc; i++) {
        if (!strcmp(argv[i], "--control-fd")) std::thread(controlLoop, atoi(argv[i + 1])).detach();
    }
    setup();
    while (true) delay(1000);
}
