// ファーム（../src）を PC で動かす入口。stdin/stdout が USB シリアルの代わりになる。
//   ./ritsumaycan_sim [--control-fd N]
// control-fd に1行ずつ書くと、壊れ方をまねできる:
//   esc_off 2 / esc_on 2     モータ2のESCの電源を切る / 入れる
//   runaway 2 / recover 2    モータ2が指令を無視して逆向きに回る / 元に戻す
//   sw 2 1 / sw 2 0          SW2 を押す / 離す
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
        else if (!strcmp(cmd, "sw")) g_pin[a == 2 ? SW2 : SW3] = b ? LOW : HIGH; // 押すとGNDに落ちる
        else fprintf(stderr, "unknown: %s", line);
    }
}
} // namespace

uint32_t millis() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - g_t0).count();
}
void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
void pinMode(uint8_t pin, uint8_t mode) { if (mode == INPUT_PULLUP) g_pin[pin] = HIGH; }
void digitalWrite(uint8_t pin, uint8_t v) { g_pin[pin] = v; }
int digitalRead(uint8_t pin) { return g_pin[pin]; }
void ledcSetup(uint8_t, double, uint8_t) {}
void ledcAttachPin(uint8_t, uint8_t) {}
void ledcWrite(uint8_t, uint32_t) {}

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
    for (int i = 1; i + 1 < argc; i++) {
        if (!strcmp(argv[i], "--control-fd")) std::thread(controlLoop, atoi(argv[i + 1])).detach();
    }
    setup();
    while (true) delay(1000);
}
