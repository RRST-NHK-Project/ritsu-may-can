// ファーム（../src）を PC で動かす入口。stdin/stdout が USB シリアルの代わりになる。
//   ./ritsumaycan_sim [--control-fd N]
// control-fd に1行ずつ書くと、壊れ方をまねできる:
//   esc_off 2 / esc_on 2     モータ2のESCの電源を切る / 入れる
//   runaway 2 / recover 2    モータ2が指令を無視して逆向きに回る / 元に戻す
//   servo_off 2 / servo_on 2 サーボ2の電源を切る / 入れる
//   block 2 1 / block 2 0    サーボ2が何かに当たって動けない / 外れる
//   push 2 500               力の抜けたサーボ2を手で500step動かす
//   status 2 32              サーボ2が故障を返す（32=過負荷）
//   single 2 1               サーボ2の多回転の設定が外れている
//   echo 1 / drop 3          送った物が自分にも聞こえる / まとめて書く命令を3回取りこぼす
//   turns 0                  サーボの軸の実際の角度を stderr に出す
//   --sts-only を付けると、ファームは動かさず、サーボの線だけを stdin/stdout につなぐ（sts_tool の試験用）
#include "Arduino.h"
#include "fake_esc.hpp"
#include "fake_sts.hpp"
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
        else if (!strcmp(cmd, "servo_off")) fakeStsPower(a, false);
        else if (!strcmp(cmd, "servo_on")) fakeStsPower(a, true);
        else if (!strcmp(cmd, "block")) fakeStsBlock(a, b);
        else if (!strcmp(cmd, "push")) fakeStsPush(a, b);
        else if (!strcmp(cmd, "status")) fakeStsStatus(a, b);
        else if (!strcmp(cmd, "single")) fakeStsSingleTurn(a, b);
        else if (!strcmp(cmd, "echo")) fakeStsEcho(a);
        else if (!strcmp(cmd, "drop")) fakeStsDropSync(a);
        else if (!strcmp(cmd, "turns")) fakeStsTurns();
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
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}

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
    if (argc > 1 && !strcmp(argv[1], "--sts-only")) {
        uint8_t b[256];
        for (ssize_t n; (n = ::read(0, b, sizeof b)) > 0;) {
            Serial1.write(b, n);
            uint8_t out[256];
            size_t k = 0;
            while (Serial1.available()) out[k++] = Serial1.read();
            if (k) Serial.write(out, k);
        }
        return 0;
    }
    setup();
    while (true) delay(1000);
}
