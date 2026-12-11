// PCでファームを動かすための Arduino / FreeRTOS の代わり（host_sim 専用）。
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mutex>

#define HIGH 1
#define LOW 0
#define OUTPUT 1
#define INPUT_PULLUP 2

uint32_t millis();
uint32_t micros();
void delayMicroseconds(uint32_t us);
void delay(uint32_t ms);
void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t value);
int digitalRead(uint8_t pin);
void ledcSetup(uint8_t ch, double freq, uint8_t bits);
void ledcAttachPin(uint8_t pin, uint8_t ch);
void ledcWrite(uint8_t ch, uint32_t duty);

struct HostSerial { // stdin / stdout をUSBシリアルの代わりにする
    void begin(unsigned long) {}
    int available();
    int read();
    size_t write(const uint8_t *buf, size_t len);
    void println(const char *s) { fprintf(stderr, "%s\n", s); }
};
extern HostSerial Serial;

typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) (ms)
TickType_t xTaskGetTickCount();
void vTaskDelay(TickType_t ticks);
void vTaskDelayUntil(TickType_t *last, TickType_t period);
void xTaskCreate(void (*fn)(void *), const char *name, uint32_t stack, void *arg, int prio, void *handle);

typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
extern std::recursive_mutex g_critical;
#define portENTER_CRITICAL(mux) ((void)(mux), g_critical.lock())
#define portEXIT_CRITICAL(mux) ((void)(mux), g_critical.unlock())

void setup();
