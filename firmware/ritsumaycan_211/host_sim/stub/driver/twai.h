// ESP-IDF の CAN(TWAI) ドライバの代わり（host_sim 専用）。送ったフレームは fake_esc.cpp が受ける。
#pragma once
#include "driver/gpio.h"
#include <cstdint>

typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1

struct twai_message_t {
    uint32_t identifier;
    uint32_t extd;
    uint32_t rtr;
    uint8_t data_length_code;
    uint8_t data[8];
};
enum twai_state_t { TWAI_STATE_STOPPED, TWAI_STATE_RUNNING, TWAI_STATE_BUS_OFF, TWAI_STATE_RECOVERING };
enum twai_mode_t { TWAI_MODE_NORMAL };
struct twai_general_config_t { uint32_t rx_queue_len; };
struct twai_timing_config_t {};
struct twai_filter_config_t {};
struct twai_status_info_t {
    twai_state_t state;
    uint32_t msgs_to_tx, msgs_to_rx, tx_error_counter, rx_error_counter;
    uint32_t tx_failed_count, rx_missed_count, arb_lost_count, bus_error_count;
};
#define TWAI_GENERAL_CONFIG_DEFAULT(tx, rx, mode) {((void)(tx), (void)(rx), (void)(mode), 5u)}
#define TWAI_TIMING_CONFIG_1MBITS() {}
#define TWAI_FILTER_CONFIG_ACCEPT_ALL() {}

esp_err_t twai_driver_install(const twai_general_config_t *, const twai_timing_config_t *, const twai_filter_config_t *);
esp_err_t twai_driver_uninstall();
esp_err_t twai_start();
esp_err_t twai_stop();
esp_err_t twai_initiate_recovery();
esp_err_t twai_get_status_info(twai_status_info_t *);
esp_err_t twai_transmit(const twai_message_t *, uint32_t ticks);
esp_err_t twai_receive(twai_message_t *, uint32_t ticks);
