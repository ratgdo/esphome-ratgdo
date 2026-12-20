#pragma once
#include "esphome/core/log.h"
#include <driver/gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>

// Test-only obstruction beam for obstruction_fake_esp32.yaml: D7 (GPIO23) on wemos_d1_mini32.
static constexpr gpio_num_t FAKE_OBST = GPIO_NUM_23;

static esp_timer_handle_t obstfake_timer = nullptr;

static void obstfake_tick(void*)
{
    gpio_set_level(FAKE_OBST, 0);
    esp_rom_delay_us(60);
    gpio_set_level(FAKE_OBST, 1);
}

// clear: a LOW pulse every 7 ms (ratgdo reads more than 3 per 50 ms as clear); blocked: steady HIGH
inline void obstfake_set(bool clear)
{
    if (obstfake_timer == nullptr) {
        esp_timer_create_args_t args = { };
        args.callback = obstfake_tick;
        args.name = "obstfake";
        esp_timer_create(&args, &obstfake_timer);
    }
    gpio_set_level(FAKE_OBST, 1);
    gpio_set_direction(FAKE_OBST, GPIO_MODE_INPUT_OUTPUT);
    esp_timer_stop(obstfake_timer);
    if (clear) {
        esp_timer_start_periodic(obstfake_timer, 7000);
    }
    ESP_LOGI("obstfake", clear ? "pulsing D7 every 7 ms (beam clear)" : "D7 steady HIGH (beam blocked)");
}
