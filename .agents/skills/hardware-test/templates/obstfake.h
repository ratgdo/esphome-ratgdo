#pragma once
#include <Arduino.h>
extern "C" {
#include "osapi.h"
}
static os_timer_t obstfake_timer;
// os_timer callbacks run in the SDK task, not in an interrupt, so no IRAM_ATTR is needed
static void obstfake_tick(void*)
{
    digitalWrite(13, LOW);
    delayMicroseconds(60);
    digitalWrite(13, HIGH);
}
inline void obstfake_start()
{
    pinMode(13, OUTPUT);
    digitalWrite(13, HIGH);
    os_timer_disarm(&obstfake_timer);
    os_timer_setfn(&obstfake_timer, obstfake_tick, nullptr);
    os_timer_arm(&obstfake_timer, 7, true);
    ESP_LOGI("obstfake", "pulsing D7 every 7 ms (beam clear)");
}
inline void obstfake_stop()
{
    os_timer_disarm(&obstfake_timer);
    pinMode(13, OUTPUT);
    digitalWrite(13, HIGH);
    ESP_LOGI("obstfake", "D7 steady HIGH (beam blocked)");
}
