#pragma once
// Included by each test's source ahead of its own functions: the main.cpp ESPHome generated for the
// test's config, whose entities are then in reach by their ids, and what drives it.
#include "main.cpp"

#include "esphome/components/host/preferences.h"

extern "C" {

void fw_setup() {
  esphome::host::setup_preferences();
  setup();
}

// Runs the main loop for ms of simulated time
void fw_run(uint32_t ms) {
  const uint32_t start = esphome::millis();
  while (esphome::millis() - start < ms) {
    loop();
  }
}
}
