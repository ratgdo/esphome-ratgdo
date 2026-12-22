#pragma once
// Test-only boot counter for boot_proof.yaml, kept in RTC memory: a power cut clears it, and on an ESP32 its EN pin too.
#include <cstdint>
#ifdef USE_ESP8266
extern "C" {
#include <user_interface.h>
}
#else
#include <esp_attr.h>
#include <esp_system.h>
#endif

static constexpr uint32_t BOOT_PROOF_MAGIC = 0x891C01D5;
static uint32_t boot_proof_boots = 0;

#ifdef USE_ESP8266
// The last two words ESPHome's preferences can use; above them is its crash handler's
static constexpr uint8_t BOOT_PROOF_BLOCK = 64 + 108;
inline unsigned boot_proof_reason() { return system_get_rst_info()->reason; }
#else
static RTC_NOINIT_ATTR uint32_t boot_proof_rtc[2];
inline unsigned boot_proof_reason() { return (unsigned)esp_reset_reason(); }
#endif

inline void boot_proof_start()
{
#ifdef USE_ESP8266
    uint32_t boot_proof_rtc[2];
    system_rtc_mem_read(BOOT_PROOF_BLOCK, boot_proof_rtc, sizeof(boot_proof_rtc));
#endif
    boot_proof_boots = boot_proof_rtc[0] == BOOT_PROOF_MAGIC ? boot_proof_rtc[1] + 1 : 1;
    boot_proof_rtc[0] = BOOT_PROOF_MAGIC;
    boot_proof_rtc[1] = boot_proof_boots;
#ifdef USE_ESP8266
    system_rtc_mem_write(BOOT_PROOF_BLOCK, boot_proof_rtc, sizeof(boot_proof_rtc));
#endif
}
