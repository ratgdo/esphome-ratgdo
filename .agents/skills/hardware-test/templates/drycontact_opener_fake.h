#pragma once
// Test-only single-button opener for a dry contact build, on the board itself: it reads ratgdo's door
// button output, moves a model door, drives the open and close limit inputs (or the fake encoder) and
// pulses the obstruction input. Used by drycontact_opener_fake.yaml. Never build into a board wired to
// an opener: it drives the board's own inputs as outputs.
//
// Every line is tagged "fk" and starts with the device's millis() in brackets, so a capture can be read
// on the device's own clock: grep "\[fk" for PRESS, DOOR, LIMIT, BEAM, GEN STALL and RATGDO lines, and
// the "=====" marks a row script writes with fk::mark().
#include "esphome/components/cover/cover.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#ifdef USE_ESP8266
#include <Arduino.h>
extern "C" {
#include "osapi.h"
}
#else
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#endif

namespace fk {
static const char *const TAG = "fk";
#ifdef USE_ESP8266
// v25iboard_drycontact on a D1 mini: button D1 (GPIO5), obstruction D7 (GPIO13), open limit D5
// (GPIO14), close limit D6 (GPIO12), discrete open D0 (GPIO16) and close D8 (GPIO15). The obstruction
// line idles HIGH with LOW pulses; blocked is HIGH, asleep is LOW.
static const int BTN = 5, OBST = 13, OL = 14, CL = 12, DOPEN = 16, DCLOSE = 15;
static const int PULSE_LVL = 0, BLOCK_LVL = 1, SLEEP_LVL = 0;
#else
// v32board_drycontact: button GPIO17, obstruction GPIO4 (inverted by the board), open limit GPIO13,
// close limit GPIO14, discrete open GPIO26 and close GPIO25. The line idles LOW with HIGH pulses;
// blocked is LOW, asleep is HIGH. cfg_obst() switches to another pin or to the v2.5 polarity.
static const int BTN = 17, OL = 13, CL = 14, DOPEN = 26, DCLOSE = 25;
static int OBST = 4;
static int PULSE_LVL = 1, BLOCK_LVL = 0, SLEEP_LVL = 1;
static void cfg_obst(int pin, bool inverted_by_board) {
  OBST = pin;
  PULSE_LVL = inverted_by_board ? 1 : 0;
  BLOCK_LVL = inverted_by_board ? 0 : 1;
  SLEEP_LVL = inverted_by_board ? 1 : 0;
}
#endif

// ---------------- beam ----------------
// mode 0 pulses every g_period_us, 1 blocked (steady), 2 asleep (steady)
static volatile uint32_t g_pulses = 0;
static volatile uint32_t g_period_us = 3125;
static volatile uint32_t g_acc = 0;
static volatile uint8_t g_mode = 255;
static uint32_t g_seg_start = 0, g_seg_pulses0 = 0;
static const char *g_seg_name = "init";
static volatile uint32_t g_last_us = 0, g_max_gap = 0, g_late = 0;
// generator stalls (a gap 2.5 ms over the current period), queued here and logged from tick()
static volatile uint32_t g_gap_ms[16], g_gap_us[16];
static volatile uint8_t g_gh = 0;
static uint8_t g_gt = 0;

static inline void obst_write(int lvl) {
#ifdef USE_ESP8266
  digitalWrite(OBST, lvl);
#else
  gpio_set_level((gpio_num_t) OBST, lvl);
#endif
}
static inline void pulse_once() {
  uint32_t t = (::esphome::micros) ();
  if (g_last_us != 0) {
    uint32_t gap = t - g_last_us;
    if (gap > g_max_gap)
      g_max_gap = gap;
    if (gap > g_period_us + 2500) {
      g_late++;
      uint8_t h = g_gh;
      g_gap_ms[h & 15] = (::esphome::millis) ();
      g_gap_us[h & 15] = gap;
      g_gh = h + 1;
    }
  }
  g_last_us = t;
  obst_write(PULSE_LVL);
#ifdef USE_ESP8266
  delayMicroseconds(60);
#else
  esp_rom_delay_us(60);
#endif
  obst_write(1 - PULSE_LVL);
  g_pulses++;
}
#ifdef USE_ESP8266
static os_timer_t g_tmr;
// a 1 ms os_timer with an accumulator; os_timer callbacks run in the SDK task, not in an interrupt
static void tick_cb(void *) {
  if (g_mode != 0)
    return;
  g_acc += 1000;
  if (g_acc >= g_period_us) {
    g_acc -= g_period_us;
    pulse_once();
  }
}
#else
static esp_timer_handle_t g_tmr = nullptr;
static void tick_cb(void *) {
  if (g_mode == 0)
    pulse_once();
}
#endif

// Logs the previous segment's real rate, so a row can show the pulses it actually sent. The stall check
// compares each gap with the period set here: a check left on an old, shorter period logs a GEN STALL
// for every pulse, floods the log and starves the loop.
static void beam_set(uint8_t mode, uint32_t period_us, const char *name) {
  uint32_t now = (::esphome::millis) ();
  uint32_t n = g_pulses - g_seg_pulses0, dt = now - g_seg_start;
  ESP_LOGI(TAG,
           "[%u] BEAM %s -> %s (mode %u period %u us); prev %s: %u pulses in %u ms = %.1f/50ms, max gap %u us, %u late",
           now, g_seg_name, name, mode, period_us, g_seg_name, n, dt, dt ? n * 50.0f / dt : 0.0f, g_max_gap, g_late);
  g_last_us = 0;
  g_max_gap = 0;
  g_late = 0;
  g_seg_start = now;
  g_seg_pulses0 = g_pulses;
  g_seg_name = name;
#ifdef USE_ESP8266
  if (g_mode == 255) {
    pinMode(OBST, OUTPUT);
    os_timer_setfn(&g_tmr, tick_cb, nullptr);
    os_timer_arm(&g_tmr, 1, true);
  }
  g_mode = 255;  // pause the tick while switching
  g_period_us = period_us;
  g_acc = 0;
  if (mode == 0)
    obst_write(1 - PULSE_LVL);
  else
    obst_write(mode == 1 ? BLOCK_LVL : SLEEP_LVL);
  g_mode = mode;
#else
  if (g_tmr == nullptr) {
    // input and output, so ratgdo's edge interrupt keeps seeing the pad
    gpio_set_direction((gpio_num_t) OBST, GPIO_MODE_INPUT_OUTPUT);
    esp_timer_create_args_t a = {};
    a.callback = tick_cb;
    a.name = "fkbeam";
    if (esp_timer_create(&a, &g_tmr) != ESP_OK) {
      g_tmr = nullptr;
      ESP_LOGE(TAG, "esp_timer_create failed: the beam stays steady");
    }
  }
  if (g_tmr != nullptr)
    esp_timer_stop(g_tmr);
  g_period_us = period_us;
  g_mode = mode;
  if (mode == 0) {
    obst_write(1 - PULSE_LVL);
    if (g_tmr != nullptr)
      esp_timer_start_periodic(g_tmr, period_us);
  } else {
    obst_write(mode == 1 ? BLOCK_LVL : SLEEP_LVL);
  }
#endif
}
// pulses per 50 ms check (ratgdo reads more than 3 as clear)
static void beam_rate(float per_check, const char *name) { beam_set(0, (uint32_t) (50000.0f / per_check), name); }

// ---------------- door ----------------
// pos 0 = closed, 1000 = open. TRAVEL_MS end to end at full speed; the last SOFT of the travel at each
// end runs at 1/3 speed (the soft stop of a real opener).
static const float TRAVEL_MS = 12000, SOFT = 80;
static float g_pos = 0;
static int g_dir = 0, g_last_dir = -1;  // +1 up, -1 down
// a press while closing reverses instead of stopping (some openers do)
static bool g_close_reverses = false;
// separate Open and Close inputs wired to ratgdo's discrete outputs (discrete_controls "true"):
// an Open or Close input drives that direction, the button alone still toggles
static bool g_discrete = false;
static int g_ignore = 0;  // set by ignore_presses()
// the opener does not start down, or turn down, with the beam blocked
static bool g_refuse_blocked = false;
static uint32_t g_last_ms = 0, g_press_start = 0, g_last_press = 0;
static int g_btn_last = 0, g_presses = 0;
static int g_ol = -1, g_cl = -1, g_op = -1;
static float g_cpos = -1;
// encoder builds: set to fake_encoder_burst, and the model drives the fake encoder (one cycle per
// 1000/120 of travel) instead of the limit inputs
static void (*g_enc_burst)(bool down, int cycles) = nullptr;
static int g_enc_steps = -1;

static inline uint32_t now_ms() { return (::esphome::millis) (); }
static void limit_pin(int pin, bool reached) {
#ifdef USE_ESP8266
  if (reached) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  } else {
    pinMode(pin, INPUT_PULLUP);
  }
#else
  if (reached) {
    gpio_set_direction((gpio_num_t) pin, GPIO_MODE_INPUT_OUTPUT);
    gpio_set_level((gpio_num_t) pin, 0);
  } else {
    gpio_set_direction((gpio_num_t) pin, GPIO_MODE_INPUT);
    gpio_pullup_en((gpio_num_t) pin);
  }
#endif
}
static void update_limits() {
  if (g_enc_burst != nullptr) {
    int st = (int) (g_pos * 120.0f / 1000.0f + 0.5f);
    if (g_enc_steps < 0)
      g_enc_steps = st;
    if (st != g_enc_steps) {
      g_enc_burst(st < g_enc_steps, abs(st - g_enc_steps));
      g_enc_steps = st;
    }
    return;
  }
  int ol = g_pos >= 1000, cl = g_pos <= 0;
  if (ol != g_ol) {
    g_ol = ol;
    limit_pin(OL, ol);
    ESP_LOGI(TAG, "[%u] LIMIT open %s pos=%.0f", now_ms(), ol ? "ON" : "off", g_pos);
  }
  if (cl != g_cl) {
    g_cl = cl;
    limit_pin(CL, cl);
    ESP_LOGI(TAG, "[%u] LIMIT close %s pos=%.0f", now_ms(), cl ? "ON" : "off", g_pos);
  }
}
static const char *dname(int d) { return d > 0 ? "UP" : d < 0 ? "DOWN" : "STOPPED"; }
static void set_dir(int d, const char *why) {
  if (d < 0 && g_mode == 1) {
    ESP_LOGI(TAG, "[%u] DOOR %s with the beam blocked", now_ms(),
             g_refuse_blocked ? "refuses to go down" : "goes down");
    if (g_refuse_blocked)
      return;
  }
  if (d != 0)
    g_last_dir = d;
  g_dir = d;
  ESP_LOGI(TAG, "[%u] DOOR %s pos=%.0f (%s)", now_ms(), dname(d), g_pos, why);
}
// door at rest at pos; call once from on_boot
static void door_init(float pos) {
  g_pos = pos;
  g_dir = 0;
  g_last_dir = pos >= 1000 ? 1 : -1;
  g_last_ms = now_ms();
  update_limits();
  ESP_LOGI(TAG, "[%u] DOOR init pos=%.0f", g_last_ms, pos);
}
// one press of the single button: stop while moving, else run the opposite way of the last move
static void press(const char *src) {
  g_presses++;
  if (g_dir < 0 && g_close_reverses)
    set_dir(1, "press while closing: reverse");
  else if (g_dir != 0)
    set_dir(0, "press while moving: stop");
  else if (g_pos <= 0)
    set_dir(1, "press at closed");
  else if (g_pos >= 1000)
    set_dir(-1, "press at open");
  else
    set_dir(-g_last_dir, "press while stopped: opposite of last move");
}
static int out_level(int pin) {
#ifdef USE_ESP8266
  return pin == 16 ? (GP16O & 1) : ((GPO >> pin) & 1);
#else
  return pin < 32 ? (REG_READ(GPIO_OUT_REG) >> pin) & 1 : (REG_READ(GPIO_OUT1_REG) >> (pin - 32)) & 1;
#endif
}
// call every 10 ms with ratgdo's cover: reads the outputs, moves the door, logs ratgdo's cover changes
static void tick(esphome::cover::Cover *c) {
  uint32_t now = now_ms();
  int b = out_level(BTN);
  if (b != g_btn_last) {
    g_btn_last = b;
    if (b) {
      ESP_LOGI(TAG, "[%u] PRESS #%d start (gap since last press start %u ms)", now, g_presses + 1,
               g_last_press ? now - g_last_press : 0);
      g_press_start = now;
      g_last_press = now;
      int dopen = g_discrete ? out_level(DOPEN) : 0, dclose = g_discrete ? out_level(DCLOSE) : 0;
      if (g_ignore > 0) {
        g_ignore--;
        g_presses++;
        ESP_LOGI(TAG, "[%u] IGNORED press #%d, door %s pos=%.0f", now, g_presses, dname(g_dir), g_pos);
      } else if (dopen || dclose) {
        g_presses++;
        ESP_LOGI(TAG, "[%u] DISCRETE %s input", now, dopen ? "OPEN" : "CLOSE");
        if (dopen && g_pos < 1000 && g_dir <= 0)
          set_dir(1, "open input");
        else if (dclose && g_pos > 0 && g_dir >= 0)
          set_dir(-1, "close input");
        else
          ESP_LOGI(TAG, "[%u] DOOR unchanged (input matches the move or the end)", now);
      } else {
        press("button");
      }
    } else {
      ESP_LOGI(TAG, "[%u] PRESS end, length %u ms", now, now - g_press_start);
    }
  }
  // the ring holds 16; g_late counts every stall, so a flood is reported once instead of overrun
  const uint8_t queued = (uint8_t) (g_gh - g_gt);
  if (queued > 16) {
    ESP_LOGI(TAG, "[%u] GEN STALL overflow: %u not logged, %u stalls in this segment", now, (unsigned) (queued - 16),
             (unsigned) g_late);
    g_gt = g_gh - 16;
  }
  while (g_gt != g_gh) {
    ESP_LOGI(TAG, "[%u] GEN STALL gap %u us ending at %u", now, (unsigned) g_gap_us[g_gt & 15],
             (unsigned) g_gap_ms[g_gt & 15]);
    g_gt++;
  }
  float dt = now - g_last_ms;
  g_last_ms = now;
  if (g_dir != 0) {
    bool soft = g_pos < SOFT || g_pos > 1000 - SOFT;
    g_pos += g_dir * dt * 1000.0f / TRAVEL_MS / (soft ? 3.0f : 1.0f);
    if (g_pos >= 1000) {
      g_pos = 1000;
      set_dir(0, "reached open");
    }
    if (g_pos <= 0) {
      g_pos = 0;
      set_dir(0, "reached closed");
    }
  }
  update_limits();
  if (c != nullptr &&
      ((int) c->current_operation != g_op || (c->position != g_cpos && (c->position == 0 || c->position == 1)))) {
    g_op = (int) c->current_operation;
    g_cpos = c->position;
    const char *op = g_op == 1 ? "OPENING" : g_op == 2 ? "CLOSING" : "IDLE";
    ESP_LOGI(TAG, "[%u] RATGDO cover %s pos=%.2f (fake pos=%.0f)", now, op, c->position, g_pos);
  }
}
// the opener misses this many of the next presses, each as a whole: it acts as a press starts, so it counts then
static void ignore_presses(int presses) {
  if (g_ignore != 0)
    ESP_LOGW(TAG, "[%u] VOID: %d presses to ignore never came", now_ms(), g_ignore);
  g_ignore = presses;
}
// a row boundary in the log, on the device's clock
static void mark(const char *m) {
  ignore_presses(0);  // left on, it would swallow the first press of the next row
  ESP_LOGI(TAG, "[%u] ===== %s", now_ms(), m);
}
}  // namespace fk
