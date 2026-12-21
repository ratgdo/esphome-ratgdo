
# ratgdo for ESPHome

[ESPHome](https://esphome.io/) component for [ratgdo](https://ratcloud.llc) — a WiFi control board for garage door openers that works over your local network. Compatible with most residential Chamberlain and LiftMaster openers, with dry contact support for other brands.

Purchase boards at [ratcloud.llc](https://ratcloud.llc).

## Web Installer

Flash the ESPHome based firmware using the [Web Installer](https://ratgdo.github.io/esphome-ratgdo/).

## First use after adding to Home Assistant

The ESPHome firmware will allow you to open the door to any position after calibration. To calibrate the door, open and close it once without stopping.

<img width="560" alt="position_demo" src="https://github.com/RATGDO/esphome-ratgdo/assets/663432/22a9873e-67bb-4b2f-bb32-70047cfe666d">

## ESPHome configs

| Board | Chip | Protocol | Config |
|-------|------|----------|--------|
| v2.0 | ESP8266 D1 Mini | Security+ 2.0 | [v2board_esp8266_d1_mini.yaml](static/v2board_esp8266_d1_mini.yaml) |
| v2.0 | ESP8266 D1 Mini lite | Security+ 2.0 | [v2board_esp8266_d1_mini_lite.yaml](static/v2board_esp8266_d1_mini_lite.yaml) |
| v2.0 | ESP32 D1 Mini | Security+ 2.0 | [v2board_esp32_d1_mini.yaml](static/v2board_esp32_d1_mini.yaml) |
| v2.0 | ESP32 Lolin S2 Mini | Security+ 2.0 | [v2board_esp32_lolin_s2_mini.yaml](static/v2board_esp32_lolin_s2_mini.yaml) |
| v2.5 | ESP8266 D1 Mini | Security+ 2.0 | [v25board_esp8266_d1_mini.yaml](static/v25board_esp8266_d1_mini.yaml) |
| v2.5 | ESP8266 D1 Mini | Security+ 1.0 | [v25board_esp8266_d1_mini_secplusv1.yaml](static/v25board_esp8266_d1_mini_secplusv1.yaml) |
| v2.5 | ESP8266 D1 Mini lite | Security+ 2.0 | [v25board_esp8266_d1_mini_lite.yaml](static/v25board_esp8266_d1_mini_lite.yaml) |
| v2.5 | ESP8266 D1 Mini lite | Security+ 1.0 | [v25board_esp8266_d1_mini_lite_secplusv1.yaml](static/v25board_esp8266_d1_mini_lite_secplusv1.yaml) |
| v2.5 | ESP32 D1 Mini | Security+ 2.0 | [v25board_esp32_d1_mini.yaml](static/v25board_esp32_d1_mini.yaml) |
| v2.5 | ESP32 D1 Mini | Security+ 1.0 | [v25board_esp32_d1_mini_secplusv1.yaml](static/v25board_esp32_d1_mini_secplusv1.yaml) |
| v2.5i/2.52i/2.53i | ESP32 | Security+ 2.0 | [v25iboard.yaml](static/v25iboard.yaml) |
| v2.5i/2.52i/2.53i | ESP32 | Security+ 1.0 | [v25iboard_secplusv1.yaml](static/v25iboard_secplusv1.yaml) |
| v2.5i/2.52i/2.53i | ESP32 | Dry Contact | [v25iboard_drycontact.yaml](static/v25iboard_drycontact.yaml) |
| v3.2 | ESP32 | Security+ 2.0 | [v32board.yaml](static/v32board.yaml) |
| v3.2 | ESP32 | Security+ 1.0 | [v32board_secplusv1.yaml](static/v32board_secplusv1.yaml) |
| v3.2 | ESP32 | Dry Contact | [v32board_drycontact.yaml](static/v32board_drycontact.yaml) |
| v3.2 Disco | ESP32 | Security+ 2.0 | [v32disco.yaml](static/v32disco.yaml) |
| v3.2 Disco | ESP32 | Security+ 1.0 | [v32disco_secplusv1.yaml](static/v32disco_secplusv1.yaml) |
| v3.2 Disco | ESP32 | Dry Contact | [v32disco_drycontact.yaml](static/v32disco_drycontact.yaml) |

![Home Assistant Screen Shot](static/hass.png)

## ESP32 Framework

Most ESP32 boards use the **ESP-IDF** framework. The project originally depended on Arduino, but PR [#577](https://github.com/ratgdo/esphome-ratgdo/pull/577) replaced the SoftwareSerial dependency with hardware UART and RMT peripherals, eliminating the need for Arduino on ESP32. Removing the Arduino layer saves ~1.5KB RAM and ~44KB flash since Arduino is built as an IDF component on top of ESP-IDF, and the smaller firmware means faster OTA updates.

All ESP32 boards, including the **v3.2 Disco**, use ESP-IDF. The Disco reads its VL53L4CX distance sensor with ESPHome's built-in `vl53l4cx` sensor, so ESPHome 2026.12.0 or later is required.

ESP8266 boards continue to use the Arduino framework as ESPHome requires it on that platform. Since ESPHome 2026.12.0 they talk to the opener through ESPHome's own software UART, set up by the `uart:` block in each ESP8266 board yaml. A board yaml saved before then needs that block; re-import it from the [web installer](https://ratgdo.github.io/esphome-ratgdo/). Security+ on ESP8266 needs ESPHome 2026.12.3 or later; before that, the UART's TX pin held the opener's line low during boot, which shut off some wall controls.

## Troubleshooting

### False obstruction events

The v3.2 boards (ratgdo32 and ratgdo32 disco) invert the obstruction sensor signal, so their obstruction pin needs the internal pull-up and `inverted: true`. Older boards use the pin as is. The board configs in this repository set this explicitly; a custom config should too:

```yaml
substitutions:
  input_obst_pin:
    number: GPIO4
    mode: INPUT_PULLUP
    inverted: true
```

An older v3.2 config with a plain `input_obst_pin: GPIO4` keeps working: on an ESP32 with the obstruction pin on GPIO4 and neither `mode` nor `inverted` set, the pull-up and inversion are applied and a warning asks you to set them in the config. You can also re-import the board config from the [web installer](https://ratgdo.github.io/esphome-ratgdo/).

The `obst_sleep_low` option is deprecated. It still works with a warning until the end of 2027 when `input_obst_pin` is a plain pin: `obst_sleep_low: true` is applied as `inverted: false`, and `false` as `inverted: true` with the pull-up on ESP32. Set these on the pin instead and remove the option; for a v2.5 ESP32 board that used `obst_sleep_low: true`:

```yaml
substitutions:
  input_obst_pin:
    number: D7
    inverted: false
```

This matches the v2.5 ESP32 board config, which sets the same `inverted: false` and reads the pin as is without the pull-up. With no obstruction sensor connected, the pin then has no pull-up, so its idle level depends on the board. If `input_obst_pin` already sets `mode` or `inverted`, `obst_sleep_low` is ignored with a warning.

ESP32 boards with the obstruction sensor on a pin other than GPIO4 (the v2 and v2.5 ESP32 boards) now read it as asleep when LOW without a pull-up, like the ESP8266 boards. Until the end of 2027, a plain pin there logs a warning. To keep the old behaviour, set it on the pin:

```yaml
substitutions:
  input_obst_pin:
    number: D7
    mode: INPUT_PULLUP
    inverted: true
```

To keep the new behaviour and silence the warning, leave out `mode` and set `inverted: false`, as in the `obst_sleep_low` example above.

### Security+ 1.0 opener with no wall panel

On a Security+ 1.0 opener, ratgdo listens for about 35 seconds after boot for a wall panel before it starts emulating one, so the door, light and lock states arrive late after every restart. If no wall panel is connected, skip that search:

```yaml
ratgdo:
  id: ratgdov25
  force_emulate: true
```

As above, the `id` must match your existing `ratgdo` component. Only use this when no wall panel is wired to the opener: with a panel attached, ratgdo and the panel both poll the opener and their messages can collide on the shared wire.

### Diagnostic log level

Each device exposes a **Log level** diagnostic selector in the Web UI and Home Assistant:

- `Normal`: Default runtime logging.
- `Verbose`: Adds protocol packet decoding and door position traces.
- `Verbose with distance` (only with a distance sensor, such as the v3.2 Disco): Also logs each distance reading and the vehicle presence calculation (`pct_in_range` and `Off counter`).

These levels apply to the default `DEBUG` logger level. A build with the logger set to `VERBOSE` or above logs all of these lines whatever the selection.

The selected log level is not saved to flash and resets to `Normal` on reboot.

### Motion sensor never turns on (Security+ 2.0)

Neither the ratgdo nor the garage door opener has a motion sensor of its own; the sensor is in the wall panel. When a motion-detecting Security+ 2.0 wall panel (such as the LiftMaster 880LMW, 881LMW or 886LMW) sees motion, it sends a motion packet so the opener turns on its light, and the ratgdo reports that packet as motion. If the wall panel's motion sensor is turned off, or the wall panel has none, no motion packets are sent and the sensor stays clear.

To fix this, turn the motion sensor on in the wall panel's settings (see its manual). On the 880LMW it is under LIGHT SETTINGS in the Settings menu. Each detection shows as a short pulse of about 3 seconds. Turning the motion sensor on also makes the opener light come on whenever the wall panel detects motion; the motion sensor cannot be used without that.
