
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

The **v3.2 Disco** board uses the Arduino framework because its VL53L4CX distance sensor library and Wire I2C library require it.

ESP8266 boards continue to use the Arduino framework as ESPHome requires it on that platform.

## Dry contact toggle behavior

A dry contact opener or gate on the single button input only understands toggle. One press while the door moves stops it or reverses it, depending on the opener. These settings describe the opener, so Open, Close and Stop commands reach the requested door state. Without them, behavior is unchanged.

```yaml
ratgdo:
  id: ratgdov25i
  toggle_while_closing: stop          # stop or reverse; turns the settings on
  toggle_while_opening: stop          # stop (default) or reverse
  obstruction_while_closing: reverse  # reverse (default) or stop
```

| `toggle_while_opening` | `toggle_while_closing` | Example |
| --- | --- | --- |
| `stop` | `stop` | Genie; gate in open-stop-close mode |
| `stop` | `reverse` | Chamberlain |
| `reverse` | `reverse` | Gate in open/close mode |

- `stop`: door stops.
- `reverse`: door moves opposite to its current direction.
- Stopped door: press moves the door opposite to its last direction.
- At the open or closed limit: press moves the door away from the limit.

`obstruction_while_closing` is what the opener does by itself when the obstruction sensor trips while closing. The obstruction sensor is ignored while opening.

With settings configured:

- Each command is sent as the number of sequential presses required, 600 ms apart. Example: Close while opening with `toggle_while_opening: stop` sends two presses; 1st press stops, 2nd press closes.
- After each press, status is set to the estimated resultant door state.
- Command not reachable by presses while the door moves: waits for the limit switch, then one press. Example: Stop with `reverse` while opening and while closing.
- Stop command: press sent immediately. Stop mid-sequence: no further presses.
- New command mid-sequence: replaces the sequence.
- Only a press that starts the door closing waits for the closing delay.
- Obstruction while closing: status set to opening, or stopped with `obstruction_while_closing: stop`. Next command computed from that status.
- Wall button pressed while the door moves: estimated status can be wrong.

Move to position with settings configured:

- Starts only from fully open or fully closed. 1st press starts the door; 2nd press stops the door at the target position.
- Timed from when the door starts moving; a closing delay does not shorten the move.
- Ignored when the door is not fully open or closed, or when the opener does not stop on a press in that direction.

Not available with an encoder.

## Troubleshooting

### False obstruction events on ESP32 v2.5 boards

Some v2.5 boards using ESP32 D1 Mini controllers may report spurious obstruction events. This is caused by the obstruction sensor "asleep" detection logic being inverted on these boards.

To fix this, add the following to your ESPHome config:

```yaml
ratgdo:
  id: ratgdov25
  obst_sleep_low: true
```

The `id` must match the `id` of the existing `ratgdo` component in your config (e.g. `ratgdov25` for v2.5 boards). This setting tells the obstruction sensor to treat LOW as the "asleep" state instead of the ESP32 default of HIGH.
