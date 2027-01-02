<div align="center">

# ratgdo for ESPHome

**Local control of your garage door opener, no cloud required.**

[ESPHome](https://esphome.io/) firmware for the [ratgdo](https://ratcloud.llc) WiFi control boards.<br>
Works with most residential Chamberlain and LiftMaster openers (Security+ 1.0 and 2.0), and with other brands through dry contacts.

[**Install from your browser**](https://ratgdo.github.io/esphome-ratgdo/) · [Buy a board](https://ratcloud.llc) · [Web UI guide](https://ratgdo.github.io/esphome-ratgdo/webui_documentation.html) · [Report an issue](https://github.com/ratgdo/esphome-ratgdo/issues)

[![Code coverage](https://codecov.io/gh/ratgdo/esphome-ratgdo/branch/main/graph/badge.svg)](https://codecov.io/gh/ratgdo/esphome-ratgdo)

<img src="static/hass_dashboard.png" width="800" alt="Home Assistant dashboard with the door open, the light on and auto close counting down to close the door">

</div>

## Features

- **Door control and position**: open, close, stop, or send the door to any position.
- **Real state, not a guess**: changes made from the wall button, a remote or the keypad show up too.
- **Auto close**: set, watch and pause the opener's own close timer (Security+ 2.0).
- **Light, remote lockout, motion and obstruction** (Security+ 1.0 and 2.0; dry contact has obstruction only).
- **Parking and vehicle detection** with a laser, a beeper and a distance sensor (ratgdo32 disco).
- **Door encoder support** that measures the real door position, even when the door is moved by hand.
- **Runs locally**: native Home Assistant integration, plus a web page on the device itself.

## Getting started

1. **Find your protocol** from the learn button on the opener:

   | <img src="static/yellow_learn_button.jpg" width="180" alt="Yellow learn button"> | <img src="static/purple_learn_button.jpg" width="180" alt="Purple learn button"> | <img src="static/dry_contact.jpg" width="180" alt="Dry contact terminals"> |
   |:---:|:---:|:---:|
   | **Security+ 2.0**<br>round yellow button | **Security+ 1.0**<br>purple, brown, orange or red button | **Dry contact**<br>other brands |

   A white button means Security+ 3.0, which [isn't supported](docs/security-plus-3.md). Many Craftsman openers were made by Chamberlain, so go by the button color on those too. Openers from other manufacturers usually use dry contact, whatever the color of their button.

   Some openers have a yellow button but don't use Security+ 2.0 on the wires. The jackshaft (wall mounted) models 8500/RJ020 and 8500C/RJ020C use Security+ 1.0; the 8500W does use 2.0. Most gate openers, such as the LiftMaster HDSW24UL and [LA400](https://ratcloud.llc/pages/wiring), are wired as dry contact.

   Dry contact needs open and close limit switches, or a ratgdo encoder. How the protocols work is described in [docs](docs/README.md).
2. **Flash the board** with the [web installer](https://ratgdo.github.io/esphome-ratgdo/). It shows the wiring diagram for your board and installs over USB from a current Chrome, Edge or Firefox on a computer, or from Chrome on Android.
3. **Mount it right next to the opener** and connect it with short wires, ideally under 3 feet (1 m), without extensions or splices. Over long wires a Security+ opener may [ignore its commands](#the-door-status-works-but-the-opener-ignores-commands-security-20). If the power outlet is too far away, use a longer USB cable instead.
4. **Add it to Home Assistant**, which discovers it as an ESPHome device.
5. **Calibrate the position**: open and close the door once, all the way, without stopping. The board learns how long each direction takes and can then move the door to any position.

<div align="center">
<img src="static/hass_door.gif" width="360" alt="Animation of the door opening and closing to a chosen position in Home Assistant">
</div>

## Boards

| <img src="static/ratgdo32_disco.jpg" width="180" alt="ratgdo32 disco"> | <img src="static/ratgdo32.jpg" width="180" alt="ratgdo32"> | <img src="static/ratgdo_v2.5xi.jpg" width="180" alt="ratgdo v2.5i boards"> | <img src="static/encoder_v1.jpg" width="180" alt="ratgdo encoder"> |
|:---:|:---:|:---:|:---:|
| **ratgdo32 disco**<br>v3.2, ESP32 | **ratgdo32**<br>v3.2, ESP32 | **ratgdo v2.5i**<br>v2.5i, v2.52i, v2.53i, ESP8266 | **ratgdo encoder**<br>add-on for these boards |

The web installer is the easiest way to get the right firmware. To build your own, start from the config for your board and protocol:

| Board | Security+ 2.0 | Security+ 1.0 | Dry contact |
|---|---|---|---|
| ratgdo32 disco | [yaml](static/v32disco.yaml) | [yaml](static/v32disco_secplusv1.yaml) | [yaml](static/v32disco_drycontact.yaml) |
| ratgdo32 disco + encoder | [yaml](static/v32disco_enc.yaml) | [yaml](static/v32disco_secplusv1_enc.yaml) | [yaml](static/v32disco_drycontact_enc.yaml) |
| ratgdo32 | [yaml](static/v32board.yaml) | [yaml](static/v32board_secplusv1.yaml) | [yaml](static/v32board_drycontact.yaml) |
| ratgdo32 + encoder | [yaml](static/v32board_enc.yaml) | [yaml](static/v32board_secplusv1_enc.yaml) | [yaml](static/v32board_drycontact_enc.yaml) |
| ratgdo v2.5i, v2.52i, v2.53i | [yaml](static/v25iboard.yaml) | [yaml](static/v25iboard_secplusv1.yaml) | [yaml](static/v25iboard_drycontact.yaml) |
| ratgdo v2.5i, v2.52i, v2.53i + encoder | [yaml](static/v25iboard_enc.yaml) | [yaml](static/v25iboard_secplusv1_enc.yaml) | [yaml](static/v25iboard_drycontact_enc.yaml) |

<details>
<summary><b>Older boards (v2.0, and v2.5 with a plug-in D1 Mini)</b></summary>

To tell the D1 Mini modules apart, count the rows of pins on each side: one row is an ESP8266, two rows are an ESP32. The [web installer](https://ratgdo.github.io/esphome-ratgdo/) has photos.

On a v2.0 board with an ESP8266, some wall panels [lose their clock or pairing](#wall-panel-loses-its-clock-or-pairing-after-an-update-or-restart) when the board updates or restarts.

| Board | Module | Security+ 2.0 | Security+ 1.0 |
|---|---|---|---|
| v2.5 | ESP8266 D1 Mini | [yaml](static/v25board_esp8266_d1_mini.yaml) | [yaml](static/v25board_esp8266_d1_mini_secplusv1.yaml) |
| v2.5 | ESP8266 D1 Mini lite | [yaml](static/v25board_esp8266_d1_mini_lite.yaml) | [yaml](static/v25board_esp8266_d1_mini_lite_secplusv1.yaml) |
| v2.5 | ESP32 D1 Mini | [yaml](static/v25board_esp32_d1_mini.yaml) | [yaml](static/v25board_esp32_d1_mini_secplusv1.yaml) |
| v2.0 | ESP8266 D1 Mini | [yaml](static/v2board_esp8266_d1_mini.yaml) | |
| v2.0 | ESP8266 D1 Mini lite | [yaml](static/v2board_esp8266_d1_mini_lite.yaml) | |
| v2.0 | ESP32 D1 Mini | [yaml](static/v2board_esp32_d1_mini.yaml) | |
| v2.0 | ESP32 Lolin S2 Mini | [yaml](static/v2board_esp32_lolin_s2_mini.yaml) | |

</details>

## What you get in Home Assistant

<div align="center">
<img src="static/hass.png" width="800" alt="Home Assistant device page of a Security+ 2.0 ratgdo">
</div>

| | Security+ 2.0 | Security+ 1.0 | Dry contact |
|---|:---:|:---:|:---:|
| Door: open, close, stop, position | ✓ | ✓ | ✓ |
| Obstruction | ✓ | ✓ | ✓ |
| Close refused by the opener | ✓ | | |
| Light | ✓ | ✓ | |
| Lock remotes | ✓ | ✓ | |
| Motion | ✓ | ✓ | |
| Wall button | ✓ | ✓ | ✓ |
| Wall control's light button | ✓ | | |
| Auto close | ✓ | | |
| [Close with warning](#close-with-warning) | ✓ | | |
| Learn mode, paired devices | ✓ | | |
| Openings counter, motor | ✓ | | |
| [Backup battery](#backup-battery) state | ✓ | | |

What each entity does is described in the [web UI guide](https://ratgdo.github.io/esphome-ratgdo/webui_documentation.html).

## Auto close

Security+ 2.0 openers can close the door by themselves after a set time (also called TTC, timer to close). The timer is built into the opener, but only some wall controls can set it. With ratgdo you control it from Home Assistant or the ratgdo's web page, with any wall control or none.

> [!WARNING]
> Auto close moves the door with nobody there. Check that the obstruction sensors work before you turn it on. Do not use it with a one-piece door, only with a sectional one.

To turn it on, close the door and pick a time in **Auto close time**.

| Entity | What it does |
|---|---|
| **Auto close time** | Off, or 1, 5, 10, 15, 20, 30, 60 or 90 minutes. `Other` means a different time was set elsewhere, such as at a wall control. |
| **Auto close hold** | Turn on to keep the door open; turn off to let the timer run again. |
| **Auto close state** | `Ready`, `Counting`, `Holding`, `Closing alert`, `Disabled` and so on. |
| **Auto close at** | When the door will close, while the timer counts down. The opener's minutes run a little long, so 10 minutes is closer to 10 and a half. |

- The time can only be changed, or turned off, while the door is closed and still. Otherwise the select goes back to the opener's value and the log says why.
- It can't be changed either while **Auto close state** shows `Init (enabled)`. If that stays after the opener lost power, open and close the door once.
- The timer runs in the opener, so it keeps working when Home Assistant is down. The opener beeps and flashes its light for about 8 seconds before it closes the door.
- If your wall control doesn't have this timer, ratgdo has to be running when the time is up. Otherwise the opener turns auto close off instead of closing the door.
- Auto close does not work while the opener runs on its backup battery or something blocks the obstruction sensors.
- If **Auto close state** stays `Unknown`, ratgdo got no answer from the opener. Check the wires between them, then press **Sync** to ask again.

## Close with warning

With the **Close with warning** button, a Security+ 2.0 opener gives a warning before it closes the door: it beeps and flashes its light for about 9 seconds. It keeps beeping until the door is closed.

The warning is built into the opener, and ratgdo only asks for it. Its length, beeps and flashing can't be changed.

- To call the close off, stop or open the door before it moves. Until then it shows as open.
- If something else ended the warning, such as the wall control, wait 12 seconds after the press before you close the door again. Until then a Close is not sent, and **Toggle door** can close the door at once, without a warning.
- The opener's light stays on afterwards, until its own timer turns it off.
- On a ratgdo32 disco, the button skips the **Closing Delay**: one warning is enough.

## Backup battery

**Opener battery** shows the state of a Security+ 2.0 opener's own backup battery. Openers report a state, not a percentage.

| State | Meaning |
|---|---|
| `Full` | The battery is charged. |
| `Charging` | The battery is recharging, for example after a power cut. Some openers also do this routinely, for about 20 to 45 minutes once or twice a day. |
| `On battery` | The power is out and the opener runs on its battery. |
| `Low battery` | The power is out and the battery is running down. |
| `No battery` | No battery is fitted, or it is so dead that the opener no longer sees it. |
| `Battery connected` | The opener has just found a battery. If it goes back to `No battery` after some minutes, the battery is dead. |
| `Unknown` | The opener has not reported its battery, or sent a state that is not known yet. |

- `Charging` shows at once after a power cut. Otherwise `Charging` and `No battery` show once they have lasted two minutes: some openers top up a full battery for up to about a minute, several times an hour; that leaves the state at `Full`.
- `Full` does not mean that an old battery still works. To check, unplug the opener and open the door with the wall control: it should open, slowly. If the state goes to `Low battery` within seconds although it was `Full`, the battery is worn out.
- To see `On battery` in a power cut, the ratgdo and your WiFi need power of their own.

## ratgdo encoder

The encoder is an add-on that measures the door's travel instead of estimating it from time. Use one of the **+ encoder** configs above, or pick the encoder in the web installer. It plugs into the inputs otherwise used for the dry contact triggers or limit switches, so those are not available with it.

- **Calibration**: open and close the door fully once. **Encoder Calibration Reset** starts over.
- **Security+ 1.0 and 2.0**: mount it on the door's spring pulley so it follows the door and not the opener. **Manually Operated** turns on when the door was moved by hand, and off the next time the opener runs.
- **Dry contact**: it replaces the limit switches. If open and closed are swapped, turn on **Encoder Reverse**.

## ratgdo32 disco extras

- **Vehicle detected, arriving and leaving**, from the distance sensor. Set **Vehicle distance target** to the distance to the parked car. Arriving and leaving are reported around a door movement and stay on for a minute.
- **Parking laser and LED**, which come on by themselves when a vehicle arrives and can also be switched. The beeper sounds once on arrival too.
- **Closing Delay**: wait up to 60 seconds, with the beeper sounding, before ratgdo closes the door.
- **Voltage** of the supply, for example a backup battery.

## Dry contact openers

By default ratgdo drives an opener with a single button, where each press starts, stops or reverses the door. If your opener has separate Open and Close terminals wired to the board's discrete outputs, set:

```yaml
substitutions:
  discrete_controls: "true"
```

## Automation examples

<details>
<summary><b>Keep the door open while someone is in the garage (Home Assistant, Security+ 2.0)</b></summary>

Pauses auto close when motion is seen while it counts down, and lets it run again after 15 quiet minutes. Change the entity IDs to match yours.

```yaml
automation:
  - alias: Pause garage auto close on motion
    triggers:
      - trigger: state
        entity_id: binary_sensor.garage_motion
        to: "on"
    conditions:
      - condition: state
        entity_id: sensor.garage_auto_close_state
        state: Counting
    actions:
      - action: switch.turn_on
        target:
          entity_id: switch.garage_auto_close_hold

  - alias: Resume garage auto close
    triggers:
      - trigger: state
        entity_id: binary_sensor.garage_motion
        to: "off"
        for: "00:15:00"
    conditions:
      - condition: state
        entity_id: switch.garage_auto_close_hold
        state: "on"
    actions:
      - action: switch.turn_off
        target:
          entity_id: switch.garage_auto_close_hold
```

</details>

<details>
<summary><b>Remove paired remotes from the opener (Security+ 2.0)</b></summary>

The `wipe_devices_from_gdo_memory` action clears devices from the opener's memory. They must be paired again to work, and this cannot be undone. `devices_to_wipe` is `remote`, `keypad`, `wall`, `accessory` or `all`. The first part of the action's name is your device's name, which ends in part of its MAC address unless you changed it. Home Assistant lists the exact name under Developer tools > Actions:

```yaml
action: esphome.ratgdo32_1a2b3c_wipe_devices_from_gdo_memory
data:
  devices_to_wipe: remote
```

</details>

## Upgrading an existing config

The board configs need **ESPHome 2026.12.3 or later**. The easiest way to upgrade a config saved earlier is to import it again from the [web installer](https://ratgdo.github.io/esphome-ratgdo/) or copy the current one from the tables above.

- **Security+ on ESP8266 boards** talks to the opener through ESPHome's software UART and needs the `uart:` block from the board config. Before ESPHome 2026.12.3, some wall panels shut off when ratgdo started, and on Security+ 1.0 the board could crash and restart.
- **ESP32 boards** use the ESP-IDF framework, including the ratgdo32 disco.
- **Obstruction pin**: `obst_sleep_low` is deprecated, see [False obstruction events](#false-obstruction-events).

## Building one release or branch

ESPHome builds the newest code on `main`. To stay on one [release](https://github.com/ratgdo/esphome-ratgdo/releases) or to try a branch, set `ratgdo_ref`. In the config ESPHome made when it adopted your ratgdo, add it to the substitutions and use it after the `@`:

```yaml
substitutions:
  ratgdo_ref: vNNNN

packages:
  ratgdo: github://ratgdo/esphome-ratgdo/v32board.yaml@${ratgdo_ref}
```

Keep the board file name and the rest of your config as they are. With a board config you downloaded instead, take the file from that release and change the `ratgdo_ref` in it.

A release after the `@` alone is not enough: everything but the board config would still come from `main`. Releases whose board config has no `ratgdo_ref` are too old for this; they would mix files of the release and of `main`.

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

<details>
<summary><b>Moving from <code>obst_sleep_low</code>, and v2 or v2.5 ESP32 boards</b></summary>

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

</details>

### Obstruction sensors not wired to ratgdo

On Security+ 1.0 and 2.0, the opener also tells ratgdo when something blocks the sensors, so they don't have to be wired to the board. If the wired sensor causes trouble, for example false obstructions or a door that reverses, connect the sensors straight to the opener and turn the pin off:

```yaml
substitutions:
  input_obst_pin: none
```

The **Obstruction** sensor then shows what the opener reports, which can be slower to update. On Security+ 2.0, after the opener loses power, it can show an obstruction with nothing in the way until something breaks the beam once or the door has closed fully. The opener keeps using its sensors either way. Dry contact openers don't report it, so there the sensors need the wire.

### Security+ 1.0 opener with no wall panel

On a Security+ 1.0 opener, ratgdo listens for about 35 seconds after boot for a wall panel before it starts emulating one, so the door, light and lock states arrive late after every restart. If no wall panel is connected, skip that search:

```yaml
ratgdo:
  id: ratgdov25
  emulate_wall_panel: always
```

The `id` must match your existing `ratgdo` component (`id_prefix` in the board config). `emulate_wall_panel` has three values:

- `auto` (default): emulate a wall panel if none is found after boot.
- `always`: start emulating right after boot. Only use this when no wall panel is wired to the opener: with a panel attached, ratgdo and the panel both poll the opener and their messages can collide on the shared wire.
- `never`: never emulate, for an opener that has a wall panel. If the panel is missing or its wiring fails, ratgdo gets no door, light or lock states.

`always` replaces the older `force_emulate: true`, which still works until the end of 2027.

### The door status works, but the opener ignores commands (Security+ 2.0)

ratgdo shows the door, light and wall panel correctly, but Open, Close and Light all do nothing. (If the light works and only the door does not, the messages do reach the opener; open an issue with a log.) Receiving and sending can fail separately, so a correct status does not prove that commands reach the opener. Check these in order:

1. **Firmware for the right board.** The boards use different pins to send, and a wrong one can still receive. For example, a ratgdo32 with the firmware of a v2.5 board with an ESP32 D1 Mini shows every status but sends on a pin that is not connected. The [web installer](https://ratgdo.github.io/esphome-ratgdo/) has pictures of the boards, with the v2.0 and plug-in v2.5 ones under **Older boards**; pick yours there and install its firmware. A D1 Mini lite or Lolin S2 Mini module is not on that page; use its config from the [tables above](#boards).
2. **Short, solid wires.** Connect the ratgdo right next to the opener, with wires ideally under 3 feet (1 m) and no extension or splices, and try again. About 10 feet (3 m) has already caused trouble: one opener ignored every command, and another setup was unreliable, with collisions and lost messages in the log. Both got better with shorter wires. `Collision detected`, `Discard incomplete packet` or `Decode failed` lines that keep coming back in the log are a sign of this.
3. **Power cycle the opener.** Unplug it for 30 seconds, and disconnect its backup battery if it has one.

On an ESP32 board, the [log](#capturing-logs) shows whether a message gets onto the wire at the ratgdo. ratgdo hears its own messages, so every `Sending packet` line should be followed by a `Received packet` line with the same bytes:

- **No such line**: the message most likely never got onto the wire, usually because the firmware is for another board. If the firmware is right, check the wires.
- **Different bytes, or `Discard incomplete packet` instead**: the message got damaged on the wire, by a collision or by the wiring. Check the wires.
- **The same bytes, but no answer from the opener**: the message is on the wire at the ratgdo, but may not reach the opener cleanly. Check the wires.

If none of this helps, open an issue with a log of one Open press.

### Capturing logs

To find a problem we usually need the log from the ratgdo itself, covering the moment it happens. Home Assistant's history and your router's log do not show enough.

**Did the ratgdo crash or restart by itself?** Do not unplug or update it yet. Open its logs in ESPHome Device Builder first: ESPHome shows the [crash report](https://esphome.io/guides/troubleshooting/#automatic-crash-reporting-no-serial-cable-needed) of the previous run there. Without Device Builder, turn on **Subscribe to logs from the device** in the options of the ratgdo's ESPHome integration in Home Assistant, and copy the crash lines from Home Assistant's log. Add the exact firmware version, which we need to read them. If you have neither, continue with the steps below.

1. **Update** to the [newest firmware](https://ratgdo.github.io/esphome-ratgdo/) if you can; the problem may already be fixed.
2. **Set [Log level](#diagnostic-log-level) to Verbose** on the ratgdo's web page (`http://<ratgdo address>/`) or in Home Assistant. Use **Verbose with distance** for vehicle detection problems on the ratgdo32 disco.
3. **Start the [remote logging](https://github.com/ratgdo/remote-logging) script** on a computer in the same network, with the address of your ratgdo. It works over Wi-Fi, no USB cable needed.

   macOS and Linux:

   ```bash
   curl -LO https://raw.githubusercontent.com/ratgdo/remote-logging/main/ratgdo-logger.sh
   bash ratgdo-logger.sh <ratgdo address> ratgdo.log
   ```

   Windows PowerShell:

   ```powershell
   curl.exe -LO https://raw.githubusercontent.com/ratgdo/remote-logging/main/ratgdo-logger.ps1
   powershell -ExecutionPolicy Bypass -File .\ratgdo-logger.ps1 -HostName <ratgdo address> | Tee-Object -Append ratgdo.log
   ```

4. **Make the problem happen**, or wait for it, and write down the time and what you did. Keep logging for about a minute after it, then press Ctrl+C. If the ratgdo restarts, set the log level and start the script again; it adds to the same file.
5. **Attach `ratgdo.log`** to the issue by dragging the file into a comment, with the time and what you did. Issues are public, so look through the file for anything private first.

Other ways to get a log:

- **Problems that happen now and then**: the [Docker version](https://github.com/ratgdo/remote-logging#docker) of the script runs in the background. Check daily that new lines still arrive and restart it if not; it can [go quiet](https://github.com/ratgdo/remote-logging/issues/9) after many hours. `docker logs ratgdo-logger > ratgdo.log` writes the file to attach.
- **Short problems you can repeat**: copy the log from the ratgdo's web page. Security+ 1.0 sends too much for this, so use the script there.
- **ESPHome Device Builder**: open **Logs** on the device.
- **No Wi-Fi connection**: connect the board to a computer over USB and open its log there.

### Diagnostic log level

Each device exposes a **Log level** diagnostic selector in the Web UI and Home Assistant:

- `Normal`: Default runtime logging.
- `Verbose`: Adds protocol packet decoding and door position traces.
- `Verbose with distance` (only with a distance sensor, such as the v3.2 Disco): Also logs each distance reading and the vehicle presence calculation (`pct_in_range` and `Off counter`).

These levels apply to the default `DEBUG` logger level. A build with the logger set to `VERBOSE` or above logs all of these lines whatever the selection.

The selected log level is not saved to flash and resets to `Normal` on reboot.

### Wall panel loses its clock or pairing after an update or restart

This affects the v2.0 boards with an ESP8266 (D1 Mini or D1 Mini lite). Security+ 2.0 wall panels get their power from the same wire ratgdo uses to talk to the opener. While that wire is held low, the panel has no power: it can go dark, its clock can go back to 12:00, and it may need to be paired with the opener again.

- **Updates**: the wire is held low for about 7 seconds while the ESP8266 installs the new firmware. The chip's own startup code drives the pin these boards use (D4) during that time, so ratgdo cannot prevent it. Check the panel after each update.
- **Restarts**: firmware from late December 2026 or later holds the wire low for only a small fraction of a second, down from about 0.2 seconds, so a restart is less likely to reset the panel. The improvement starts with the first restart after you update to it.
- **Home Assistant is down**: ESPHome restarts the device when nothing has been connected to its API for 15 minutes. To turn that off, add this to your config:

  ```yaml
  api:
    reboot_timeout: 0s
  ```

  If your config already has an `api:` section, add only the `reboot_timeout` line to it. The device then no longer restarts by itself to recover a lost Home Assistant connection. It still restarts after 15 minutes without Wi-Fi, which has its own `reboot_timeout` under `wifi:`.

**The fix is a newer board**: the v2.5 and later boards use a different pin, which stays released during updates and restarts with that same firmware. You can [buy one here](https://ratcloud.llc).

To keep your entities and history, unplug the old board and give the new one the same `name`, with `name_add_mac_suffix: false`. When you add it, Home Assistant notices the matching name and offers to [migrate](https://www.home-assistant.io/integrations/esphome/#name-conflict-resolution); choose **Migrate**, not **Overwrite**.

<details>
<summary><b>Converting a v2.0 board to a v2.5 board (not recommended, at your own risk)</b></summary>

**Not recommended, at your own risk.** We recommend a newer board instead. This change works, but it needs soldering on small parts, and a mistake can damage the ratgdo, the wall panel or the opener.

The conversion moves the transmit wire from D4 to D1, the pin the v2.5 boards use, so the board can run the v2.5 firmware.

<img src="static/wiring_diagrams/v2board_to_v25board.svg" width="700" alt="Top view of a ratgdo v2.0 board: the D4 pin of the D1 Mini is disconnected, and a wire joins the D4 end of resistor R3 to pin D1">

1. Unplug the USB power and disconnect all wires from the ratgdo.
2. Find resistor R3, next to the D4 pin. The end nearest the D1 Mini goes to D4, and the other end goes to transistor Q1. Check this with a multimeter: the end you need reads close to 0 ohms to D4.
3. Disconnect the D1 Mini's D4 pin from the ratgdo board, for example by breaking off that pin on the D1 Mini. D4 and D1 must not end up connected to each other.
4. Solder a wire from that end of R3 to pin D1. It can run along the back of the board.
5. Check with the multimeter that R3 is connected to D1, that D4 on the D1 Mini is no longer connected to R3, and that D1 is not shorted to the pins next to it.
6. Before you connect the opener again, install the **v2.5** Security+ 2.0 firmware for your module over USB: [D1 Mini](static/v25board_esp8266_d1_mini.yaml) or [D1 Mini lite](static/v25board_esp8266_d1_mini_lite.yaml). From then on, use only v2.5 firmware on this board. Its name changes to `ratgdov25-...`, but Home Assistant recognizes the board by its MAC address, so your entities and history stay.

</details>

### Wall panel shows the wrong lock state after a light command (Security+ 2.0)

**This is a known limitation that we can't fix right now.** After ratgdo turns the light on or off, a wall panel can show the wrong lock state. For example, you lock the remotes from Home Assistant and the opener locks them, but the panel still shows them as unlocked. Home Assistant shows the right state.

To get the panel back in step, unlock from Home Assistant, then turn the lock on at the wall panel. Some panels may need several long presses. It can happen again after the next light command from ratgdo.

- **Why the earlier fix was reverted**: releases 3519 to 4326 had a fix, but after many light commands the opener could [ignore the next door command](https://github.com/ratgdo/esphome-ratgdo/issues/1301). A door that does not close is worse than a wrong lock light. If you have one of these releases, update.
- **Why we can't fix it now**: a proper fix has to save one more value on the board. With the current ESPHome that could mix up settings that are already saved, so it has to wait at least until ESPHome 2027.1.0.

### Motion sensor never turns on (Security+ 2.0)

Neither the ratgdo nor the garage door opener has a motion sensor of its own; the sensor is in the wall panel. When a motion-detecting Security+ 2.0 wall panel (such as the LiftMaster 880LMW, 881LMW or 886LMW) sees motion, it sends a motion packet so the opener turns on its light, and the ratgdo reports that packet as motion. If the wall panel's motion sensor is turned off, or the wall panel has none, no motion packets are sent and the sensor stays clear.

To fix this, turn the motion sensor on in the wall panel's settings (see its manual). On the 880LMW it is under LIGHT SETTINGS in the Settings menu. Each detection shows as a short pulse of about 3 seconds. Turning the motion sensor on also makes the opener light come on whenever the wall panel detects motion; the motion sensor cannot be used without that.

## Contributing

Bug reports with a log at the `Verbose` log level help the most; see [Capturing logs](#capturing-logs). To work on the code, start with [AGENTS.md](AGENTS.md), which describes the layout, the host tests and the hardware testing every firmware change needs.
