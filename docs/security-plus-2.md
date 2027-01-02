# Security+ 2.0

Back to the [overview](README.md).

The wall control and the opener share one signal wire and take turns. Each message says who sent it and carries a rolling code, a number that goes up so that an old message can't be used again. The messages are scrambled, but there is no secret key, so they can be read.

- [The wires](#the-wires)
- [The message](#the-message)
- [Rolling codes](#rolling-codes)
- [The sender's ID](#the-senders-id)
- [Commands](#commands)
- [Example](#example)
- [Not settled yet](#not-settled-yet)

## The wires

- There are two wires, signal and ground. The signal wire sits at about 12 V when nobody is talking, and a device sends by pulling it low.
- The speed is 9600 baud, with 8 data bits, no parity and 1 stop bit.
- Before each message, the sender holds the wire low for about 1.3 ms and then lets go for about 0.13 ms.
- Only one device can talk at a time, so check that the wire is quiet before sending.
- Leave about 150 ms between messages. The opener can miss ones that come closer together.

## The message

Every message is 19 bytes long:

| Bytes | Content |
| --- | --- |
| 0 to 2 | Always `55 01 00`, which marks the start |
| 3 to 10 | First half of the scrambled content |
| 11 to 18 | Second half of the scrambled content |

[secplus](https://github.com/argilo/secplus) can unscramble a message with `decode_wireline()` and make one with `encode_wireline()`. Unscrambled, it is three numbers:

| Number | Size | What it holds |
| --- | --- | --- |
| `rolling` | 28 bits | The rolling code |
| `fixed` | 40 bits | The sender's ID, and the first digit of the command |
| `data` | 32 bits | The rest of the command, and its values |

A command is a three digit hex number, such as `0x280`. It comes with three values, called `nibble` (0 to 15), `byte1` and `byte2` (0 to 255) here:

| Part | Where it is |
| --- | --- |
| Command, first digit | `fixed`, bits 32 to 35 |
| Command, last two digits | `data`, bits 0 to 7 |
| `nibble` | `data`, bits 8 to 11 |
| Check digit | `data`, bits 12 to 15 |
| `byte1` | `data`, bits 16 to 23 |
| `byte2` | `data`, bits 24 to 31 |
| Sender's ID | The other bits of `fixed` |

The check digit catches damaged messages: the first digit of the command and all eight hex digits of `data`, combined with XOR, give 0. secplus fills it in and checks it.

Some values need both bytes, such as the number of openings. Those are `byte1` × 256 + `byte2`, written as "both bytes" below.

## Rolling codes

- Each sender has its own ID and its own rolling code, which goes up as it sends.
- The opener ignores a sender whose code is lower than the last one it saw from that sender.
- It can also ignore a code that is too far ahead of the last one from that sender. On [one opener](https://github.com/ratgdo/esphome-ratgdo/issues/1301), door commands up to 8 ahead worked, apart from one sent right after a stop, and those 13, 28 and 39 ahead were ignored. The command after each ignored one, with the next code, worked.
- A press of the door button is two messages, a press and a release. A recorded wall control nearly always used the same code for both.
- The opener can send the same message more than once, about 70 ms apart and with the same code. It can also use that code for different messages in a row.

## The sender's ID

The last 12 bits of the ID can change how other devices react. Two endings are known to matter:

- **`0x539`:** a safe choice for door commands. Some openers [didn't accept every close](https://github.com/ratgdo/esphome-ratgdo/pull/92) from other endings.
- **`0x908`:** an ending that wall controls use, and the better choice for light commands. On a LiftMaster 8550, a light command from an ID ending in `0x539` made the wall control [stop showing the right lock state](https://github.com/ratgdo/esphome-ratgdo/pull/1064). ratgdo uses both endings, with a rolling code for each.

## Commands

"To opener" is sent by a wall control or a device acting like one. "From opener" is sent by the opener. Values that aren't listed are 0 or not known to matter. Not every opener has every feature.

### Status

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x080` | Ask for the status | To opener | |
| `0x081` | Status | From opener | See below |
| `0x48b` | Ask for the number of openings | To opener | |
| `0x48c` | Number of openings | From opener | Both bytes |

The opener sends its status when the door moves or stops, and when asked. Some also send it about every 5 minutes. It doesn't send one after a [light command](#light-lock-and-motion), whether it followed the command or not: none came after 64 of them on two openers. Asked 0.3 seconds after the command, one opener answered with the new state each time.

In a status, `nibble` is the door:

| `nibble` | Door |
| --- | --- |
| 0 | About to close [with a warning](#close-with-a-warning). Only sent when asked |
| 1 | Open |
| 2 | Closed |
| 3 | Stopped partway |
| 4 | Opening |
| 5 | Closing |

The rest is in single bits of `byte1` and `byte2`:

| Bit | Meaning when it is set |
| --- | --- |
| `byte1` `0x10` | The opener is running on its battery |
| `byte1` `0x40` | The obstruction beam is **clear** |
| `byte2` `0x01` | Remotes are locked out |
| `byte2` `0x02` | The light is on |
| `byte2` `0x20` | Learn mode is on |

The beam bit can be about 4 seconds late. It can also say blocked with nothing in the way: while the opener runs on its battery, and after it gets its power back, for about 10 to 30 seconds or until the door next closes.

### Door

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x280` | Door button | To opener | `nibble`: 0 close, 1 open, 2 toggle, 3 stop<br>`byte1`: 1 pressed, 0 released<br>`byte2`: 1, or 0 to close [with a warning](#close-with-a-warning) |
| `0x284` | The motor started | From opener | |

Some openers ignore a close when no obstruction sensors are connected, and some ignore a stop while the door closes. One was seen ignoring a close while the door opened.

For the door button, one opener ignored `nibble` 4 and 8. It closed as usual with one other bit of `byte1` set as well.

#### Close with a warning

To close with a warning, send `0x280` with `nibble` 0 and `byte2` 0, in both the press and the release. The opener then flashes its light and beeps by itself. It reports the door closing about 9 seconds after the press, instead of about 1 second. Both times were measured on two openers; what follows was seen on one.

- The opener doesn't say that the warning started. When asked for its status, it answered with `nibble` 0, and the light bit followed the flashing. Asking didn't disturb the warning. The opener kept beeping until the door was closed. The light stays on afterwards, also when it was off before.
- Stop, open, toggle and a second close (with `byte2` 1) each ended the warning of an open door when the opener got them, and the door stayed open. The opener then sent a status with `nibble` 1 after about 1.2 seconds. So don't send a close again while the warning runs; ratgdo leaves it out. Whether a wall control or the obstruction beam ends it is [not known yet](#not-settled-yet).
- A door that was stopped partway got the warning too. When the door was closed already, nothing happened (tried once).
- Only `0x01` in `byte2` seems to matter: without it the opener warned first, with it the door closed at once. The other bits changed nothing, each tried once.

### Light, lock and motion

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x281` | Light | To opener | `nibble`: 0 off, 1 on, 2 toggle |
| `0x18c` | Lock out remotes | To opener | `nibble`: 0 unlock, 1 lock, 2 toggle |
| `0x285` | A wall control saw motion | To opener | |

### Obstruction beam

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x084` | The beam changed | From opener | `byte2`: `0x08` when it breaks, `0x01` once it has been broken for about 4 seconds, both (`0x09`) if it breaks again then, 0 when it clears |
| `0x085` | Follows `0x084` | From opener | `byte2`: `0x20` if the opener refused to close because the beam was blocked. It stays set until the door has closed |

When the opener refuses a close, it can send `0x084` with 0 while the beam is still blocked, followed by `0x08` and `0x01` again. Some openers send 0 in `0x084` both when the beam breaks and when it clears.

### Backup battery

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x09c` | Ask for the battery state | To opener | `nibble`: 5 |
| `0x09d` | Battery state | From opener | `byte1`, see below |

The opener also sends the battery state by itself when it changes.

| `byte1` | Battery |
| --- | --- |
| `0x01` | None, or a dead one |
| `0x02` | Just connected |
| `0x03` | In use, and running low |
| `0x04` | In use |
| `0x05` | The power just went out; `0x04` or `0x03` can follow about 1 to 2 seconds later |
| `0x06` | Charging |
| `0x07` | Charging just started, after the opener restarted or a battery was connected |
| `0x08` | Full |

Full doesn't mean the battery is still good: one that was too worn out to open the door said full until the power went out.

### Auto close

This is the timer that closes the door by itself, also called timer to close or TTC. Wall controls send these commands with `nibble` 1.

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x0a0` | Ask for the state | Both ways | |
| `0x0a1` | State | Both ways | `byte1`, see below |
| `0x400` | Ask for the time limit | To opener | |
| `0x401` | Time limit | From opener | Seconds, both bytes |
| `0x402` | Set the time limit | To opener | Seconds, both bytes |
| `0x408` | Hold or turn off | To opener | `byte1`: 4 turns hold on or off, 5 turns auto close off |
| `0x409` | Ask for the time left | To opener | |
| `0x40a` | Time left | From opener | Seconds, both bytes |

While it counts down, the opener sends the time left about once a minute.

| `0x0a1` `byte1` | State |
| --- | --- |
| `0x01` | Not a state, but a wall control's answer to the opener |
| `0x02` | Counting down |
| `0x09` | Off |
| `0x0a` | On hold |
| `0x0b` | About to close: the lights flash and the opener beeps |
| `0x0c` | On, not counting |
| `0x0d` | On, but can't run: the beam is blocked, the power is out, or the opener just restarted |
| `0x0e` | Off, and couldn't run either, for the same reasons |

When the beam is blocked for about 4 seconds, `0x0d` or `0x0e` comes together with the `0x084` that has `byte2` `0x01`. A normal state follows when the beam clears: `0x02` or `0x0c` with auto close on, `0x09` with it off. gdolib reads `0x0e` as a blocked beam and `0x09` as a clear one, which only works while auto close is off.

The opener sends `0x0a0` itself when the countdown starts, and may send it again about 10 seconds before it ends, to check that a wall control is there. Answer each one with `0x0a1` and `byte1` `0x01`. If none is answered, it turns auto close off when the countdown ends and doesn't close the door.

A [close with a warning](#close-with-a-warning) can look like a countdown. With auto close on, one opener sent `0x40a` with the full time limit and `0x0a0` at the press, then `0x0a1` with `byte1` `0x0c` about 1 second before it reported the door closing. It didn't send `0x0b`.

### Paired devices

| Command | Meaning | Direction | Values |
| --- | --- | --- | --- |
| `0x181` | Learn mode | To opener | `nibble`: 1 turns it on, 0 turns it off. The learn button on a wall control sends 0 first, then 1 |
| `0x307` | Ask how many are paired | To opener | `nibble`: 0 all, 1 remotes, 2 keypads, 3 wall controls, 4 accessories |
| `0x308` | How many are paired | From opener | `nibble`: as in `0x307`<br>`byte2`: how many |
| `0x30d` | **Erase** paired devices | To opener | `nibble`: 0 remotes, 1 keypads, 2 wall controls, 3 accessories |

The numbers in `0x30d` are one lower than in `0x307`, so 0 erases the remotes. No command is known that erases everything at once.

The count of wall controls may include other devices on the wires, such as a ratgdo. One opener with a single known wall control and a ratgdo reports 2. But another opener's count [didn't change](https://github.com/ratgdo/esphome-ratgdo/pull/1064) when it got messages from a new ID, so this isn't settled.

## Example

Someone presses open on the wall control, and the opener reports that the door is opening. The IDs and rolling codes are made up.

| | Sender | Command | Values |
| --- | --- | --- | --- |
| 1 | Wall control | `0x280` door button | `nibble` 1 (open), `byte1` 1 (pressed), `byte2` 1 |
| 2 | Wall control | `0x280` door button | `nibble` 1 (open), `byte1` 0 (released), `byte2` 1 |
| 3 | Opener | `0x081` status | `nibble` 4 (opening), `byte1` `0x60` (beam clear, and a bit that is always set), `byte2` `0x02` (light on) |

On the wires, and unscrambled:

```text
1: 55 01 00 82 1D 67 90 ED 64 92 5C A1 14 49 61 B2 AB E4 97
   rolling=0000100 fixed=0212345908 data=0101b180

2: 55 01 00 82 1D 67 90 ED 64 92 58 A1 14 49 61 B2 AB A4 97
   rolling=0000100 fixed=0212345908 data=0100a180

3: 55 01 00 25 3D F7 FD CD BF 5B 0C 55 1B BF FF 7B 72 EB A8
   rolling=0002000 fixed=00abcdef01 data=02609481
```

Reading `data` in the first one from left to right: `01` is `byte2`, `01` is `byte1`, `b` is the check digit, `1` is `nibble`, and `80` is the end of the command. The `2` near the start of `fixed` is its first digit, which makes `0x280`.

## Not settled yet

- **The close warning:** whether a wall control or the obstruction beam ends [the warning](#close-with-a-warning), and what the opener then reports, hasn't been tried. What a status says during the warning of auto close isn't known either.
- **`0x391`, `0x392` and `0x393`:** these have been seen, `0x392` from a wall control, but what they do isn't known. ratgdo calls the last two a ping and its reply; secplus calls them part of learning.
- **Other bits in a status:** `byte1` `0x20` was set in every status recorded so far, but what it means isn't known. Neither are `byte2` `0x04` and `0x10`.
- **The release of a door press:** some European openers ignore door commands. One idea is that they want a new rolling code for the release, see [#703](https://github.com/ratgdo/esphome-ratgdo/issues/703).

The sources are in the [overview](README.md#sources).
