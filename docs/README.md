# Chamberlain and LiftMaster opener protocols

How an opener talks to the control on the wall, for anyone building something that connects to those wires. This page is about the wires, not about ratgdo. To set up a ratgdo, start with the [main README](../README.md).

The manufacturers don't publish these protocols. What is known comes from people who studied real openers, see [Sources](#sources).

## Which one does an opener use?

On Chamberlain and LiftMaster openers, and others made by the same company, such as many from Craftsman, look at the learn button:

| Learn button | Protocol |
| --- | --- |
| White | Security+ 3.0 |
| Yellow, round | Security+ 2.0 |
| Purple, brown, orange or red | Security+ 1.0 |
| Other brands | Usually dry contact |

**A yellow button doesn't always mean Security+ 2.0 on the wires.** Some openers use it only for the remotes, which work by radio:

- The jackshaft (wall mounted) garage openers 8500/RJ020 and 8500C/RJ020C use Security+ 1.0 on the wires. The 8500W uses 2.0.
- Gate openers can work with Security+ 2.0 remotes, but most are wired as dry contact. The LiftMaster HDSW24UL and [LA400](https://ratcloud.llc/pages/wiring) are examples.

## How they compare

| | Security+ 2.0 | Security+ 1.0 | Dry contact |
| --- | --- | --- | --- |
| What is on the wires | Messages of 19 bytes | Messages of 1 or 2 bytes | No messages, the wires are only connected for a moment |
| Speed | 9600 baud, no parity | 1200 baud, even parity | None |
| Rolling code | Yes | No | No |
| Door commands | Open, close, stop and toggle | Toggle only | Toggle, and on some openers separate open and close |
| Tells you what the door is doing | Yes, by itself when something changes | Yes, but only when asked | Only fully open or fully closed, with extra wiring |

"Toggle" is one button that starts, stops or reverses the door, depending on what it was doing.

What a ratgdo can do with each one is in the [main README](../README.md#what-you-get-in-home-assistant).

### Security+ 3.0

Not documented here, and ratgdo doesn't support it. The wall button talks to the opener over encrypted Bluetooth, and its wires seem to be only for power. See [#492](https://github.com/ratgdo/esphome-ratgdo/issues/492).

### Security+ 2.0

The wall control and the opener share one signal wire and take turns. Each message says who sent it and carries a rolling code, a number that goes up so that an old message can't be used again. The messages are scrambled, but there is no secret key, so they can be read.

### Security+ 1.0

The wall control keeps asking the opener for its state, and the opener answers. If nothing asks, the opener says nothing. There is no command for "open" or "close", so a device has to know what the door is doing before it presses the button. Motion at the wall control looks the same as a press of its light button.

### Dry contact

This isn't really a protocol. Connecting two wires for a moment is the same as pressing a button. The button wires don't report anything back. Knowing where the door is takes extra wiring, either switches on the door or outputs that some openers have, and those usually only show fully open and fully closed. With only a closed switch, "open" can mean anything from slightly open to fully open. Some openers, often gate openers, also have separate terminals for open and close.

## Wires and radio are different

Remotes use radio, and this page doesn't cover that. The names are the same, but the messages are not: a rolling code is used by Security+ 1.0 remotes, for example, but not on the Security+ 1.0 wires. The [secplus README](https://github.com/argilo/secplus#protocol-details) explains the radio side.

## Sources

- [secplus](https://github.com/argilo/secplus) by Clayton Smith: reads and writes Security+ messages.
- [secplus issue #5](https://github.com/argilo/secplus/issues/5): where Paul Wieland and Clayton Smith worked out the Security+ 2.0 wires.
- [gdolib](https://github.com/konnected-io/gdolib) by Konnected: Security+ 1.0 and 2.0 for the ESP32.
- [ratgdo](https://github.com/ratgdo/esphome-ratgdo): this project.
