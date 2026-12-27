# Chamberlain and LiftMaster opener protocols

How an opener talks to the control on the wall, for anyone building something that connects to those wires. These pages are about the wires, not about ratgdo. To set up a ratgdo, or to find out which protocol an opener uses, start with the [main README](../README.md#getting-started).

The manufacturers don't publish these protocols. What is known comes from people who studied real openers, see [Sources](#sources).

## The protocols

- [Security+ 3.0](security-plus-3.md)
- [Security+ 2.0](security-plus-2.md)
- [Security+ 1.0](security-plus-1.md)
- [Dry contact](dry-contact.md)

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

## Wires and radio are different

Remotes use radio, and these pages don't cover that. The names are the same, but the messages are not: a rolling code is used by Security+ 1.0 remotes, for example, but not on the Security+ 1.0 wires. The [secplus README](https://github.com/argilo/secplus#protocol-details) explains the radio side.

## Sources

- [secplus](https://github.com/argilo/secplus) by Clayton Smith: reads and writes Security+ messages.
- [secplus issue #5](https://github.com/argilo/secplus/issues/5): where Paul Wieland and Clayton Smith worked out the Security+ 2.0 wires.
- [gdolib](https://github.com/konnected-io/gdolib) by Konnected: Security+ 1.0 and 2.0 for the ESP32.
- [HomeKit ratgdo](https://github.com/ratgdo/homekit-ratgdo32): other firmware for the ratgdo, with notes on the Security+ 1.0 wall controls.
- [ratgdo](https://github.com/ratgdo/esphome-ratgdo): this project.
