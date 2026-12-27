# Security+ 1.0

Back to the [overview](README.md).

The wall control keeps asking the opener for its state, and the opener answers. If nothing asks, the opener says nothing. There is no command for "open" or "close", only one for the door button, so a device has to know what the door is doing before it presses it.

- [The wires](#the-wires)
- [The messages](#the-messages)
- [Questions and answers](#questions-and-answers)
- [Buttons](#buttons)
- [Wall controls](#wall-controls)
- [Example](#example)
- [Not settled yet](#not-settled-yet)

## The wires

- There are two wires, signal and ground. A device sends by pulling the signal wire low, and digital wall controls also get their power from it.
- The speed is 1200 baud, with 8 data bits, even parity and 1 stop bit. One byte takes about 9 ms.
- Everything shares the one signal wire, so a device also reads back what it sends.
- Only one device can talk at a time, so check that the wire is quiet before sending, and don't send between a question and its answer.
- Never leave the wire pulled low. Many of these openers also work with a plain push button, so that may count as a press and move the door.

## The messages

There are two kinds:

- **A question** is one byte, and the opener answers with one byte. The answer starts almost immediately, so both together take about 20 ms.
- **A button** is one byte, and the opener doesn't answer it.

Nothing is scrambled, and there is no rolling code or sender's ID. The only check for damage is the parity bit, so wrong bytes do get through. It's safer to wait for the same answer twice before believing it.

## Questions and answers

| Question | Asks for |
| --- | --- |
| `0x38` | The door |
| `0x39` | The obstruction beam |
| `0x3A` | The light and the lock |

### Door

The last three bits of the answer to `0x38` are the door:

| Last three bits | Door | Answers seen |
| --- | --- | --- |
| `000` (0) | Stopped while it was closing, or a close refused because of the beam | `0x00`, `0x80`, and `0x30`, which is [also a button](#not-settled-yet) |
| `001` (1) | Opening | `0x01`, `0x11` |
| `010` (2) | Open | `0x52`, `0x12`, `0x02` |
| `100` (4) | Closing | `0x04`, `0x14`, `0x44` |
| `101` (5) | Closed | `0x55` |
| `110` (6) | Stopped while it was opening | `0x06` |

The difference between the two stopped answers fits every recording that shows which way the door was moving, but those come from only a few openers.

What the other bits mean isn't known, and they can change from one move to the next on the same opener.

There are two known exceptions, both from [one issue](https://github.com/ratgdo/esphome-ratgdo/issues/582): some openers mostly answer `0x51` or `0xB1` while the door is closed, although the last three bits say opening. In between they sometimes answer `0x55` or `0xB5`, which say closed. ratgdo reads `0x51` and `0xB1` as closed. For `0xB1` that is inferred, not confirmed by its owner: in a log of 27 minutes the door never moves, and the only other answer is `0xB5`. What that opener answers while the door opens is not known.

### Obstruction beam

| Answer to `0x39` | Beam |
| --- | --- |
| `0x00` | Clear |
| `0x04` | It just broke or just cleared |
| `0x01` | Blocked |
| `0x02` | Not clear either. One opener [sent it all the time](https://github.com/ratgdo/esphome-ratgdo/issues/128) while its sensor was wired wrong |

Only `0x00` means clear.

After a short break, one opener kept answering `0x04` [for about 10 seconds](https://github.com/ratgdo/esphome-ratgdo/issues/99).

### Light and lock

| Bit in the answer to `0x3A` | Meaning when it is set |
| --- | --- |
| `0x04` | The light is on |
| `0x08` | Remotes are **not** locked out |

| Usual answer | Light off | Light on |
| --- | --- | --- |
| Remotes allowed | `0x58` | `0x5C` |
| Remotes locked out | `0x50` | `0x54` |

The other bits can differ here too: `0x49`, `0x4D`, `0x59` and `0x1C` have been recorded. Test the two bits instead of comparing the whole byte.

After a press, the answer can show the old state for about a second.

## Buttons

| Button | Pressed | Released |
| --- | --- | --- |
| Door | `0x30` | `0x31` |
| Light | `0x32` | `0x33` |
| Lock out remotes | `0x34` | `0x35` |

A digital wall control sends these by itself when someone presses a button. Plain push buttons and remotes send no message on the wires, so what they do only shows up in the opener's next answers.

Every press needs its release before the next press. Otherwise the opener can take two presses for one long one. ratgdo sends the door's release 0.5 seconds after the press, and the light's after 0.25 and again after 0.5 seconds.

**Door:** what a press does depends on the door:

| Door | What a press does |
| --- | --- |
| Closed | Opens it |
| Open | Closes it |
| Opening | Stops it |
| Closing | Stops it or sends it back up, depending on the opener |
| Stopped partway | Usually sends it the other way from its last move |

**Light:** send the release at least twice, as wall controls do. After a single one, some openers [change the light back](https://github.com/ratgdo/esphome-ratgdo/pull/647) 1 to 2 seconds later.

**Lock:** each press changes it, so check the state first.

**Motion:** there is no message for it. A wall control that sees motion presses the light button, so the two look the same.

## Wall controls

**The 889LM** asks `0x38`, `0x3A`, `0x39`, `0x3A`, one about every 250 ms, and starts over. When it starts, it first sends the releases of all three buttons a few times. After a power cut it can take from 30 seconds to a few minutes to start.

**Some other digital ones,** such as the 398LM, ask a different set about every 1.3 seconds. The answers here are from one opener with a Craftsman one:

| Question | Answer |
| --- | --- |
| `0x37` | `0x02`, with the door open or closed |
| `0x40` | `0x80` while the motor runs, `0x00` when it doesn't |
| `0x53` | `0x20` |
| `0x3A` | The light and the lock, as above |
| `0x39` | The beam, as above |

None of these say whether the door is open or closed. A device can add its own `0x38` now and then, but not every opener answers it then. [One](https://github.com/ratgdo/esphome-ratgdo/issues/723) never did, and the wires went quiet for about 4 seconds after each try.

**Plain push buttons** ask nothing. With one of those, or with nothing on the wall, a device has to ask the questions itself.

Only one device should ask the whole set over and over. When two did, their messages collided, and [doors were reported moving by themselves](https://github.com/ratgdo/esphome-ratgdo/issues/311).

## Example

Someone presses the door button while the door is closed. This is put together from recorded answers of different openers, and the questions that change nothing are left out.

| Bytes | Meaning |
| --- | --- |
| `38 55` | Door? Closed |
| `3A 58` | Light and lock? Light off, remotes allowed |
| `39 00` | Beam? Clear |
| `30` | Door button pressed |
| `31` | Door button released |
| `38 01` | Door? Opening |
| `3A 5C` | Light and lock? Light on, remotes allowed |
| `38 52` | Door? Open |

Reading `0x52` as bits gives `0101 0010`. The last three are `010`, which is open.

## Not settled yet

- **The other bits in the door's answer,** and why some openers answer `0x51` or `0xB1` when closed.
- **`0x37` and `0x53`:** what they ask for. The answers differ by opener: `0x02`, `0x06` and `0x08` were recorded for `0x37`, and one opener didn't answer it. For `0x53` they were `0x20`, `0x21` and `0x01`. An 889LM also sends `0x53` when it powers up.
- **An answer that looks like a button:** gdolib has a recording of an opener that answered `0x38` with `0x30` (stopped) when it refused to close. That is the same byte as a press of the door button.
- **The light button on older wall controls that aren't digital,** such as the 78LM: how it signals the opener.
- **How long to hold the lock button:** some software waits 3.5 seconds before the release and some sends it right away.

The sources are in the [overview](README.md#sources).
