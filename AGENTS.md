# Notes for LLM contributors

## Rule zero: prove it works before opening the PR

**Your job is to deliver code that is proven to work.** If you
have not proven the change works, it is not time to open the PR
yet. "It compiles", "ruff passes", and "the diff looks right"
are not proof. Proof is: the relevant tests run locally and
pass, the new behaviour is exercised by a test you added or
extended where one is possible, and any user-visible path you
touched has been executed end-to-end.

This is a firmware project that ships to real hardware
controlling real garage doors. **Before testing on a board, load
the `hardware-test` skill in
[`.agents/skills/hardware-test`](.agents/skills/hardware-test/SKILL.md)**:
it covers building the PR's code, a spare ESP8266 with a fake door
encoder and obstruction beam, driving a real door safely, the
proven test cases and how to report results on the PR.

The bar for "it works" is correspondingly high:

- **Every PR that changes firmware must be tested on a real
  ratgdo board by a human before it leaves draft.** No
  exceptions. The agent itself almost certainly cannot do
  this; the operator running the agent must. See
  _Pull request rules → Open the PR as a draft_ below.
- Firmware is anything that changes the built binary: the
  component's C++ and Python codegen, and the board and base
  YAMLs. A PR that changes none of it (only tests, docs, CI,
  helper scripts or agent skills) has nothing to flash. Its
  proof is the host test suite, and its Testing section says
  "No firmware change, nothing to flash" instead of reporting a
  board test.
- Python codegen changes (under `components/ratgdo/`) must
  `esphome config <yaml>` cleanly for every affected board YAML,
  not just one. Schema mistakes only surface during config
  validation of a specific platform.
- C++ behavioural changes must be flashed to a real board and
  the affected path exercised end-to-end (open, close, stop,
  obstruction, learn, lock, whatever you touched) before the
  PR leaves draft. The opener protocol is timing-sensitive and
  "looks right" failure modes are common; a misbehaving change
  here can leave a user's garage door stuck open or refusing
  to close.
- If you the agent cannot flash hardware in your environment,
  say so explicitly in the PR body. State plainly that the
  change is unverified on hardware and is waiting on the
  operator to flash and exercise it. Do not imply coverage you
  did not actually achieve.

Opening a PR that turns out not to work wastes the reviewer's
time and is the single fastest way to lose trust on this repo.

The rest of this document covers how to dress up that proven
change for review. None of it matters if rule zero is not met.

---

Read this before opening a pull request against
`ratgdo/esphome-ratgdo`. This file is the short orientation for
agents; the user-facing README is [README.md](README.md).

## What this project is

`esphome-ratgdo` is the ESPHome external component for the
[ratgdo](https://ratcloud.llc) family of WiFi control boards
for residential garage door openers (Chamberlain / LiftMaster
Security+ 1.0 and 2.0, plus dry-contact for other brands). It
is consumed via ESPHome's `external_components:` mechanism — it
is not a standalone firmware. Users pick one of the board YAMLs
at the repo root, run it through ESPHome, and flash the
resulting binary.

The component itself is a mix of Python (ESPHome codegen and
config validation) and C++ (runtime, protocol state machines,
peripheral drivers). Both halves ship in the same PR for any
user-visible change.

Useful entry points:

| Path                                            | What                                                                                |
| ----------------------------------------------- | ----------------------------------------------------------------------------------- |
| `components/ratgdo/__init__.py`                 | top-level Python codegen, schema, which observables have a subscriber               |
| `components/ratgdo/ratgdo.{h,cpp}`              | `RATGDOComponent` — the main runtime class                                          |
| `components/ratgdo/door_control{,_impl}.h`      | door commands and door state, split from `RATGDOComponent` for unit tests           |
| `components/ratgdo/door_control.cpp`            | compiles `DoorControl`, `DoorEncoder` and the protocols' code they call (their `_impl.h` files) once, for `RATGDOComponent` |
| `components/ratgdo/door_encoder{,_impl}.h`      | `DoorEncoder`, the base of `DoorControl`: what the encoder shows of the door (motion, stops, manual operation), the saved calibration, and the questions `DoorControl` asks on every board, with the answers of one without an encoder; compiled with DoorControl by `door_control.cpp` |
| `components/ratgdo/encoder_tracker.h`           | `EncoderTracker`: the encoder's count, learned ends, direction and step times, and what follows from them (motion, position, how long to wait for a stop, whether ratgdo sent it); held by value in `HubEncoder`. `RATGDOEncoderSettings`: what of it is saved |
| `components/ratgdo/encoder_input.{h,cpp}`       | `EncoderInput`: the encoder's pins, their interrupt with the quadrature decoder, and the steps `loop()` takes every 100 ms; compiled only with an encoder, and by the unit tests against stand-in pins |
| `components/ratgdo/obstruction_input.{h,cpp}`   | `ObstructionInput`: the obstruction sensor's pin, the interrupt that counts its pulses and, on dry contact, times the gaps between them, and when each check is due and whether the sensor has been awake for long enough; held by value in `RATGDOComponent`, which passes each check to `DoorControl`; the unit tests build it against a stand-in pin |
| `components/ratgdo/hub_encoder.h`             | `HubEncoder`: the encoder's members of the hub, a base of `RATGDOComponent` and of the tests' `FakeHost`; on a board without an encoder only where the move under way began, for the estimated position |
| `components/ratgdo/hub_vehicle.{h,cpp}`         | `HubVehicle`: the vehicle sensors, a base of `RATGDOComponent`: whether a car is within the target distance of the distance sensor, and whether it arrives or leaves; empty, and its `.cpp` left out, without a vehicle sensor configured |
| `components/ratgdo/hub_secplus2.{h,cpp}`       | `HubSecplus2`: the values only Security+ 2.0 reports (openings, paired devices, learn, auto close, battery, light button, close refused) and what stores them, and `for_each_paired_count()`: which value holds the count of each kind of paired device; a base of `RATGDOComponent` and of the tests' `FakeHost`; empty, and its `.cpp` left out, on the other protocols |
| `components/ratgdo/door_protocol.h`             | `DoorProtocolContract`: the hooks and flags `DoorControl` asks of every protocol, checked at compile time |
| `components/ratgdo/hook_bases.h`                | the empty answers to the DoorControl hooks of a feature more than one protocol class does without, in bases a class names |
| `components/ratgdo/secplus_door.h`              | DoorControl hooks Security+ 1.0 and 2.0 answer alike and the last door press sent, inherited by both door classes |
| `components/ratgdo/secplus_encoder{,_impl}.h`   | `SecplusEncoderHooks`: the encoder direction both Security+ versions learn from the opener's reports, nothing on a board without an encoder; the `_impl.h` compiled with DoorControl by `door_control.cpp` |
| `components/ratgdo/secplus2_encoder.h`          | `Secplus2Encoder`: what Security+ 2.0 asks the encoder about the closed end, and the answers without one |
| `components/ratgdo/secplus1.{h,cpp}`            | Security+ 1.0 protocol state machine                                                |
| `components/ratgdo/secplus1_door{,_impl}.h`     | Security+ 1.0 toggle sequences and their use of `DoorPressSent`, the light and the lock, and what the opener's packets say, split from `Secplus1` for unit tests |
| `components/ratgdo/secplus1_button.h`           | `ButtonPresses`: ratgdo's presses of the light or the lock button on Security+ 1.0, from the command until the opener's status can be trusted again; `Secplus1Door` holds one for each |
| `components/ratgdo/beam_rule.h`                 | `beam_rules_out()`: the presses a blocked beam rules out, for Security+ 1.0 and dry contact |
| `components/ratgdo/secplus1_obstruction_impl.h` | Security+ 1.0 obstruction sources (the beam pin and the opener's answer to the wall panel's poll, shown together); compiled with DoorControl by `door_control.cpp` |
| `components/ratgdo/secplus1_panel{,_impl}.h`    | `Secplus1Panel`: the search for a wall panel after boot and the panel ratgdo emulates without one, split from `Secplus1` for unit tests |
| `components/ratgdo/secplus1_receive{,_impl}.h`  | Security+ 1.0 packet reader (one and two byte packets, junk, the ESP8266's echoes), split from `Secplus1` for unit tests |
| `components/ratgdo/secplus1_transmit{,_impl}.h` | Security+ 1.0 transmit queue (press/release pairing, sending order), split from `Secplus1` for unit tests |
| `components/ratgdo/secplus2.{h,cpp}`            | Security+ 2.0 protocol state machine                                                |
| `components/ratgdo/secplus2_door{,_impl}.h`     | Security+ 2.0 commands (door, light, lock, learn, paired devices), which door press goes out, the sync, and what the opener's packets say (beam and battery too), split from `Secplus2` for unit tests |
| `components/ratgdo/secplus2_command{,_queue,_queue_impl}.h` | Security+ 2.0 `Command`, as it goes over the wire, and its types; `CommandQueue`: those waiting to go out, the door's first, and which one a newer one replaces |
| `components/ratgdo/secplus_press.h`             | `DoorPressSent`: the last door press sent, where it sends the door and whether a report answered it; held by `SecplusSharedHooks` (`secplus_door.h`) for both Security+ versions |
| `components/ratgdo/secplus2_press_impl.h`       | Security+ 2.0's use of `DoorPressSent` (the press going out, and the hooks that ask about it), whether the door was seen leaving CLOSED, and the status read when the report of a move may be lost; compiled with DoorControl by `door_control.cpp` |
| `components/ratgdo/secplus2_transmit{,_impl}.h` | Security+ 2.0 sending (the command queue, the gap between packets, a press and its release, a busy line), the base of `Secplus2Door` |
| `components/ratgdo/secplus2_receive{,_impl}.h`  | Security+ 2.0 packet reader (the sync sequence, partial packets), split from `Secplus2` for unit tests |
| `components/ratgdo/secplus2_ttc{,_impl}.h`      | Security+ 2.0 auto close (TTC): hold and limit requests, the sync's TTC queries and the answer to the opener's check, split from `Secplus2` for unit tests |
| `components/ratgdo/ttc_limit_options.{h,cpp}`   | the options of the auto close time select, from `TTC_LIMIT_MINUTES` in `__init__.py`; Security+ 2.0 only |
| `components/ratgdo/dry_contact.{h,cpp}`         | dry-contact (non-Sec+) implementation: its pins, and the sync after boot, from the encoder or the limit switches |
| `components/ratgdo/dry_contact_door{,_impl}.h`  | dry contact wall button and button pulses, split from `DryContact` for unit tests |
| `components/ratgdo/beam_breaks{,_impl}.h`       | `BeamBreaks`: the pulse rate learned for dry contact's obstruction sensor, the gaps between pulses long enough to be a beam break, and whether the opener reversed the door for one; held by value in `DryContactDoor`, its fields are private; the `_impl.h` compiled with it by `dry_contact.cpp` |
| `components/ratgdo/short_time.h`                | `ShortTime`: when something happened, in 16 bits of `millis()`, for an age looked at before it wraps after 65 s |
| `components/ratgdo/dry_contact_presses_impl.h`  | dry contact presses on every board: the press going out, presses a blocked beam rules out, the wall button's press and the opener's reversal; compiled with DoorControl by `door_control.cpp` |
| `components/ratgdo/dry_contact_switches{,_impl}.h` | `DryContactSwitches`: what dry contact knows of the door without an encoder, from the limit switches (their sensors, the read after boot and which end they last showed are kept here) and the presses sent (multi-press Open and Close, a press that would reverse the door); a base of `DryContactDoor`, its `_impl.h` compiled with DoorControl by `door_control.cpp` |
| `components/ratgdo/dry_contact_encoder{,_impl}.h` | `DryContactEncoder`: the same functions for a board with an encoder, with the correction of a door that goes the wrong way |
| `components/ratgdo/ratgdo_uart.h`               | includes the UART driver of the board's chip; the Security+ 2.0 preamble times both drivers use |
| `components/ratgdo/secplus_uart.h`             | `SecplusUart`: the UART driver both Security+ classes hold, and on ESP8266 the `uart:` block it gets; a base of `Secplus1` and `Secplus2` |
| `components/ratgdo/ratgdo_uart_esp32.{h,cpp}`   | ESP-IDF UART + RMT driver (replaces Arduino SoftwareSerial on ESP32)                |
| `components/ratgdo/ratgdo_uart_esp8266.h`       | ESP8266 wrapper over ESPHome's software UART (`uart:` block in the board YAML)      |
| `components/ratgdo/line_release_esp8266.{h,cpp}` | `LineRelease`: releases the opener's line when an ESP8266 hangs while sending a Security+ 1.0 byte or during a dry contact press, with timer1's non-maskable interrupt; compiled only there |
| `components/ratgdo/observable.{h,cpp}`          | `SingleObservable`: a hub value and the generated function that gets its changes from the main loop |
| `components/ratgdo/publishers.h`                | declares the functions the generated code defines and the hub calls: one per hub value, and the entities' setup and config dump |
| `components/ratgdo/ratgdo_state.h`             | the enums and small structs of the hub's values (door, light, lock, auto close, battery), the door actions and the command waiting for the door to stop (`DoorPending`) |
| `components/ratgdo/scheduler_ids.h`             | the IDs of the hub's timeouts and intervals, which the protocols and the vehicle sensors use too |
| `components/ratgdo/macros.h`                    | `ENUM` and `ENUM_SPARSE`: an enum with its conversion from a number and its names for the log |
| `components/ratgdo/common.h`                    | the `ratgdo` log level, set at runtime, and the log macros that check it            |
| `components/ratgdo/{binary_sensor,button,cover,light,lock,number,output,select,sensor,switch,text_sensor}/` | per-platform Python, and C++ glue for all but `binary_sensor` and `button` |
| `base{,_secplusv1,_drycontact}.yaml`, `base{,_secplusv1,_drycontact}_enc.yaml` | shared YAML fragments included by board configs, `_enc` for a board with an encoder |
| `v*board*.yaml`, `v25iboard*.yaml`, `v32*.yaml` | per-board top-level configs; the build matrix in CI enumerates these                |
| `static/`                                       | Web Installer assets (HTML, images) and the per-board YAMLs; those at the repo root are symlinks to them |
| `scripts/update_refs_for_ci.py`                 | rewrites the board YAMLs' refs to this repository to local paths during CI builds  |
| `scripts/set_release_version.py`                | puts the release number into the board YAMLs for the web installer's firmware (main branch builds only) |
| `scripts/release_notes.py`                      | writes each release's notes from the pull requests merged since the last one; the PR's label or the files it changed pick the section |
| `scripts/label_pull_request.py`                 | labels a PR with the type of change ticked in its description (`.github/workflows/pr-type-label.yml`) |
| `scripts/reconfirm_issues.py`                   | asks whether quiet issues still happen, then closes them (`.github/workflows/reconfirm-issues.yml`) |
| `scripts/clang_tidy.py`                         | runs clang-tidy on the component as one board's finished build compiles it; CI runs it for a board of each protocol, with and without an encoder |
| `scripts/firmware_size_comment.py`              | writes the comment on a PR with its change in flash and RAM (`.github/workflows/firmware-size-comment.yml`) |
| `scripts/esphome_lint.py`                       | runs ESPHome's own code rules (`script/ci-custom.py`) on the component, in a download of ESPHome |
| `tests/`                                        | pytest suite: the Python codegen and scripts, and the C++ built for the host (see _Tests_) |
| `.github/workflows/build.yml`                   | runs pytest and `esphome config` for every board, then builds every board YAML via `ratgdo/esphome-build-action`; a PR leaves out the `main_only` boards, and all of them when it cannot change the firmware |
| `.github/actions/ccache/action.yml`              | keeps the compiled objects of the board builds and of the tests between CI runs; only main saves them |
| `.github/workflows/firmware-size.yml`           | builds a few boards with and without a PR; `firmware-size-comment.yml` posts the change in flash and RAM on it |
| `.github/workflows/lint.yml`                    | runs pylint, ty and ESPHome's own code rules                                        |
| `.github/workflows/coverage.yml`                | reports to Codecov which lines of the C++ and the Python the tests run             |
| `.github/workflows/cancel-closed-pr.yml`        | cancels the runs of a PR that was merged or closed                                 |
| `.github/workflows/pr-event.yml`                | does nothing; `pr-type-label.yml` runs when it ends                                |
| `.github/workflows/issue-protocol-label.yml`    | labels an issue with the opener protocol chosen in its form                        |
| `.github/workflows/missing-logs.yml`            | asks for logs on an issue that gets the `missing-logs` label                       |

## Framework: ESP-IDF vs Arduino

All ESP32 boards in this repo use the **ESP-IDF** framework.
The project previously depended on Arduino (for SoftwareSerial),
but [PR #577](https://github.com/ratgdo/esphome-ratgdo/pull/577)
replaced that with hardware UART + RMT and dropped the Arduino
layer. Do not reintroduce Arduino-only APIs on ESP32 paths.

The v32 Disco reads its VL53L4CX through ESPHome's built-in
`vl53l4cx` sensor platform (2026.12.0 or later); the `ratgdo`
distance sensor only converts its readings
(`distance_sensor_id`).

Exception: all **ESP8266** boards use Arduino — ESPHome requires
it on that platform. Security+ runs on ESPHome's software UART from
the board YAML's `uart:` block (inverted pins; Security+ 2.0 sets
`auto_baud_sync_byte: 0x55`), passed in as `uart_id`.

If you are touching the UART, RMT, or interrupt paths, make
sure your change compiles cleanly on both `esp32` (IDF) and
`esp8266` (Arduino) YAMLs that use it.

## Compile-time observable sizing

A hub value is a `SingleObservable<T, Observed, Publish>`: the
value alone, with no pointer to what gets its changes. `Publish` is
the value's generated function, `publish_<name>()`, which
`publishers.h` declares. `Observed` comes from a
`RATGDO_<NAME>_OBSERVED` define: without an entity for the value
it is 0, the function does not exist and nothing calls it.

Entities are fed through generated hub functions
(`ObservingPublisher` in `components/ratgdo/__init__.py`): an
entity adds its item to the function, and the first item sets the
define, however many entities share the function.
A `SingleObservable` delivers each value from the main loop
(`publish_deferred()`), so only the last of several changes in one
loop iteration goes out. To add a
value, add its name to `OPTIONAL_OBSERVABLES`, declare its function
in `publishers.h`, use the define and the function where
the value is declared (`ratgdo.h` or one of the `hub_*.h` files; the
rolling code counter's is in `secplus2.h`) and feed its entities
through an `ObservingPublisher`.
A plain `cg.HubFunction` does not work for such a value: the hub
has no `set_<name>_publisher()`, so the build fails. In an item,
name entities and the hub with `parent_ref()`: the function is in
the `ratgdo` namespace, whose names hide plain IDs.

`door_state` reaches the cover and the vehicle sensors through
`DOOR_STATE_PUBLISHER`. The cover reads the door position too, so
change `door_position` with `set_door_position()`, which calls the
function of `door_state` as well.

## Door commands: the last press wins

A door command (Open, Close, Stop, Toggle) that arrives before
the previous one has gone out replaces it, on every protocol.
There is no defined meaning for a sequence like "Open, then
Toggle", so ratgdo never queues two door commands to replay
them in order; it sends the last one. Two cases are already
decided; they follow from the rule and are not exceptions to
it, so do not add more:

- A second Toggle calls off an unsent first one, so the two
  cancel each other. At CLOSED, a second Toggle replaces one
  held back by the closing delay and goes out, opening the door
  (`door_toggle()`).
- A Stop followed by a direction while the door moves is
  DoorControl's pending action (stop, then go), not a queue.

Code, tests and bench plans follow this rule; decline review
findings that want two door commands kept in order.

## Door commands with the beam blocked

Once the beam is blocked, opening is always the correct behavior,
unless the opener itself stops, which is also OK. This applies to
every protocol:

- Never send a press or command that could close the door, and do
  not stop a door on its way up unless the user asked for the
  Stop while it went up. A Stop for a closing door ends once the
  door has turned up.
- A door that is still closing is stopped or turned as usual.
  Never hold that press back: the opener may not react to the
  beam, and the door would close onto it. The one exception is a
  dry contact wall button that is held: the person at the wall
  wins, and the opener cannot see a press on the line they share.
  No door command is sent then, beam blocked or not
  (`door_command_blocked()`).
- A Toggle is allowed in two cases: at CLOSED, where it opens the
  door, and while the door closes or may still be closing, where it
  stops or turns it. The second includes a dry contact door that
  reads OPENING only because the opener is assumed to have reversed
  it. Anywhere else a Toggle is not sent.
- Check as the press is about to go out, since the beam can be
  blocked while it waits.

Security+ 1.0 and dry contact share the rule, `beam_rules_out()`
(`beam_rule.h`); each asks it as a press is about to go out, in
`door_press_ruled_out()` (`secplus1_door_impl.h`) and in
`press_ruled_out()` and `own_stop_ruled_out()`
(`dry_contact_presses_impl.h`, `dry_contact_door.h`). Security+
2.0 only holds back ratgdo's own STOP for a door on its way up, in
`own_stop_ruled_out()` (`secplus2_press_impl.h`), when a command
needs one or the STOP of a move to a position is due; that the
door does not close is left to its opener.

This is a second safety; the opener's own is the first. US
openers made since 1993 have to close only with working entrapment
protection, usually the beam, or while the wall button is held
(16 CFR 1211). Both Security+ versions are newer than that (1.0
from about 1997, 2.0 from about 2011). ratgdo's check matters most
where the opener's can be missing:

- Dry contact, which can be wired to an opener of any age or
  brand.
- Openers sold outside the US, where the beam can be optional.

The opener cannot help with a Close or a position move that first
stops a door on its way up: it takes the Stop, then may refuse to
close, and the door stays partway.

## Protocol differences: hooks, not `#ifdef`s in DoorControl

`DoorControl` (`door_control.h`, `door_control_impl.h`) holds only
the flow every protocol shares. Do not add a `PROTOCOL_` `#if` or
code for one protocol there. Put the code in that protocol's door
header (`secplus1_door.h`, `secplus2_door.h`, `dry_contact_door.h`,
or the `_impl.h` compiled with it) and call it through a hook:

- Add the hook to `DoorProtocolContract` in `door_protocol.h`,
  with an argument named for what the hook takes and `const` where
  `DoorControl` passes a value. The contract has no defaults:
  every protocol states its answer.
- An answer both Security+ protocols share goes in
  `SecplusSharedHooks` (`secplus_door.h`). A group of hooks for
  one feature that classes of different protocols do without (the
  wrong-direction correction, press planning) goes in a base in
  `hook_bases.h`, which each class names. A hook that is empty for a
  reason of the protocol's own stays in its class.
- A flag may select code in `DoorControl` with `if constexpr` when
  it is named for a behaviour any protocol could have
  (`REPORTS_STOPS`), not for a protocol, and the code
  reads only state every host has in that build.
- Add the probes to `tests/door_control/contract_checks.cpp`: the
  hook missing, with the wrong result, with the wrong arguments,
  not static, and taking a value by mutable reference.

Reuse an existing hook when it already asks the question.
`RATGDO_USE_CLOSING_DELAY` is a board feature, not a protocol, and
may still select code there.

ESPHome includes every header in `main.cpp`, so guard a new `_impl.h`
with `#ifdef RATGDO_IMPL` and include it in only one `.cpp`, below that
file's `#define RATGDO_IMPL`, and in `tests/door_control/harness.cpp`.

The door encoder is a board feature with a place of its own:
`DoorEncoder` (`door_encoder.h`, `door_encoder_impl.h`), the base of
`DoorControl`. Do not add `RATGDO_USE_ENCODER`, `ENCODER_FITTED` or
encoder code to `DoorControl` either. `door_encoder.h` has two
versions of the class, for a board with an encoder and for one
without, and is the only place that picks one. `DoorControl` calls
both alike, and each call asks a question about the door or tells of
an event. A new call goes into both versions, with a test for each in
`tests/door_control/test_door_encoder.py`. `RATGDOComponent` has no
encoder code either: its members are in `HubEncoder`
(`hub_encoder.h`), the generated code sets up its pins
(`setup_encoder_pins()`), and its `loop()` calls `DoorEncoder`.
In the same way, code for the vehicle sensors goes in `HubVehicle`
(`hub_vehicle.{h,cpp}`), not in the hub. A value only Security+ 2.0
reports, its publisher and its `received()` go in `HubSecplus2`
(`hub_secplus2.{h,cpp}`).

The protocols follow the same pattern: where one behaves differently with
an encoder, that is in a class with a version for each board
(`SecplusEncoderHooks`, `Secplus2Encoder`, and `DryContactEncoder` beside
`DryContactSwitches`), and `ENCODER_FITTED` only picks the version. A new
function there goes into both versions; an empty body is a valid answer.

## Pull request rules

These are the rules agents most often violate. Treat them as
mandatory. To review a PR, load the `code-review` skill in
[`.agents/skills/code-review`](.agents/skills/code-review/SKILL.md).

### 1. Fill in the PR template

Start the body from
[`.github/PULL_REQUEST_TEMPLATE.md`](.github/PULL_REQUEST_TEMPLATE.md)
and keep its sections: What, Why, How, Testing and Type of change.
`gh pr create --body` does not add the template, so copy it in.
[#620](https://github.com/ratgdo/esphome-ratgdo/pull/620),
[#598](https://github.com/ratgdo/esphome-ratgdo/pull/598) and
[#594](https://github.com/ratgdo/esphome-ratgdo/pull/594) show the
right length.

- **Why** links the issue with "Closes #NNN" when there is one.
- **Testing** says exactly what you ran and what passed. If you
  flashed hardware, say which board and which protocol; if you could
  not, say so. Tick "Tested on a ratgdo board" only once that is done.
- **Type of change**: tick exactly one. The `Type of change` check
  fails otherwise. It sets the PR's label, which picks its section in
  the release notes. A PR is a breaking change only when users have to
  change something in their YAML; requiring a newer ESPHome version
  alone is not one.

Keep each section short. A couple of sentences per section is
plenty. Long multi-section essays with bolded sub-headings are
not the style here.

### 2. Open the PR as a draft, and leave it that way

Use `gh pr create --draft`. **Every PR must be fully reviewed
by a human AND, if it changes firmware, tested on real ratgdo
hardware before it is marked ready out of draft, with no
exceptions.** This repo ships firmware to physical garage door
openers; "the code looks right" and "CI builds pass" are not
acceptable substitutes for flashing the change to a real board
and exercising the affected path. That review and that
hardware test are the responsibility of the person running the
agent, not of the project maintainers; do not shift either
burden onto them.

A PR that changes no firmware leaves draft after the human
review and a passing host test suite (see _Rule zero_).

Do not mark the PR ready yourself, and do not request
reviewers from the agent session. The human who reviewed the
change, flashed it to a board when it changes firmware,
confirmed it behaves correctly, and then flipped the PR out of
draft is the one who routes it. If a PR changes firmware and the
operator has not yet completed the hardware test, the PR stays
in draft, full stop.

### 3. Disclose the agent, do not advertise it

Disclosure is required, advertising is not welcome. Put one
plain line at the bottom of the PR body naming the agent that
drafted the change, for example:

```
Drafted with <agent name and version>; reviewed by <human handle>.
```

That single line is enough. Beyond that:

- **No `Co-Authored-By:` trailers** for an LLM or any AI tool,
  in commits or in the PR body. Attribution goes to the human
  who reviewed the change.
- **Agent output goes in a footer below the PR summary, ideally
  in a collapsed `<details>` block.** The
  What / Why / How / Testing sections come first and read like
  a human wrote them. Anything the agent wants to surface for
  reviewers (scan results, lint output, branch hygiene notes)
  goes underneath that:

  ```markdown
  <details>
  <summary>Agent run details (optional, for reviewers)</summary>

  Lint: <command and result>
  Pytest: <command and result>
  </details>
  ```

  What is not OK is mixing this content into the template
  sections themselves, or pushing it above the human-readable
  summary so reviewers have to scroll past it.
- No `🤖`, `✨`, `🚀` emoji decoration in commit messages, PR
  titles, or PR bodies. Project style is plain prose.
- Commit messages and PR prose should read as if a human
  contributor wrote them. Specifically:
  - **No em-dashes (`—`)** and no dashes used as sentence
    separators (`foo - bar`). Use a semicolon or a comma. This
    is the strongest tell for AI-generated prose; reviewers do
    read for it.
  - No "Let me", "I'll", or first-person narration of what the
    agent did. Describe the change, not the author.
  - No filler sections ("Overview", "Summary of changes", "Key
    takeaways") on top of the template.

### 4. Commit hygiene

- One logical change per PR. If a refactor and a bugfix are
  bundled together, split them.
- Pre-commit auto-fixes (`ruff`, `ruff format`, `clang-format`,
  trailing-whitespace, end-of-file-fixer) run on commit
  and rewrite files in place; when a hook rewrites a file the
  commit aborts, so re-stage and commit again.
- The repo does **not** use Conventional Commits as a CI gate.
  Recent landed subjects are short imperative or descriptive
  prose (e.g. `Suppress strapping pin warning on v32 LED
  (GPIO2)`, `Wake main loop from UART RX ISR on ESP32`, `Fix
  signed/unsigned type mismatch in obstruction_loop()`). Match
  that style; do not force `feat:` / `fix:` prefixes onto every
  commit. `chore(ci):` is fine for the dependabot-style CI
  bumps because that is what dependabot emits.

## Tests

Install the Python test deps and run the suite:

```bash
pip install -r requirements-test.txt
pytest tests/ -v
```

CI runs the same, and the firmware build matrix is gated on it
passing. The suite covers:

- `tests/components/`: config validation and the generated code.
- `tests/door_control/`, `tests/cover/`, `tests/lock/` and
  `tests/hub/`: the C++, built for the host.
- `tests/scripts/` and `tests/skills/`: the helper scripts under
  `scripts/` and those of the `hardware-test` skill. A new Python
  helper needs tests there.
- `tests/installer/` and `tests/webui_guide/`: the web installer
  page offers only firmware CI builds, and the web UI guide
  explains the entities of the board configs.

`tests/door_control/` builds the door command and encoder code, and
the code split from each protocol's class for unit tests, on the
host. `harness.cpp` includes the headers, with a fake
`RATGDOComponent` and stand-ins for the few ESPHome headers they
need, and `door.py` lists the `.cpp` files. pytest drives it through
ctypes, with simulated time, encoder steps and bytes from the opener. It needs a C++
compiler (`c++`, `g++` or `clang++`) and skips without one. A
behaviour change to that code needs a test there. A case main
gets wrong goes in the test file where it belongs, written as
the behaviour wanted and marked `@known_bug(...)` (a strict
expected failure, from `door.py`), in a tests-only PR ahead of
the fix; the fix then removes only the marker of each test it
makes pass.

Model a real door in those tests and in bench plans, not a
constant-speed one. Openers slow down near the open and closed
limits so they arrive quietly (soft stop): the encoder's step
gaps grow at the end of every full move, for example 150 ms
steps ending with gaps of 300, 500, 800, 1300, 2000 and
2600 ms. Stop detection, learned durations and end calibration
must hold through that slowdown; a fixed stop timeout shorter
than the last gap reports the end one step early and learns
the wrong end. Do not dismiss an encoder edge case on the
grounds that door speed is constant.

CI reports to Codecov which lines of the C++ and the Python the tests
run. The `codecov/patch` check turns red when a PR changes a line in the
reports that is missed or only partly covered; it does not block the
merge. To see the Python report for your checkout:

```bash
pytest tests/components tests/scripts --cov --cov-report=term-missing
```

For the C++ report, build with Clang as CI does; with GCC, covered lines
can show as partial:

```bash
CXX=clang++ RATGDO_COVERAGE=1 pytest tests/door_control tests/cover tests/lock tests/hub --basetemp=/tmp/ratgdo-coverage
gcovr --root . --filter components/ratgdo/ --gcov-executable "$(clang++ -print-prog-name=llvm-cov) gcov" --merge-mode-functions separate --merge-lines /tmp/ratgdo-coverage
```

The C++ report lists only files a host test builds. The UART drivers and some
entities are not among them, so a high percentage says nothing about those.
A line built for several protocols or boards counts as covered when their
tests together take its branches; without `--merge-lines` the report shows
each build's function on its own.

`tests/hub/` runs the whole firmware on the host: `firmware.py` has ESPHome
generate the code for a config, builds it with ESPHome's own core and
entities and the real hub, and replaces the clock, so minutes pass at once,
and the drivers of the UART and the distance sensor. Use it for the hub, the
entities and what the codegen connects. It fetches the `secplus` library from
GitHub once.

For ESPHome config validation, run:

```bash
esphome config <board>.yaml
```

against every board YAML your change can affect. The CI
matrix in `.github/workflows/build.yml` enumerates all the
shipped boards. A PR checks the configuration of them all, but
does not build those marked `main_only`: an error that only
their build finds shows on main, where it blocks the release.

## Pre-commit and formatting

The repo uses `pre-commit` (see `.pre-commit-config.yaml`):

- **Python**: `ruff` with `--fix`, then `ruff-format`. Config
  in `pyproject.toml` targets py312 and has ESPHome's rules, without
  the docstring ones; do not relax it.
- **C++**: `clang-format` with ESPHome's rules (`.clang-format`, an
  unchanged copy of ESPHome's). Do not hand-format C++; let
  clang-format do it.
- **YAML**: `yamllint` with ESPHome's rules (`.yamllint`). Only its
  errors fail; its warnings are about comments and are fine.
- Plus `trailing-whitespace`, `end-of-file-fixer`,
  `check-added-large-files`.

Install once with `pre-commit install` so the hooks run on
every commit. The `[pre-commit.ci]` bot PRs you see in the log
are automatic autoupdates; do not try to do that work by hand.

### clang-tidy

clang-tidy is not a pre-commit hook. The `clang-tidy` jobs in
`build.yml` run it with ESPHome's checks (`.clang-tidy`), and every
finding fails the job. To run it on your checkout, first point the
board YAMLs at it. This edits them, and the last command drops
every uncommitted change to a YAML, so commit your own first:

```bash
python3 scripts/update_refs_for_ci.py
esphome compile <board>.yaml
python3 scripts/clang_tidy.py .esphome/build/<name>
git restore '*.yaml'
```

Names follow ESPHome's style: protected and private methods and
members end in `_`, static methods do not, classes are `CamelCase`
and constants `UPPER_CASE`.

Fix what it finds; use `// NOLINT(<check>)` only for code that is
meant to be that way.

### pylint, ty and ESPHome's rules

These need ESPHome installed, so `lint.yml` runs them instead of
pre-commit:

```bash
pylint components/ratgdo scripts toggle_env.py
ty check components scripts toggle_env.py
python3 scripts/esphome_lint.py
```

The last one downloads the installed version of ESPHome and runs its
`script/ci-custom.py` on the component. Of the headers, only the
`_impl.h` files and the two with log macros may log. For code that is
meant to be that way, ESPHome's rules take `// NOLINT` (`# NOLINT` in
Python).

## Web Installer and `static/`

The contents of `static/` are served as the
[Web Installer](https://ratgdo.github.io/esphome-ratgdo/) via
GitHub Pages from the `consolidate` + `deploy` jobs in CI. The
per-board YAMLs are in `static/` so end users can download them,
and each top-level one is a symlink to its file there. If you add
or rename one, change the file, the symlink and the matrix in
`.github/workflows/build.yml` in the same PR.

## Things not to do

- Do not open a PR for code you have not proven works (see
  _Rule zero_ at the top of this file). For C++ runtime
  changes, "proven" usually means flashed to a real board; if
  you cannot do that, say so honestly in the PR body.
- Do not reintroduce Arduino-only APIs on ESP32 paths that
  have been moved to ESP-IDF. The ESP8266 builds are the
  only place Arduino still belongs.
- Do not add a `PROTOCOL_` `#if` or one protocol's code to
  `door_control.h` or `door_control_impl.h`; add a hook (see
  _Protocol differences_ above).
- Do not add `RATGDO_USE_ENCODER` or encoder code there or to the hub
  (`ratgdo.h`, `ratgdo.cpp`) either; it goes in `DoorEncoder` and
  `HubEncoder` (same section).
- Do not subscribe a platform to an optional observable except
  through an `ObservingPublisher` (`components/ratgdo/__init__.py`);
  the C++ side is sized from it.
- Do not add a new top-level YAML without its file in `static/`
  and its entry in the `firmware` matrix (see _Web Installer and
  `static/`_ above). Mark it `main_only` there when the PR's other
  jobs already compile its kind of board.
- Do not commit build artefacts: `__pycache__/`, `.pio/`,
  `.esphome/`, compiled `*.bin`, or anything ESPHome generates
  into `.esphome/build/`.
- Do not commit local-only files like `smallgarage.yaml`,
  device log dumps, or generated reports.
- Do not add `Co-Authored-By` trailers for LLM tools, in
  either commits or the PR body.
- Do not mix agent-generated scan output, test summaries, or
  pipeline reports into the template sections. Put them in a
  collapsed `<details>` footer below the PR summary instead.
- Do not use em-dashes or sentence-separating dashes in PR
  prose or commit messages.
- Do not mark the PR ready for review yourself; that is the
  call of the human running the agent, not the agent itself.
- Do not request reviewers from the agent session; the human
  who flips the PR out of draft will route it.
