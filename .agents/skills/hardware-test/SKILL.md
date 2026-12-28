---
name: hardware-test
description: >-
  Test an esphome-ratgdo change on real boards: a spare ESP8266 with a fake door encoder and obstruction sensor, a fake Security+ 1.0 or 2.0 opener on a second ESP32, or a ratgdo on a real opener. Use before a pull request that changes what the firmware does (door state, timers, encoder calibration, obstruction, Security+ protocol, entities, saved settings), when asked to test, verify, A/B, retest or reproduce a ratgdo PR on hardware, and when posting hardware results on a PR.
---

# Hardware testing esphome-ratgdo

`AGENTS.md` asks for every behaviour change to run on a real board before the PR leaves draft. This skill
is how to do that so the result means something: build the right code, drive the changed path on purpose,
read the result from the device, and compare against `main` on the same board.

Paths below are relative to this directory (`.agents/skills/hardware-test`).

**This skill only adds what is specific to ratgdo.** The general bench practice (finding the port,
flashing each chip, the bounded serial capture script, decoding a crash, the report format in full) is
the ESPHome hardware test skill: read [its SKILL.md](https://github.com/esphome/esphome/blob/dev/.agents/skills/hardware-test/SKILL.md) first, from an ESPHome checkout if you
have one (`.agents/skills/hardware-test`), and use its `scripts/serial_capture.py` and
`scripts/ports.py`. Where the two disagree for a ratgdo board, this one wins.

## Ground rules

1. **A door on a real opener moves only with the operator's yes, given for that test.** Ask once per PR
   and say what will move: "open and close the garage door twice". A board on a real opener is someone's
   garage; never flash it for a test it was not offered for.
2. **Read the result from the device, not from a person.** Cover state, position and the encoder count
   come over the native API (`scripts/drive.py`); the log comes over serial or the API. A person at the
   door is needed only for what the firmware cannot sense or do itself: a wall button press, a beam
   broken by a body, motion, the light seen by eye. Ask for them only for those steps, tell them in
   advance, and keep the time they spend in the garage short: build and check every image of the test
   before asking anyone to go there. Open and close from the API need nobody at the door; never move a
   door while someone is at the beam. Turn auto close off before anyone goes in, and on again only with the
   door closed.
3. **Prove the changed path ran.** "Flashed and it works" says nothing. Name the log line or state change
   that only the changed code produces, and show it in the PR build and its absence (or the old
   behaviour) in the `main` build, on the same board, in the same session.
4. **Machine code is evidence, not a waiver.** For a refactor, compare the machine code
   (recipes.md, "Comparing a refactor") and report the variants checked. Identical code supports a smaller test
   plan, but the PR still gets the board test AGENTS.md requires before it leaves draft.
5. **One serial capture per port, bounded.** The ESPHome skill's `serial_capture.py PORT SECONDS OUT` in
   the background; stop it before flashing over that port. Never an open-ended `esphome logs`.
6. **Test boards only for the fakes.** `templates/fake_encoder*.yaml` and `templates/obstruction_fake*.yaml`
   drive the board's own input pins as outputs. Never put them in a build for a board wired to an opener.
7. **Skip measurements the change cannot move.** A heap soak for a change that allocates nothing is time
   wasted; spend it on the state machine cases instead.
8. **Nothing private in a post.** No IP addresses, MACs, network names, host names, serial numbers, keys,
   or personal paths in PR comments or committed files.

## Build the right code

- Every board YAML pulls the component from GitHub, at `ratgdo_ref` (`main`). For a test build, use a copy
  of the board YAML whose `packages:` includes the checkout's `base_*.yaml`, and switch that base file's
  source to the checkout under test:
  ```yaml
  external_components:
    - source:
        type: local
        path: /path/to/checkout/components
  ```
  Use one git worktree per head (`git worktree add ../wt-<sha> <sha>`), so the A and B builds never share
  a tree. Before flashing, diff a file the PR changed in the generated `src/` against the same file in
  the worktree (`diff <build>/src/esphome/components/ratgdo/door_control_impl.h <wt>/components/ratgdo/...`);
  a match proves the build used that tree. A grep for one changed line is not enough: a base file whose
  `path:` still named another worktree once built the wrong commit's code under the right label.
  `bench_chain.py build --tree NAME=CHECKOUT` compares every C++ file, and refuses a ratgdo image without it. A script
  that swaps the text `ref: main` finds nothing since ratgdo/esphome-ratgdo#1278 and builds GitHub's `main`; for a
  change in the Python files only, read the generated `main.cpp`.
- Give the A and B builds different `build_path:` values, or one upload flashes the other's binary
  (size builds are the exception, see Reporting).
- Write each compile to a new log name, and check the image after every flash: the boot banner's
  `ESPHome version ... compiled on <time>` (or `compilation_time` from `snapshot.py`) must fall just
  before that compile log ended. A queue that waited for "build done" by grepping an old log with the
  same config name once flashed an image from an earlier tree.
- PlatformIO libraries come from its registry even on native ESP-IDF and ESP8266 builds, and the
  registry answers a burst of fresh build directories with HTTP 429. Seed a new config's
  `.esphome/pio_components` from a built config of the same chip that has every library the new one
  needs (a copy only helps for the libraries it holds), and retry a compile that failed on a 429 after a
  couple of minutes. A failed download can leave an empty library folder behind: a seeding script that
  only checks that the folder exists skips it, and the next compile asks the registry again. Check that
  it has files.
- Compile one image at a time, under a lock that covers every session on the machine: two ESP8266 compiles
  at once have crashed the compiler. `scripts/bench_chain.py build` does this, stops a build that starts a
  download, and records each image's own result; `bench_chain.py run` then flashes only the images that built.
- Give `bench_chain.py build --has TEXT` the log text that the rows are judged by: an image without it fails there.
- Limit any other heavy job while a bench run shares the machine: one that used up the memory got a bench run
  killed. The host tests are the usual one, since each pytest process compiles every variant, one compiler per
  core. Run them as one process, or build the variants once into a shared folder with `build()` from
  `tests/door_control/door.py` and only `load()` them in the others. Cap them with `PYTHON_CPU_COUNT=2`
  (Python 3.13 or later) and, on Linux, `systemd-run --user --scope -p MemoryMax=8G`: without `--scope` the
  command loses your environment, the compiler cap too, and your directory.
- Keep worktrees, build directories and `TMPDIR` off a small `/tmp`: a full one fails compiles and cuts off
  captures without a word in the log.
- Name serial ports by `/dev/serial/by-path`. USB adapters of one kind can share a serial number, and `by-id` then
  leads to either board. Check the MAC before every write: `bench_chain.py run` refuses a board that is not its `--mac`.
- Check every pin in the yaml against the wires on the bench before building. Images with RX on a wire that
  had since moved gave a whole run that heard nothing.
- Build all images of a stack in one go, and use each PR's run as the parent run of the next one.
- Leave `web_server`, `captive_portal` and `improv_serial` out of bench builds on both sides, unless the
  PR is about them: they pull in the libraries above and slow every ESP8266 compile. Builds for a size
  or machine code comparison keep the board yaml as shipped.
- Build A and B with the same ESPHome version; note it in the results.
- Same firmware: an empty `git diff A B -- components/` is not enough, since the base and board yamls in
  the repo root also set pins, defines and features, and a rebase can leave one PR of a stack with the old
  tree and the next without it, so check every pair. Diff those too (`git diff A B -- components/ '*.yaml'`),
  and to be sure compare the builds: two `firmware.bin` files of one config that differ only in the build
  time and the checksum over it are the same code. After a squash merge the same diff between the tested
  commit and `main` tells whether the results hold for what was merged.
- When other PRs merged since the test, `git rev-parse $(git merge-tree --write-tree origin/main <head>):components`
  is what `main` will hold with this PR. The same hash for the tested tree means that the results stand.
- Give an image that runs without Home Assistant `reboot_timeout: 0s` under `api:` and `wifi:`, or it restarts every 15
  minutes, in the middle of a row. The bench yamls set it for the API.
- Put inputs that a row does not use on pins without a wire. On a v32board build `dry_contact_open_pin` and
  `dry_contact_close_pin` (GPIO13 and 14) met wires of the bench, and the board closed the door by itself.
- Test-only packages (fake encoder, fake beam, a `type: sync` button, a `restart` button) go in both builds
  identically and save no preferences, so the only difference between A and B is the PR.
- On ESP8266, an ESPHome from before [esphome#23841](https://github.com/esphome/esphome/pull/23841) (2026-12-17)
  finds saved settings only by the order preferences are created
  ([esphome#22693](https://github.com/esphome/esphome/pull/22693)); a newer one also finds a value that moved. A
  PR that adds, removes or reorders a preference must be checked by upgrading a board that has settings saved by
  `main`, without erasing flash, and reading the settings back, on a release from before that change too
  (recipes.md, "Updates on an ESP8266").

## The bench boards

| Board | What it tests | How |
|---|---|---|
| Bare ESP8266 D1 mini (any USB serial adapter) | dry contact and dry contact + encoder logic, obstruction input, saved settings, entities, A/B flash and RAM | `templates/bench_drycontact_enc.yaml` with the fake encoder; flash over USB once, then OTA |
| Bare D1 mini as a limit switch board | `base_drycontact.yaml` builds: limit switch door state, STOP handling without an encoder | the build plus `templates/limit_switch_fake.yaml`; `press=open_limit_on` / `close_limit_on` and the `_off` buttons move the fake door between the ends |
| D1 mini + a spare ESP32 as a fake Security+ 1.0 opener | Security+ 1.0 door commands, toggle sequences, status decoding, callback expiry, A/B against main | `templates/secplus1_fake_opener.yaml` on the ESP32, three jumpers to the D1 mini, `scripts/secplus1_door.py` plays the door |
| Two classic ESP32 boards: a ratgdo encoder build with a fake encoder, and a fake Security+ 2.0 opener | Security+ 2.0 command queue, door state from the opener's reports against the encoder count, the closed end, boot sync, saved encoder settings | `templates/bench_secplus2_enc.yaml` and `templates/secplus2_fake_opener.yaml`, three jumpers, `scripts/secplus2_encoder.py` runs the cases |
| ratgdo v2.5 / v2.5i / v32 / disco on a real opener | Security+ 1.0 / 2.0 protocol, real door travel, wall button, light, lock, motion, learn | OTA only; the operator's yes per PR (rule 1) |

The dry contact encoder logic does not need an opener: on a `*_drycontact_enc` build the encoder pins are
the dry contact pins (D5 and D6 on the D1 mini), and the board can drive them itself. Security+ 1.0 door
and Security+ 2.0 door logic can run against a fake opener on a second board. Real travel timing, the
single-wire bus and anything only a real opener reports must be tested on a real opener.

## Workflow

1. **Record the heads** (`git ls-remote origin refs/pull/<n>/head`) and the `main` commit used as the
   control. The pull ref can lag behind a push, so look at the branch's own ref too. Re-check just before
   posting; if the head moved, compare the new diff and rerun what it touches.
   If the PR merges `main` mid test, the new merge base is the control. Compare the PR's own
   `components` diff (merge base to head) with the old head's to decide whether earlier rows still
   stand: `git diff $(git merge-base origin/main OLD) OLD -- components` against the same for NEW. A
   "tests only" merge can still bring `main`'s firmware in (`git diff --stat OLD NEW -- components`).
   Comment-only and test-only pushes change no firmware. A `main` merge can, through other merged PRs:
   check whether the merged code is compiled into the board's build before choosing a full rerun or a
   smoke test (encoder code is not in a Security+ 1.0 build without an encoder).
   After a rebase, `git rev-parse <commit>:components` for both heads: the same hash is the same component code.
2. **Write the cases first**: each with the stimulus, the expected result on the PR, and the result on
   `main` (what the PR fixes). `reference/recipes.md` has the cases used so far; reuse their letters.
   Run a new script on the parent first, so its own faults do not show up as faults of the PR, and state the
   expected result in the script: two builds that are wrong the same way agree with each other.
   For a bug fix, check the first run of each build by hand before the rest goes on: the base must show the bug. A row
   where both builds agree about the bug proves nothing.
   For a PR in a stack, compare with `main` and with the PR below it: run the rows once on `main` for the whole
   stack, and take the PR below from its own run. When a PR touches the order or timing of presses, or two
   events can land close together (a press and the door reaching its end), try several gaps and print the real gap
   of every run before calling a build clean. A failure that looks random can be a window a few ms wide.
   When a count differs between the builds (4 of 8 against 1 of 8), run that row again with the builds in turn before
   calling it a change. Where the inputs can be recorded, replay them through both
   versions with `tests/door_control/door.py` (recipes.md, "Noise on the bench wires").
   For a row that depends on a time limit in the firmware, log `millis()` for both events in the test build and
   score on that: lines read over USB serial arrive 16 to 39 ms late, unevenly.
   Score what is missing as well as what is forbidden: a check for forbidden presses alone passed a build that
   no longer turned a closing door.
   Fail a row unless the device logged every stimulus the row meant to send, and at least one: two builds that both
   sat idle match. `capture_diff.py --proof ROW=REGEX` calls such a row void.
   A restart is a stimulus too: its row must show a boot of its own, and `capture_diff.py` refuses one without it.
   Count only what lies between a row's own start and end, and mark `===== SETUP` before the set-up of the next one.
   Judge the position during a move, not only at its end: the opener's end report puts a wrong one right
   (`scripts/move_check.py`; `drive.py` does it by itself, and ends incomplete when no move could be judged, unless
   the plan runs with `--no-position-check`).
3. **Build both**, flash the control, run every case, flash the PR, run the same cases. Keep a serial
   capture running across the whole run so boot lines and reboots are recorded. Run one queue per board, and
   give each pair of boards its own output folder and its own file of addresses. A row that fails says so and the
   next one runs; nothing may wait for a marker that only a passed row writes.
   Before starting a new queue, stop your own earlier captures by their pid: a chain killed mid run can
   leave its capture holding the port, and the next flash fails with "the port is busy".
4. **Wait for the board to settle after a flash or reboot**: `Boot seems successful` comes about 60 s after
   boot (safe_mode), and the preference save that follows up to 60 s later (default `flash_write_interval`).
   Encoder bursts sent during that save lose steps, so the calibration learns a range of a few steps and spoils
   every later case. Start calibrating after 2 minutes of uptime. `secplus2_encoder.py` waits
   for this. An ESP8266 keeps that boot count in RTC memory and has nothing to save then, so
   `templates/encoder_boot_cases.yaml` can start at 70 s.
5. **Check each run was valid before reading it** (see "Invalid runs"). Discard and redo invalid ones;
   mention them only if they taught something. Let the script name each void run and its reason, and repeat
   it at most three times, then count the row as not run; the same reason three times is a fault in the script. Keep void output in its own file, and give the number of valid runs in the report.
6. **Report** on the PR (below), then tell whoever asked, with the comment link.

## Invalid runs (seen on this bench)

Rule out the bench before reporting a firmware fault: most false findings came from the kit. Look for the
log line that shows the stimulus arrived, on the device it was meant for.

- One pair of boards that hears nothing, or loses more than another. Suspect its wires first: run
  `scripts/wire_check.py`, which drives them both ways, then the same images on another pair. One pair's TX wire had
  come off, which looked like a build that sent nothing.
- A fake opener that restarted when a script opened its serial port (DTR and RTS reset most boards) and
  reported CLOSED until told otherwise: it looked like ratgdo losing its position at a reboot. The Security+
  fakes in `templates/` keep the door across a reset. `drycontact_opener_fake.yaml` starts at OPEN on every
  boot. With a fake that forgets, hold ratgdo in reset until the fake is set.
- A time window counted from when the script sent a state to the fake, not from the fake's log line that it
  took the state (recipes.md, "Security+ 1.0 with a fake opener").
- A command sent while the API was down for about 2 s: it is lost without an error on the device. An access
  point scan about 5 min after boot does this, so bench builds set `post_connect_roaming: false`. Before
  calling it a behaviour change, find ratgdo's `Door action` (or light, lock) line for the command.
- A run that waited for a state the device already had ("light on" with the light on). Read the state first,
  and drive a change away from it.
- A "lost reply" at sync that the bench caused: the fake answered a query from before the reset while ratgdo was still
  starting. Call its `ratgdo_reset` action before every reset and count with `scripts/lost_replies.py` (recipes.md,
  "Lost replies at boot").
- A test setting changed right after a door command: the release goes out about 130 ms after the press, so the press
  went out with the old setting and the release with the new one. Change it only once both are out.
- An opener that was to miss a press and moved anyway: it acts on the release, and the script had switched it back on by
  then. Use `ignore_presses` (Security+ 2.0 fake) or `fk::ignore_presses()` (dry contact), and look for the `IGNORED` line.
- A `VOID:` line from a simulated opener: it could not do what the row asked. `capture_diff.py` and
  `secplus2_encoder.py` refuse such a run.
- Noise with gaps for "Line busy for 10s": ratgdo sends in a gap and the 10 s never pass. Use the fake's `noise` action
  and require both its `NOISE end, no gaps` and ratgdo's warning.
- A noise row on a build with `logger: level: VERBOSE`: it prints every noise byte, and the task watchdog resets the
  board. Build with `level: DEBUG`; a lower level for the one tag is not enough.
- A capture from an image that was never flashed. Check the flash step's exit code before a capture counts, and
  stop there when it failed: everything after it runs on the old image. `bench_chain.py run` does; mark an update that
  needs the step before it as `over:NAME:SECONDS`, and it is skipped when that step failed.
- A fake opener that stopped hearing ratgdo: the ESP32's UART driver can stall after a quiet time. Set its receive
  threshold to 1 byte, as `fake_secplus2.cpp` does, or read the pin by interrupt, and count the packets at both ends.
- Bytes cut in half by the start of the capture. They are not wrong bytes: judge from the first whole packet.
- A helper script named like a module of Python's library (`dis.py`): it broke the API client. Give kit files names of
  their own.
- A row that started from a wrong position: a report lost in the set-up move left ratgdo showing CLOSED for a
  half-open door. Before the first scored command compare the fake door's real position with the state ratgdo
  shows, and refuse to start when they differ.
- An obstruction input that nothing drives. On a bare ESP8266 it can float high, which reads as a blocked beam,
  and ratgdo may then hold presses back (AGENTS.md, "Door commands with the beam blocked"). Pulse it with the
  fake beam, or hold it low, which reads as no sensor: wire it to ground, or on a bare test board run
  `pinMode(13, OUTPUT); digitalWrite(13, LOW);` (D7) in a late `on_boot`. Held low, a Close on Security+
  2.0, or on dry contact without a close output, goes out as a TOGGLE, and only from OPEN or STOPPED: pulse it
  for rows that need a real CLOSE.
- "No reboot seen" on an ESP8266 because the script looked for `rst:0x`: it logs other lines. `BOOT` in
  `capture_diff.py` has them.
- The fake door hit the end of its range before the event under test (the encoder stop came before the
  position timer, or the move ended at a limit), so a different code path ran.
- A Home Assistant Stop sent before the device reported OPENING or CLOSING: the firmware answers
  "The door is not moving." and sends nothing. Send the next command after the state change is logged.
- A calibration range collapsed to a few steps because it ran before or during the preference save that
  follows `Boot seems successful` (Workflow, step 4).
- A plan runner that never ran its steps (an `execute_service` that was not awaited in newer
  aioesphomeapi releases, a quadrature sequence that started at 00 from the idle 11). Check that the
  device counted every step (`Encoder: step=` at the expected values) before reading the verdict.
- A log filter that hid the line that mattered. Read the raw capture when a line is missing. Keep `[W]`
  and `[E]` in every filter: "a command was silently ignored" was wrong once, because the warning that
  explained it was filtered out. The API log itself can lose lines when many come at once ("Verbose with
  distance" does this), so a packet missing there is no proof that it was not sent.
- A command sent within about 10 s of a STOP the door never answered. On the bench the fake door moves
  only with injected steps, so after a pulse pair with no steps the STOP stays pending: the next command
  is queued behind it and then dropped with "The door did not answer the STOP, dropping the pending
  command". That is by design. Inject steps after each pulse, or wait out the watchdog between commands.
- Durations left at 0 by an earlier case: a position move then logs "I don't know duration, ignoring
  move to position". Set `odur=` and `cdur=` in every position case.
- A queued run script that waits on a marker file only it writes never starts, nor does one that waits with
  `pgrep -f PATTERN` while its own command line holds PATTERN. One that greps another image's build log sat
  idle for half an hour. Wait for each image's own result, with a timeout (`scripts/bench_chain.py`), and
  read the log file itself for progress: output piped through `grep` is buffered and looks stalled.
- An Open and a Close sent 80 ms apart that the API delivered in one burst: ratgdo replaces the queued
  Open with the Close ("Removing queued OPEN"), so the case under test never ran. `secplus2_encoder.py`
  marks such a try INVALID and retries it. Light commands merge too when two arrive in one loop pass: up to 20 of 100
  sent 0.35 s apart from the API, none when an on-device script sent them.
- Events counted from the values an API client gets: it can miss values that change quickly. Count them on the wire, in
  the fake's log.
- Packets lost in a burst: at 5 ms between them a build that logs at DEBUG lost about 20 of 200, on `main` too, because
  its own logging let the receive buffer fill up. At 60 ms it lost none.
- A Security+ 1.0 release that was lost. The opener still holds its button, so the first press of the next try does
  nothing. Have the fake log a press and its release, and start a try only with the button up.
- A Security+ 1.0 press garbled on the wire, or a poll garbled into a press. Compare the presses and releases ratgdo sent
  with those the fake heard, in order, and give the packets or bytes the fake could not read per build.
  `secplus1_door.py` ends as incomplete at the first difference.
- A Security+ 1.0 sequence that never ran: each toggle's wait for the next door state expires about 2 s
  later ("Door state callback expired, clearing"). A fake that reports its new state later than that
  tests the expiry, not the sequence.
- A beam break checked with a Security+ 2.0 door closed: its safety eyes sleep then, so nothing changes.
  Check with the door open and still.
- A blip that lines up with a fake's own stall: an ESP8266 beam generator can stall 28 to 44 ms (a short
  obstruction while a dry contact door closes), and an encoder kit logs `took a long time` while it
  writes a step burst. Log the fake's stalls and rerun before blaming the firmware.
- Auto close (TTC) results read after a reflash that left the opener's TTC wall control unpaired. Check
  the wall control still sends on the bus first (recipes.md, "Auto close (TTC) and wall controls").
- Commands a monitor or driver queued while the board was being flashed, sent on reconnect against the
  old state. Clear queued commands after a flash and wait for the new `compilation_time` from
  `device_info` (`snapshot.py` prints it) before sending anything.
- An encoder run that started from another build's saved calibration (the saved range did not match the
  fake door, so every case ended half open). Erase the flash before an encoder run, unless the case is
  about settings saved across an upgrade; `secplus2_encoder.py` checks ratgdo's saved ends against its
  own calibration.
- Security+ 1.0 toggles with no panel or a standard panel run right after a panel phase: ratgdo still
  counts the earlier panel as found and never polls. Run the rows without a
  panel first, or restart after the panel phase; a Sync is not enough.
- A time-critical stimulus sent from the driver can arrive 0.6 to 1.2 s late; trigger it inside the
  fake, from the byte it reacts to.
- Encoder steps driven over the API, one call per step or per short train: a Wi-Fi gap (3.1 s seen)
  longer than the encoder stop wait ends the move early and a different boundary is learned. Generate
  step trains on the device (the fake encoder's `steps` action, or an on-device script).
- A fake beam whose stall check kept an older, shorter period after a rate change: on an ESP32 at 8
  pulses per check it logged a `GEN STALL` line for every pulse (over 10,000), starved loopTask, tripped
  the task watchdog and stretched the row script's own delays. A generator must take its new period
  with the rate (`templates/drycontact_opener_fake.h` does); count its stall lines before reading a row.
- Commands sent over serial to an ESP8266 test board that never arrived: ESPHome's logger opens that port for sending
  only. Send them over the API, or open the port for receiving in the test build.
- A beam break scored while the fake opener kept closing: ratgdo rightly goes on showing CLOSING. Make the fake
  reverse the door, as a real opener does (row Z6 in `templates/drycontact_opener_fake.yaml`).
- Encoder rows after one that stopped the door a step before its real open end: ratgdo learned that as the end, so
  later moves end one step past it, and `main` fails the same way. Calibrate again before the next row.
- A board reset over serial, power cycled, crashed or flashed over USB: what changed in the last minute is not in the
  flash yet and is lost, the door state of a move under way included, on `main` too. Wait 65 s first, or use the
  Restart button or an OTA, which save before they restart. It shows as `Encoder: no saved calibration` (so nothing corrects a wrong direction), or as rolling codes
  that repeat (up to 19 seen). The wait only covers codes used before it.
- An encoder kit with A and B swapped counts the other way, so every direction case reads backwards.
  Check the direction with one known move (a closing burst counts down with Encoder Reverse off) before
  trusting a run.
- An Encoder Reverse run that inherited the direction of the run before: an unexpected
  `Auto-calibrated encoder direction` line at the next calibration shows it. Reset the calibration and
  set the direction back between runs.
- A Security+ 1.0 row run inside the 35 s wall panel search after a flash, a boot or a Sync: ratgdo
  has not started emulating the panel yet, so nothing is polled. Wait it out: without a panel the first byte comes
  about 41 to 42 s after power-on, so record for 45 s or more.
- A boot loop of the bench's own making: ten hard resets or crashes in a row, each within 60 s of the last, put the
  board in safe mode without ratgdo (`SAFE MODE IS ACTIVE`). Set `safe_mode: num_attempts: 200` in every test build, as
  the two bench yamls do. Only a build without it needs a wait: over 2 minutes of uptime at least once every eight
  resets, since the count is cleared at 60 s and saved up to 60 s later. A restart through ESPHome (the Restart button,
  an OTA) clears it at once. Add `factory_reset` only to a build that tests it: a few quick resets make it erase the
  settings.
- Bytes heard from an ESP32 ratgdo in the first second after a reset: its TX pin floats until the UART is set
  up. ratgdo did not send them.

## Reporting

Start every result comment with the two-line alert, then one sentence on what was tested (heads, board,
what was driven), then the verdict line:

```
> [!NOTE]
> Automated testing results

Tested <PR head> against <main sha> on <board, build variant>, driving <what>.
**Test result: PASS**: <one sentence with the key numbers or log lines>.
```

The verdict is one of PASS, FAIL (a regression or a fix that does not work), PASS WITH CAVEATS (it works
but the change itself needs a look; name it) or UNCLEAR (the run could not decide; say what is missing).
Then a table with one row per case and a column per build, short bullets for findings (anything already
on `main` is marked as such and is not a caveat), and the setup and exact plans in a collapsed
`<details>` block. Name every head the results cover, and which cases were not rerun on a later head.
Count from the complete logs after the last run has ended, never from an earlier count.
If a row got a pass or fail on one build or chip but was only measured on another, name it and say why. "No
errors in the log" is a check on every row, not a row to count.

Measure flash and RAM last, on the head the report names, against the PR's merge base, with the same ESPHome commit.
Build both sides at the same path, one after the other, apart from the images you flash: copy each
`firmware.elf` out and never upload from there. On ESP8266 report `.data`, `.rodata` and `.bss`, since
`.rodata` lives in RAM there. When `main` has moved since and its size differs
give the change against both. A new head that only changes tests or code
generation: compare the generated `main.cpp` and `defines.h` with the tested head's; when they match
apart from paths, the results stand without a reflash, and the comment says so.

Times from the API log are when the client received each line; lines arrive in batches, so gaps under about a
second are approximate (on a classic ESP32 set `power_save_mode: none`, recipes.md). Say so when a result
depends on them, or use the device's own timestamps. Lines read over USB serial are late too (Workflow, step 2). Boot
states are read from serial (recipes.md, "Reading a reboot").

Some paths cannot be reached on a real opener: `millis()` rollover, and guards that need an impossible
order of states (the motor on while the door already reads CLOSED, when ratgdo records the motor off in
the same step as CLOSED). Say they were not tested; do not let the verdict imply they passed.

## Scripts and templates

- `scripts/drive.py HOST PLAN`: runs a plan of cover commands, button presses, fake encoder steps and
  waits, and prints state changes and matching device log lines with host timestamps.
- `scripts/snapshot.py HOST OUT [--restart]`: entities, states and config dump, for an A/B diff of what
  Home Assistant would see, and for "settings survive a reboot".
- `scripts/compare_code.py BUILD_A BUILD_B`: are two builds the same machine code and constant data. Every
  loaded section is compared; a value that points into the firmware is compared by the symbol, string or
  section offset it points at, and the embedded build information is blanked. After an edit that adds or
  removes lines, log calls carry new line numbers; the report points those out. Exit 0 identical, 1
  different, 2 a build or tool could not be read. tests/skills/test_compare_code.py covers its naming rules.
- `scripts/function_diff.py BUILD_A BUILD_B [--moved OLD=NEW]`: which functions of the component differ,
  from its object files, for when the firmware is not identical (recipes.md, "Comparing a refactor").
- `scripts/capture_diff.py A B --end REGEX`: do two serial captures say the same, apart from their clocks; a
  capture cut off before the end marker fails, and so does a row that is empty, lacks its `--proof` or is named for a
  restart and shows no boot.
- `scripts/move_check.py LOG...`: does the shown position follow the door during each move. Swapped encoder wires end
  every Security+ move at the right place and still fail here. It counts the moves it cannot judge.
- `scripts/lost_replies.py --pr OUT... --main OUT...`: opener replies ratgdo lost after a reset, as lost/total answers.
- `scripts/bench_chain.py build|run`: compiles images under a machine-wide lock and checks which checkout they came
  from, then flashes and captures them one after another on a port that no second chain can take, after checking the
  board's MAC.
- `scripts/wire_check.py wires|blink`: are two boards wired as they should be, in both directions, and which board on
  the bench is this one (its LED blinks). It flashes nothing.
- `templates/fake_encoder.yaml` + `fake_encoder.h`: fake door encoder (bursts and timed steps).
- `templates/obstruction_fake.yaml` + `obstfake.h`: fake obstruction beam (clear / blocked).
- `templates/secplus1_fake_opener.yaml` + `scripts/secplus1_door.py`: a fake Security+ 1.0 opener on a
  spare ESP32 and the host-side door it plays (recipes.md, "Security+ 1.0 with a fake opener").
- `templates/bench_drycontact_enc.yaml`: a D1 mini bench build that pulls them in.
- `templates/secplus2_fake_opener.yaml` + `templates/components/fake_secplus2` + `scripts/secplus2_encoder.py`: a
  fake Security+ 2.0 opener on a spare ESP32 and the cases run against it (recipes.md, "Security+ 2.0
  with a fake opener and encoder").
- `templates/fake_encoder_esp32.yaml` + `obstruction_fake_esp32.yaml`: the fake encoder and beam for an
  ESP32 encoder build, and `templates/bench_secplus2_enc.yaml`, the build that pulls them in;
  `templates/encoder_reverse_switch.yaml` adds the Encoder Reverse switch base_enc.yaml lacks.
- `templates/encoder_boot_cases.yaml`: a D1 mini that restarts itself through the saved encoder states, and
  `templates/components/extra_pref`, one more saved value ahead of ratgdo's (recipes.md, "Encoder boot cases"
  and "Updates on an ESP8266").
- `templates/boot_proof.yaml` + `boot_proof.h`: log lines that prove the app started, and how.
- `templates/line_recorder.yaml` + `line_recorder.h`: a spare ESP32 that records the edges on ratgdo's TX and holds its
  RX at the idle level (recipes.md, "The TX pin at boot and restart").
- `templates/closing_delay.yaml`: the Closing delay number, for PRs that touch the delay (`cdelay=S`).
- `templates/limit_switch_fake.yaml`: fake open and close limit switches for a `base_drycontact.yaml` build.
- `templates/drycontact_opener_fake.yaml` + `drycontact_opener_fake.h`: a single-button opener on the
  board itself for dry contact builds, with limits or the fake encoder, a beam and on-device row scripts
  (recipes.md, "Dry contact with a simulated opener").
- `reference/recipes.md`: the proven cases, with plans and what each result looks like.
