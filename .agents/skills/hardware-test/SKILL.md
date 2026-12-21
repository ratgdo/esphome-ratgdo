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
   advance, and keep the time they spend in the garage short. Open and close from the API need nobody
   at the door; never move a door while someone is at the beam.
3. **Prove the changed path ran.** "Flashed and it works" says nothing. Name the log line or state change
   that only the changed code produces, and show it in the PR build and its absence (or the old
   behaviour) in the `main` build, on the same board, in the same session.
4. **Machine code is evidence, not a waiver.** For a refactor, compare the machine code
   (`scripts/compare_code.py`) and report the variants checked. Identical code supports a smaller test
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

- Every board YAML pulls the component from GitHub (`external_components: type: git, ref: main`). For a
  test build, use a copy of the board YAML whose `packages:` includes the checkout's `base_*.yaml`, and
  switch that base file's source to the checkout under test:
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
- Give the A and B builds different `build_path:` values, or one upload flashes the other's binary.
- Build A and B with the same ESPHome version; note it in the results.
- Test-only packages (fake encoder, fake beam, a `type: sync` button, a `restart` button) go in both builds
  identically and save no preferences, so the only difference between A and B is the PR.
- On ESP8266, saved settings are matched by the order preferences are created
  ([esphome#22693](https://github.com/esphome/esphome/pull/22693)). A PR that adds, removes or reorders
  a preference must be checked by upgrading a board that has settings saved by `main`, without erasing
  flash, and reading the settings back.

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
   control. Re-check just before posting; if the head moved, compare the new diff and rerun what it touches.
   If the PR merges `main` mid test, the new merge base is the control. Compare the PR's own
   `components` diff (merge base to head) with the old head's to decide whether earlier rows still
   stand: `git diff $(git merge-base origin/main OLD) OLD -- components` against the same for NEW. A
   "tests only" merge can still bring `main`'s firmware in (`git diff --stat OLD NEW -- components`).
2. **Write the cases first**: each with the stimulus, the expected result on the PR, and the result on
   `main` (what the PR fixes). `reference/recipes.md` has the cases used so far; reuse their letters.
3. **Build both**, flash the control, run every case, flash the PR, run the same cases. Keep a serial
   capture running across the whole run so boot lines and reboots are recorded.
4. **Wait for the board to settle after a flash or reboot**: wait for the `Boot seems successful` log line
   (safe_mode, about 60 s after boot), then a few seconds more, before calibrating. Encoder bursts sent
   during the preference save that follows lose steps, so the calibration learns a range of a few steps
   and spoils every later case. `secplus2_encoder.py` waits for this itself, from the DUT's Uptime sensor.
5. **Check each run was valid before reading it** (see "Invalid runs"). Discard and redo invalid ones;
   mention them only if they taught something.
6. **Report** on the PR (below), then tell whoever asked, with the comment link.

## Invalid runs (seen on this bench)

- The fake door hit the end of its range before the event under test (the encoder stop came before the
  position timer, or the move ended at a limit), so a different code path ran.
- A Home Assistant Stop sent before the device reported OPENING or CLOSING: the firmware answers
  "The door is not moving." and sends nothing. Send the next command after the state change is logged.
- A calibration range collapsed to a few steps because it ran before `Boot seems successful` (steps lost
  during the preference save that follows it).
- A plan runner that never ran its steps (an `execute_service` that was not awaited in newer
  aioesphomeapi releases, a quadrature sequence that started at 00 from the idle 11). Check that the
  device counted every step (`Encoder: step=` at the expected values) before reading the verdict.
- A log filter that hid the line that mattered. Read the raw capture when a line is missing. Keep `[W]`
  and `[E]` in every filter: "a command was silently ignored" was wrong once, because the warning that
  explained it was filtered out.
- A command sent within about 10 s of a STOP the door never answered. On the bench the fake door moves
  only with injected steps, so after a pulse pair with no steps the STOP stays pending: the next command
  is queued behind it and then dropped with "The door did not answer the STOP, dropping the pending
  command". That is by design. Inject steps after each pulse, or wait out the watchdog between commands.
- Durations left at 0 by an earlier case: a position move then logs "I don't know duration, ignoring
  move to position". Set `odur=` and `cdur=` in every position case.
- A queued run script that waits on a marker file only it writes never starts. Gate each script on the
  previous script's marker, and check that the first case started.
- An Open and a Close sent 80 ms apart that the API delivered in one burst: ratgdo replaces the queued
  Open with the Close ("Removing queued OPEN"), so the case under test never ran. `secplus2_encoder.py`
  marks such a try INVALID and retries it.
- A Security+ 1.0 sequence that never ran: each toggle's wait for the next door state expires about 2 s
  later ("Door state callback expired, clearing"). A fake that reports its new state later than that
  tests the expiry, not the sequence.
- A beam break checked with a Security+ 2.0 door closed: its safety eyes sleep then, so nothing changes.
  Check with the door open and still.
- A short obstruction while a dry contact door closes that came from the fake beam: an ESP8266 beam
  generator can stall 28 to 44 ms. Log its stalls before blaming the firmware.
- Auto close (TTC) results read after a reflash that left the opener's TTC wall control unpaired. Check
  the wall control still sends on the bus first (recipes.md, "Auto close (TTC) and wall controls").
- Commands a monitor or driver queued while the board was being flashed, sent on reconnect against the
  old state (a limit set and an Open went out back to back). Clear queued commands after a flash and wait
  for the new build time in `device_info` before sending anything.
- An encoder run that started from another build's saved calibration (the fake door at OPEN while the
  saved range said otherwise, so every case ended half open). Erase the flash before each encoder run.
- Security+ 1.0 toggles with no panel or a standard panel run right after a panel phase without a
  restart: ratgdo still counts the earlier panel as found and never polls. Restart between bus modes.
- A sensor blip that lines up with the kit's own loop stall (`took a long time ... 188 ms` while it
  writes an encoder burst). Check the kit's stall lines and rerun before calling it a firmware finding.
- A stimulus triggered from the driver that arrived 0.6 to 1.2 s late (a busy bus meant to start with a
  press). Trigger time-critical stimuli inside the fake, from the byte it reacts to.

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

Measure flash and RAM against the PR's merge base. When `main` has moved since and its size differs
(it got smaller once), give the change against both. A new head that only changes tests or code
generation: compare the generated `main.cpp` and `defines.h` with the tested head's; when they match
apart from paths, the results stand without a reflash, and the comment says so.

Times from the API log are when the client received each line; lines arrive in batches, so gaps under
about a second are approximate. Say so when a result depends on them, or use the device's own
timestamps. A state published during setup (before the API connects) cannot be seen over the API.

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
- `templates/closing_delay.yaml`: the Closing delay number, for PRs that touch the delay (`cdelay=S`).
- `templates/limit_switch_fake.yaml`: fake open and close limit switches for a `base_drycontact.yaml` build.
- `reference/recipes.md`: the proven cases, with plans and what each result looks like.
