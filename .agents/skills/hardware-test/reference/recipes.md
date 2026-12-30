# Proven test cases

Plans use `scripts/drive.py` tokens. On the bench build the count goes down when closing with Encoder
Reverse off: `dn` is a closing step, `up` an opening step. A full travel of the fake door is 120 cycles
(`fwd` closes, `back` opens), so a calibrated range is about 120 steps.

Real openers slow down near each limit, so encoder step gaps grow at the end of every full move. A full
travel therefore ends with a soft stop by default: 114 fast cycles, then 6 single steps 300, 500, 800, 1300,
2000 and 2600 ms apart (about 7.5 s). `soft=0` turns it off for a constant-speed burst; the half travels
(`fwdh`, `backh`) and timed `up`/`dn` steps are always constant speed, for wobbles and step counts. A plan
that models a full open or close by hand ends with growing gaps too. Since ratgdo/esphome-ratgdo#755 the
stop is reported 2 x the move's largest step gap after the last step (at least 2 s, at most 10 s), and the
first move after a boot uses the 10 s cap until a gap is learned. Do not assume constant step spacing.

## Calibrating the fake door

| Goal | Plan |
|---|---|
| Fully calibrated, door at CLOSED | `rev=0,reset,wait=2,fwd,wait=18,back,wait=18,fwd,wait=18,back,wait=18,fwd,wait=18` |
| Only the closed end learned | `rev=0,reset,wait=2,fwd,wait=18` (a `back` after it learns the open end too) |
| Uncalibrated | `reset,wait=3` |
| Mid travel | `backh,wait=4` from CLOSED |

These plans need `--no-position-check`: a burst is too fast for the position to be judged. So does a plan that moves the
door by less than 0.2 of its travel, such as most of the plans with a few steps under "Commands during a move".

Each `wait=18` covers the soft stop plus the longest stop watchdog; a shorter wait merges two travels into
one move. A burst is always a full travel. From mid travel it overshoots the end and extends that boundary, which
changes the range for every later case; go back to an end with timed steps, or recalibrate.

Opening and closing durations are learned only from a full move between the ends with no stop on the
way. From an erased flash the first close has no start end, so add a full close from OPEN after the
first full open before judging that a closing duration never learns (`Set CLOSING duration`). A
move-to-position row needs both durations first.

Each burst ends with `Encoder stopped: step=... min=... max=...` and, while learning,
`Encoder: initial lower(min) boundary set to N` / `upper(max)`, or `re-set ... boundary` when the same end
is reached twice before the other one. Later full moves log `CLOSED boundary snapped to N` within a step of
the learned end, or `boundary extended` past it.

### Calibration reset during and after a move

Rows from ratgdo/esphome-ratgdo#914. Press the real calibration reset button
(`button.press: ${id_prefix}_reset_calibration` from an on-device script), not a lambda, and take the
steps from the device too: the rows depend on where in the soft stop the press lands. The gaps grow, so a
reset inside a long gap or a second after the last step comes before the stop is reported.

| Row | Reset pressed | Check |
|---|---|---|
| After landing | 1 s after the last step of a full close | one `Encoder stopped`, CLOSED, the closed end learned at the count of the last step |
| After landing, one step back | as above, then one opening step 500 ms after the reset | CLOSED |
| Mid close | halfway, the door carries on | one `Encoder stopped`, CLOSED, the end at the last step |
| Inside the soft stop | in the 2000 ms gap | the same; an end learned before the last step means the move was cut short |
| At rest | door still at an end | state unchanged; a full close and open then learn both ends |
| After a Stop | right after ratgdo's Stop mid close, with and without two late steps | STOPPED, no end learned |
| Wobble at rest | one step off an end, no step back, reset 0.5 s and 1.5 s later; at both ends | state unchanged, no end learned, and the next command away from that end sends its press |

Every reset clears the calibration, so make a full open and close between rows. A step off and back does
not replace the wobble row: with no step back the encoder's last direction points away from the end.

## Door state from the encoder

- **Single step off an end (Y)**: at CLOSED `up,wait=6`; at OPEN `dn,wait=6`. The door stays CLOSED / OPEN.
- **Wobble back to the end (K)**: at CLOSED `up,dn@300,wait=6`. Stays CLOSED, no OPENING published.
- **Wobble past the limit, then reboot (AA)**: at CLOSED `up,dn@300,dn@300,wait=7,restart`, then read the
  boot (below). Expect `loaded cal min=<new> last=<new>` and CLOSED, not "Encoder moved while powered off;
  clearing calibration".
- **Motion while calibrating (AG)**: from uncalibrated, `up,up@300,...` (8 steps 300 ms apart) then 8 `dn`.
  The first moves report OPENING / CLOSING, and the stops still learn OPEN / CLOSED.
- **Steps are counted late**: ratgdo reads the encoder every 100 ms, so a step is counted up to about 0.1 s after it
  happens (20 to 115 ms measured). Time a command from when ratgdo counted the step
  (`Encoder: step=`), not from the step; near a limit use `millis()` (SKILL.md, Workflow step 2).
- **Encoder-only moves from the boot state**: steps with no command must still reach CLOSED / OPEN at the
  ends; check the published state, not only the count.
- **Say which boot state a row runs in.** A lone step from an end behaves differently on a board
  calibrated during this boot and one that loaded its calibration at boot: the first showed about 2 s of
  CLOSING / OPENING before ratgdo/esphome-ratgdo#871, the second ignored the step. Run the single step
  rows (Y, K) in both states, after a calibration and again after a reboot, and read the cover state
  and position in each, not only the boundary lines. On a
  Security+ build, also run encoder rows before the direction is learned: do them first, right after the flash
  was erased.

- **Encoder Reverse switched on at rest** (ratgdo/esphome-ratgdo#1189): with an encoder that counts the wrong way, reset the
  calibration, learn one end or both, and turn the switch on at OPEN and at CLOSED. State and position must turn at once.
  Then send a Close and an Open, restart, and move once more.
- **An encoder that turns on after the opener's CLOSED** (Security+): start the steps 0.45 and 0.85 s after the door. Sort
  the runs by how long after CLOSED the last step came, not by the start. Up to 0.5 s is the door settling; 0.7 to 1.2 s
  reads as moved by hand, with CLOSING again after about 0.6 s, on `main` too. Read Manually Operated soon, as it is off
  again 5 to 6 s later.

## Commands during a move

- **Position move, timer stop (Z)**: `odur=10,cdur=10,pos=50@500,up@300,...` with steps 300 ms apart
  for longer than the 5 s timer. Expect `Moving to position 0.50 in 5.0s`, `Door action: STOP` about 5 s
  later and STOPPED. Make the steps outlast the timer, or the encoder stop ends the move first.
- **Position stop past a limit, then reboot (AC)**: 4 steps above CLOSED, `cdur=180,pos=1@1000`, then 5
  closing steps 700 to 800 ms apart (the last one past the limit), `wait=6,restart`, then read the boot
  (below). The calibration must survive: `loaded cal min=<the stop count>` and CLOSED.
- **Sync during a move (AD)**: as Z with `sync` after 6 steps. Expect "Door moving; encoder keeps the door
  state", OPENING kept, the timer STOP still sent. Sync while idle (AE) changes nothing.
- **Stop during calibration (AF, AH)**: closed end only learned, then `open,up@300,...` (6 steps),
  `stop@100,wait=6`. Expect OPENING within the first steps, a STOP pulse, STOPPED, and no boundary learned
  from the stop; after `restart` and reading the boot (below), the open end is still uncalibrated
  (`max_cal=0`) and `last=` is the count at the stop.
- **Close while opening (AI)**: calibrated, `open`, 6 `up` 300 ms apart, `close@100`, then 6 `dn` starting
  2 s later. Expect STOP, STOPPED, then CLOSE (TOGGLE when no obstruction sensor was seen) and CLOSED.
- **Stop at the end, then a full run (AJ)**: 6 above CLOSED, `close`, 6 `dn` 300 ms apart, `stop@200`
  before CLOSED is published, then `up*119@1000,wait=8` (the steps take about 4 s and the stop watchdog
  2 s more). Expect OPEN at the end, not STOPPED.
- **Stop at the end of a move**: since ratgdo/esphome-ratgdo#1019 a dry contact encoder door that had no step for 500 ms
  at the end it moves to sends no press for a Stop and shows OPEN or CLOSED at once; before, the Stop pressed the button
  of a door at rest. Rows, opening and closing: a Stop 1 s after the last step (no press); the same after one step
  back, timed on both sides of the 500 ms (a press before, none after).
- **A door that runs past its saved end**: learn a travel 2 or 3 steps short of the real one. Send a Stop 1 s after
  the step before the real end, with the last step scheduled after the Stop: the Stop must send its press. Run it
  for any change that holds a Stop back; a build can pass every other row and still let the door run on here. Then
  let the door run to its real end without a Stop, and check that the end is learned and the next full move the
  other way ends right.
- **A door that starts the wrong way** (dry contact encoder, calibrated, from mid travel; ratgdo/esphome-ratgdo#1076):
  first step the wrong way 0.6 s after the Open or Close. Expect `Wrong direction detected` at 0.7 s, the STOP 0.5 s
  later and the command again about 2.3 s after the STOP, once the door rests. A Close with the beam blocked before the
  door goes up gets no STOP and no second Close, also not after the beam clears.
- **A Stop right after the press** (dry contact encoder): Stop 0.05, 0.1, 0.15, 0.2 and 0.3 s after an Open or Close,
  with a door that starts at once and one that starts 0.5 s late. Log the time of the second encoder step (0.17 to
  0.31 s after the press, or 0.68 to 0.80 s). Before it `main` refuses the Stop and the door runs on, 102 of 102;
  ratgdo/esphome-ratgdo#1158 is the fix.
- **A door that coasts** 1.0 and 1.8 s after a Stop, with slow steps: Stop again during the coast sends no second pulse.
- **The opener's report before or after the first encoder step** (Security+ with an encoder): the two take different
  paths (ratgdo/esphome-ratgdo#1155), so run both. Set the gap with `set_react_ms`, and log both times. Swapped wires
  are a case of their own: judge them with `scripts/move_check.py`.
- **HA Stop too early**: a Stop before OPENING / CLOSING is published logs "The door is not moving." and
  sends nothing; that is a test mistake unless the case is about it.

## Closing delay

Add `templates/closing_delay.yaml` to both builds and set the delay in the plan (`cdelay=5`). With the
obstruction fake idle (beam not started) the board has no obstruction sensor, so a Close logs "No
obstruction sensors detected. Close using TOGGLE." and the held-back pulse is a TOGGLE about 5 s later;
with the beam running it is a CLOSE. Start each case with `loglevel=Verbose` to see the pulses.

Since ratgdo/esphome-ratgdo#787 a Stop, Open, Toggle or position move during the delay logs
"Delayed action cancelled" and calls the held-back pulse off. Before it, the pulse still went out at the
end of the delay, so the door moved after the user had called it off. The cases, delay 5 s:

| Case | Plan (from the state named) | Expected |
|---|---|---|
| Close, Stop | at OPEN: `close,stop@2000,wait=8` | cancelled, nothing sent, no "The door is not moving." |
| Close, Open | at OPEN: `close,open@2000,wait=8` | cancelled; the Open at OPEN is ignored; nothing sent |
| Close, Toggle | at OPEN: `close,toggle@2000,wait=8` | cancelled, nothing sent |
| Close alone (control) | at OPEN: `close,wait=8` | the TOGGLE about 5 s after the Close |
| Position, Stop | at OPEN, `odur=18,cdur=18`: `pos=50,stop@2000,wait=8` | cancelled, nothing sent |
| Toggle while opening, Stop | at mid: `open`, 4 `up` 300 ms apart, `toggle`, `stop@1000` | cancelled, STOP, STOPPED, no late TOGGLE |
| Close, Position | at mid, durations 18: `close,pos=80@2000` | cancelled, OPEN, the timer STOP, no TOGGLE |
| Two Toggles while opening | at mid: `open`, steps, `toggle`, `toggle@1000` | the second Toggle calls the first off; nothing sent |

**Moved from elsewhere while a Close is held back** (ratgdo/esphome-ratgdo#1214). The simulated opener moves the door
without a ratgdo press (`fk::set_dir()`). Log each press with the door's real position. The control is a
row where nobody touches the door: there the Close must still go out.

| Row | How | Expected |
|---|---|---|
| Opened with a remote | partway, still OPENING as the delay ends, and OPEN before it ends | no press, ends OPEN |
| First press missed | Close, missed; Close again, held; then the remote opens | no press, ends OPEN |
| Limit switches | down and up again before CLOSED; stopped partway, then opened, delay 12 s | no press, ends OPEN |
| Position move held | to 30 %, opened with a remote, then an Open | no press and no STOP; the Open runs to the end |
| Close, then Toggle | at OPEN, and while a remote opens the door | the Toggle calls the Close off, no press |
| Toggle, then Close | the same two | at OPEN one press after a new delay; opened with a remote no press |
| Closed with a remote | still closing as the delay ends, and CLOSED before | no press |
| Switch that lets go | at OPEN, off for 300 and 800 ms with a Close held | say what each build does; at 800 ms it is a known limit |
| Restart during the delay | 2 s into it | no press after the boot |
| The next command | Close or Toggle at OPEN after a dropped one | goes out after its own delay |

On a real Security+ 2.0 opener, start from CLOSED: send the Close with a 60 s delay, then have the wall button pressed
once. A door that ratgdo stopped partway went down on the wall button. That opener ignored a CLOSE while the door opened,
so a late Close shows only once the door is OPEN. Its light stayed on when told to go off: do not use it as a signal.

A closing position move waits out the delay too, and since ratgdo/esphome-ratgdo#785 its timer starts
after the delay: at OPEN with delay 5 and durations 18, `pos=50` sends the CLOSE 5 s later and the
STOP 9 s after the CLOSE (before #785 the STOP came about 4 s after it, timed from the command).

On a board on a real opener the delay is saved; set it back to 0 (`cdelay=0`) at the end of the run.

## Position moves

Since ratgdo/esphome-ratgdo#791 a position request less than 1 s of travel from the current estimate
logs "Door is already at position X" and sends nothing. Before it, such a move went out, its STOP came
before the opener had taken the move, and a real door ran to the end (ratgdo/esphome-ratgdo#314). Work the travel time
out from the learned durations (read `opening_duration` / `closing_duration` first): with a 16 s close,
a 5 % close is 0.8 s (skipped) and 10 % is 1.6 s (moves). Repeat the same position after a move to get a
0 s request. On a Security+ 2.0 opener a 1.4 s move stopped within 0.3 % of the target.
On Security+ 1.0 the end positions come in steps of about 10 %, on `main` too, since the state is read every 0.8 s.

### Learned durations

Rows from ratgdo/esphome-ratgdo#1207, each from both durations at 0 and with a model door of known travel times:

- A full open and a full close, a second pair, then a restart: learned, and kept.
- An open stopped partway and then finished, and a close that turns around: not learned.
- A Stop near the open limit that the opener ignores (dry contact without an encoder), and a Stop during a close that it
  ignores (Security+ 2.0): not learned, and the next full move is.
- The clock starts again at 0 during a move. Both builds start `millis()` 40 s before 2^32, with the same test change. Log
  the clock on both sides of the wrap. A build that fails learns about -4294960 s.

## Dry contact with a simulated opener

`templates/drycontact_opener_fake.yaml` runs a single-button opener on the dry contact board itself: it
reads ratgdo's button output every 10 ms, moves a 12 s model door that slows near each end, drives the
limit inputs (or the fake encoder on an `_enc` build) and pulses the obstruction input. Rows run from an
on-device script, so command timing does not depend on Wi-Fi; the model logs every press with its
length and the gap since the last one, each door move, and ratgdo's cover state next to the model's real
position, all on the device's clock. Erase the flash before a run that judges learned durations or the
encoder range.

The model: a press while moving stops the door, a press while stopped runs it the opposite way of the
last move. For an Open while closing, a build with an encoder presses again once the door is at rest,
so the door ends OPEN. Without an encoder ratgdo sends one press, because it expects a single-button
opener to reverse: the model stops there and the door ends STOPPED. That is a model difference, not a
finding; `fk::g_close_reverses = true` models an opener that reverses.

`fk::ignore_presses(1)` makes the opener miss the next press, `fk::g_refuse_blocked = true` makes it refuse to go down with
the beam blocked. Without the second one it goes down and logs `DOOR goes down with the beam blocked`.

Row design:

- **First press missed, then the door moves from a remote**, dry contact with an encoder: `fk::ignore_presses(1)`, an Open or
  Close from partway, and 5 and 60 s later the door starts the other way by itself. It must run to its end with no press.
  Controls, which must still be turned: a door that starts the wrong way 0.6 and 1.6 s after the command, and one that
  turns 0.8 s after it started right. A first encoder step read more than 2 s after
  the press is left alone, a known limit. `main` before
  ratgdo/esphome-ratgdo#1216 stops the remote's move and turns the door.
- **First press missed, then a second command** (Stop, the opposite one, the same one) at 0.5 s, with the beam clear and
  blocked, and with an opener that ignores the beam and one that refuses to close. List every pulse and which way the
  door starts.
- A "called-off waited press" row (Open, then Close inside the release gap) must start from a door
  stopped mid-travel. At an end the second command arms nothing, and the row tests the double command
  case instead.
- The STOP of a move to position is timed from when the move's own press goes out: the distance left
  then times the learned duration (`move_ms_()`), so a 50 % close with an 18 s duration stops 9 s later.
  A deadline that is already due waits behind the press still held, and goes out at its release (about
  0.6 s). Work out which case a row hits from the press-out time and position before placing a beam break
  that must land before the STOP.
- The model reads the button from ratgdo's output pin. When a board needs another `uart_tx_pin`, change the pin in
  `drycontact_opener_fake.h` too, or it never sees a press.
- Take obstruction ON and OFF times from the generator's own `BEAM` lines (when the beam was actually
  blocked and restored), not from the script's timings.
- The wall button and ratgdo share one line. A wall press inside ratgdo's 0.5 s press cannot be told apart from
  it, and ratgdo ignores one that is already down when it reads the line again 0.1 s later. Start it 0.7 s or
  more after ratgdo's press began, unless the row is about the overlap.

## Limit switch builds

A `base_drycontact.yaml` build with `templates/limit_switch_fake.yaml` reads the door from the two limit
inputs. Since ratgdo/esphome-ratgdo#755 a STOP with neither limit active reports STOPPED 2 s after the
pulse, Sync keeps STOPPED, and a door that settled to STOPPED gets no second pulse from a later Stop.

The dry contact configs take a `discrete_controls` substitution. The default `"false"` is a
single-button opener: OPEN, CLOSE and STOP are all a press of the one button, so a pulse sent to a door
at rest starts it and a second Stop can restart it; count the pulses in every case. `"true"` is for an
opener whose separate Open and Close terminals are wired to the discrete outputs; build both values when
the PR touches how commands become pulses. A press that starts less than 500 ms after the previous press
started merges into it (known `main` behaviour, the timings of ratgdo/esphome-ratgdo#806): space presses
further apart unless the case is about that.

With `"true"`, after a Close at OPEN and an Open soon after it, let go of the open switch within 1.4 s of the Open. ratgdo
reads the switches again 2 s after OPENING, and a release that registers later, after the 500 ms `delayed_on_off`
filter, reads as OPENING, OPEN, CLOSING, OPEN, on `main` too (let go at 1.48 s: no CLOSING; at 1.51 s: CLOSING).

Both limit switches on (one stuck or shorted) must read OPEN, never CLOSED, since at CLOSED a press goes out with the
beam blocked too:

- at OPEN, short the close switch;
- a sync with both on;
- a restart with both on;
- the open switch stuck on, a Close, then the close switch turns on.

After each, the door reads OPEN and a Close with the beam blocked sends no press.

On a limit switch build, right after a boot and until the open limit has been seen, ratgdo never
publishes CLOSING, so a first case that judges a close is INVALID. Do one full move before the first
judged case.

Limit inputs are filtered by `delayed_on_off: 500ms` and are active low (low means the limit is on). To
land a limit report at a set time after a command, drive the input 500 ms before that time (low 200 ms
before the Close for a report at +300 ms).

A simulated door must let go of its switch as it leaves the end, and real switches differ in when they do. Script
the release: early (0.3 s after the press), and late (1.0 and 1.6 s), plus the filter above. A door
that is stopped before its switch lets go never reports leaving, so do not make the row wait for it.

## Comparing a refactor

For a PR that should not change behaviour, compare the compiled code of every board yaml in the repo: two boards
of one protocol and chip can differ. If that is too many builds, cover at least dry contact, Security+ 1.0 and 2.0,
each with and without an encoder, on an ESP8266 and an ESP32 board, and say so in the report. Run the board test
on a board whose code differs.

1. Build both sides from the same ESPHome and the same yamls. When the base lacks a yaml change the PR's
   branch already has, use the PR's yamls on both sides. Compare a stacked PR with its parent's head.
   Build at the same path (SKILL.md, "Reporting"), as paths end up in the image.
2. `scripts/compare_code.py A B`. "identical" ends it for that variant.
3. Otherwise `scripts/function_diff.py A B`, and read every function it lists with `--show`. Explain each
   changed value under `constants` too: most are log line numbers, but a timeout or a command looks the same.
   `offsets` is what a class member that moved leaves behind: check each shift against the layout change. Small
   functions can grow by about 5 bytes each when a member moves past what the short instructions reach.
   For each log line number, check that both sources have the same log call at those lines. A smaller number can make a
   function 1 byte shorter. On an ESP8266 the sections of flash strings carry the line number in their names.
   Pair a function that moved to another class with `--moved` (part of the mangled name, old=new), so
   its body is compared instead of listed as removed and added.
4. Write "identical" only when nothing but log line numbers differs. Swapped tests, another instruction
   size or a changed order are "equivalent" at best, and the report says why. A control-flow comparison
   that accepts equivalent paths once hid two swapped tests that the plain diff showed.
5. Compare the board runs with `scripts/capture_diff.py PARENT PR --end REGEX`. Blank what differs from run to
   run with `--mask` (an estimated position, a fake door's count), and nothing else.
6. Report flash and RAM per variant. Four bytes of code can cost 16 in the image from alignment, so give
   the function that grew. For a changed class give the size of the hub object too (`nm -S`, in `.bss`): 4 bytes less
   there read as 0 or 8 in the total.
7. For a PR that should change no entity, list every entity with its value after the boot and after a full open and close,
   set each number, restart, list them again, and compare line by line (`scripts/snapshot.py`). Leave out only what is
   random for each erased board, such as the client ID, and name it.

- For a PR that only reformats, a token comparison of the source (comments and whitespace left out, strings and
  preprocessor lines read by eye) can replace the machine code comparison. It does not replace the board test
  (SKILL.md, ground rule 4).
- A PR that touches a saved struct: same size, field order and offsets, same preference key, same length
  in the load and the save. Then calibrations survive the update.
- A PR that removes timers or subscribers: every timer id still unique, set and cancel use the same id, and
  no "no room for a subscriber" error at boot with every optional entity in the build.
- When a parent's fix is merged forward, diff the functions the finished rows ran through. Only rows
  whose code changed need a rerun, and the report names the head each row ran on.

## Saved settings and reboots

- **Reading a reboot**: `restart` is the last token of a plan, because the connection ends with it. The boot
  lines (`loaded cal min max last`, `Encoder moved while powered off`) are logged before the API is
  back, so read them from the serial capture that runs across the reboot. Then run
  `drive.py HOST wait=3` once the device answers: its first STATE lines are the door state and the count
  after the boot sync.
- **Reboot at CLOSED / mid travel**: `restart` and read the boot as above: `loaded cal min max last`, the
  `Encoder: step=... dist_closed=... dist_open=...` line from the boot sync, and the published state.
- Since ratgdo/esphome-ratgdo#928 the count is saved wherever the door stops. Before it, a stop mid travel
  with both ends learned was not, so a reboot showed the last saved end (ratgdo/esphome-ratgdo#925).
- **Steps right after a boot**: with steps from 0.1 s after the start, the number counted differs between the chips.
  Compare the builds on one chip.
- **Calibration preferences across an upgrade**: calibrate on `main`, flash the PR without erasing, check
  `loaded cal` matches. Repeat with the reverse switch on. Say which firmware made the starting state: a stop
  partway saved by a build from before #928 comes back as the end. To start the parent and the PR from the
  same bytes, read the flash once after calibrating and write that image back before each upgrade
  (`esptool read-flash` at 921600 baud; 4 MB takes over 5 minutes at 115200).
- **A wrong value that is already saved** (ratgdo/esphome-ratgdo#1209): let the old build save it, then write the fix over it
  without an erase: `bench_chain.py run DIR PORT erase:old:S over:fix:S over:main:S`. Read the value after the update, after
  a second restart, after the next full move and after one more restart. Then write `main` over it: only that shows
  whether the value in flash was replaced or just ignored. Run `main` over the same wrong value as the control, and the
  fix over good values that are not defaults (durations, client ID, rolling code, delay, distance).
- **Position shown before the first report**: since ratgdo/esphome-ratgdo#976 a Security+ build shows the saved
  position after a restart until the opener reports; before it the cover started as open. Hold back the fake's
  first report and read the first cover state that an API client gets.
- **Moved while powered off**: a saved count outside the calibrated range at boot clears the calibration
  ("Encoder moved while powered off; clearing calibration"). A case that ends past a limit must widen the
  limit before saving, or the next boot clears it.

### Updates on an ESP8266

For a PR that adds, removes or moves a saved value, or moves code that creates one (ratgdo/esphome-ratgdo#1032 to
#1034). Run "Calibration preferences across an upgrade" (above) as `main`, PR, `main`, PR, and add:

- **List the slots first**, type, length and offset in order, on both builds, with and without an encoder. Only the
  key of the Wi-Fi slot may differ; it changes with every build.
- **An older ESPHome**: run the update on a release from before
  [esphome#23841](https://github.com/esphome/esphome/pull/23841). A PR that shifts the order loses settings only
  there. If the slot lists differ, run it on a newer ESPHome too.
- **A control that must fail**: the `extra_pref` build from "One preference more" (below) has to lose the settings on
  the older release. If it does not, the test cannot see a loss.
- **Values that are not defaults**, such as a position partway and Encoder Reverse on: a lost position reads as 0,
  the same as a closed door. Before a USB flash wait 65 s for the save.

### Encoder boot cases

`templates/encoder_boot_cases.yaml` in the D1 mini bench build (`bench_drycontact_enc.yaml`) calibrates a 36
step fake door and restarts the board through four saved states. Erase the flash, then capture 12 minutes. A
boot can log `loaded cal` twice, because an encoder build sets its encoder up twice. The first line shows an
old count; read the last one:

| Boot | Saved | `loaded cal` ... `last=` | First `SNAP` after the boot |
|---|---|---|---|
| 1 | at CLOSED | the `min` | CLOSED, pos 0.00 |
| 2 | at OPEN | the `max` | OPEN, pos 1.00 |
| 3 | partway, 21 of 36 steps open | 15 below the `max` | STOPPED, pos 0.58 (the last saved end before #928) |
| 4 | outside the ends | 5 below the `min` | `Encoder moved while powered off; clearing calibration`, then both ends learned again |

- **One preference more**, on an ESPHome with esphome#23841 (on an older one this build loses the settings, see
  "Updates on an ESP8266"): a build that creates one more preference finds ratgdo's a slot further on. After the cases
  above, flash the same build plus `components/extra_pref` (as `external_components`, then `extra_pref:`) without erasing,
  and capture the first 30 s. Nothing else may differ: the boot cases' own globals take slots too. The last
  `loaded cal` must show the count saved last. An older one is the fault that ratgdo/esphome-ratgdo#959 is for.
- **A script with phases across restarts** must wait after each boot before it moves the door, and stop when it
  asks for the restart: the board runs on for about 1 s, and a phase that falls through into the next one moves
  the door in that second and spoils the saved count.
- **State the yaml cannot reach**: a struct derived from `RATGDOComponent` can read a protected member through
  a cast, as `encoder_boot_cases.yaml` does for the saved calibration. Do not create a second preference
  object for it: on an ESP8266 that takes the next slot.

**Limit switch boot states** need no driving pins, so nothing glitches during the boot: give the limit inputs
pins that the D1 mini itself holds. D8 has a pull-down on the board (limit reached), D3 and any input with its
pull-up are high (not reached). Set `dry_contact_open_pin: D8` with `dry_contact_close_pin: D3` for OPEN, the
other way round for CLOSED, two high pins for neither, and move the discrete outputs off those pins.

### Power-on

- Add `templates/boot_proof.yaml` to both builds. A power-on counts only when its line `app up=` comes
  afterwards: about one hub power-on in eight left an ESP32 board waiting in its bootloader until the serial
  port was opened, and a pin that the app never set up looks like one it released.
- Opening the port can reset the board, on some USB bridges even with `serial_capture.py --released`. The
  first `app up=` must be longer than the port has been open; if it is not, read the lines over the network
  (`esphome logs`) instead.
- `cold=1` proves a power-on on an ESP8266 only. An ESP32 also reads `cold=1 reset_reason=1` after a reset
  through its EN pin, which is what a serial port does; a software restart reads `cold=0` on both.
- The ESP8266's ROM talks at 74880 baud. A reader that follows it must go back to 115200 for the app, after an
  OTA too: left at 74880 it looks as if the board never booted. Try the API before calling a boot failed.

### A restart before ratgdo's setup

Another component can ask for a restart before ratgdo's `setup()` has run. ratgdo's `on_shutdown()` is then called first,
with nothing set up. Run this for changes to `setup()`, `on_shutdown()` or the pins, on every protocol. The
crash was seen on an ESP8266 with Security+ 1.0 and 2.0.

- Put `factory_reset:` with `resets_required: 3` and `max_delay: 10s` in a package listed ahead of ratgdo's, or give it
  `setup_priority: 1000`; run both. In the main yaml with ratgdo as the package, as the stock configs
  are laid out, it is set up after ratgdo and `main` does not crash.
- Reset the board three times through its reset line, each within 10 s of the last boot.
- A run counts only when the log shows `incremented count to 1`, then `2`, then `Reset count reached, factory resetting`
  before ratgdo's banner (the ASCII art at the start of its `setup()`) in that boot.
- Expect no crash, and a normal boot after it with the count back at 0. `main` at 643eaab2 crashes in
  `on_shutdown()` with exception 28, on a pin pointer that is not set yet: 3 of 3 with each
  layout on Security+ 2.0, and 3 of 3 in the package on Security+ 1.0.
- The reset erases the saved settings: run it last, or calibrate again.

## Obstruction

`templates/obstruction_fake.yaml` (`press=beam_clear`, `press=beam_blocked`): the obstruction sensor goes
off or on within about 100 ms. ratgdo counts LOW pulses per 50 ms: more than 3 is clear; none with the
line high is blocked, once the line has been awake (not held low) for 700 ms. Check "No obstruction sensors detected" is not logged while
the fake pulses, and that a build without the fake reports the input as absent.

- **Commands with the beam blocked**: score them by AGENTS.md, "Door commands with the beam blocked", which also
  lists the protocols that do it so far. Check each press against the fake door's real position.
- **Beam rows** take the state from the Obstruction entity. Its times are 16 bits long, so include a break of 80 s that
  crosses 65.5 s of uptime, and one that starts after it.
- **The opener's own report** (Security+): build with `input_obst_pin: none`, because a beam sensor found on the
  pin overrides it. The packets are in "Battery and beam reports".
- A D1 mini that makes its own beam pulses also stalls them while it saves settings, so expect a blip then.
- **Rows about missing or slow pulses** need the rate of a real sensor, about 16 pulses per 50 ms (one every 3.1 ms).
  `obstruction_fake*.yaml` gives only 7: shorten the timer period in `obstfake.h` (whole ms) or `obstfake_esp32.h`. To see
  stalls, keep the longest time between two calls of `obstfake_tick()` and log it from an `interval`.
- **Distance and vehicle entities**: the real sensor's library is a download. A local component with the same
  sensor schema and no library lets a script publish distances into the build.
- **A gap in the pulses while closing**: since ratgdo/esphome-ratgdo#687 a single short gap while a dry
  contact door closes reports a short obstruction. The fake beam on an ESP8266 can stall 28 to 44 ms and
  cause exactly that, so log the generator's own stalls before blaming the firmware.
- **Input pulls on ESP32**: GPIO4 is an RTC pad; read its pull-up / pull-down from
  `RTC_IO_TOUCH_PAD0_REG` (RUE / RDE), not from IO_MUX.
- **Real Security+ 2.0 safety eyes** sleep while the door is closed (no pulses, a steady line), so check
  a beam break with the door OPEN and still. With the door closed at boot, ratgdo still logs
  `Obstruction state=` when a status packet changes it: it learns the pulse sensor only from beam pulses, so check
  the obstruction state only after a door move. With the door open, a
  hand in the beam reads obstructed within about 0.1 s and clear about 0.1 s after it is taken away
  (ratgdo/esphome-ratgdo#645), and the opener turns its own light on when the beam breaks.

## Security+ 1.0 with a fake opener

A spare ESP32 plays the opener on the real 1200 baud 8E1 line, so the Security+ 1.0 door logic runs
without an opener. Build the ratgdo side from a stock `*_secplusv1` board config (add Wi-Fi credentials;
ratgdo's own line inversion stays as it is).

- Wiring (3.3 V on both sides): fake TX to the board's `input_gdo_pin` (D2 on the D1 mini builds), fake RX
  to `output_gdo_pin` (D1), grounds together. Flash `templates/secplus1_fake_opener.yaml` (set `variant`
  and the two pins) to the spare ESP32.
- On a classic ESP32 (ESP32-D0WD) set `wifi: power_save_mode: none` in the test builds; with the default
  its API log lines arrive in bursts up to 3 s late, which breaks the event triggers below.
- With no wall panel on the line, ratgdo switches to wall panel emulation about 35 s after boot and
  sends the status queries itself. The fake's log shows `rx 0x38 -> door 0x05` about once a second when
  the line works.
- `scripts/secplus1_door.py RATGDO FAKE SCENARIO OUT` runs one case and appends the timeline. Every
  status passes through `Door maybe <state>, awaiting confirm` before `Door state=<state>`.
- A scenario that starts STOPPED first has the fake report OPENING: ratgdo has to see which way the door moved
  last, since that decides what the next toggle does.
- The run checks its own result against the table below: `END fake door=...` (exit 0) is a pass, `END FAIL` the
  wrong toggles or end state, `END incomplete` a run that proved nothing. A control from an older build is meant
  to end in `END FAIL` in the rows that say so.
- ratgdo logs `Door state=` only when the state changes. A door that a run finds and leaves in one state logs
  none, so a check that waits for that line fails without a fault: take the state from the `Door action` line.

| Scenario | Expected on main (2026-12) |
|---|---|
| `open_close_from_ends` | one toggle each way; OPENING, OPEN, then CLOSING, CLOSED |
| `open_from_stopped` (a toggle stops a closing door) | three toggles: start (door closes), at CLOSING (stops), at STOPPED (opens); then OPEN |
| `stop_while_closing` (a toggle reverses a closing door) | `Door action: STOP, door state: CLOSING`, a toggle (reverses), a toggle at OPENING; STOPPED |
| `close_while_opening` | a toggle (STOPPED), a toggle at STOPPED; CLOSING, CLOSED |
| `open_from_stopped_no_reply` | one toggle, then `Door state callback expired, clearing` about 2 s later, no second toggle |
| `open_then_close_while_closing` (the fake reports the Open's second, stopping toggle 0.5 s late; the Close comes 0.1 s after that toggle, before ratgdo reads STOPPED) | since ratgdo/esphome-ratgdo#998: `Door action: STOP` for the Close, 5 toggles, CLOSED. From ratgdo/esphome-ratgdo#792 until then: 2 toggles, STOPPED. Before: a stale third toggle at STOPPED and the door opens |
| `open_then_close_before_closing` (the Close goes out as the fake hears the first toggle; incomplete when ratgdo had already read CLOSING) | since ratgdo/esphome-ratgdo#972: 1 toggle, CLOSED; the Close logs `Dropping the rest of the previous toggle sequence` and no `Door action`. From ratgdo/esphome-ratgdo#792 until then: 2 toggles, STOPPED. Before: 4 toggles and the door goes OPENING |
| `stop_then_close_while_closing` (a toggle reverses a closing door; the Close 0.3 s after the Stop's first toggle) | 3 toggles: reverse, stop at OPENING, the Close's toggle at STOPPED; then CLOSED |

A case that needs a command inside a short window waits for an event, not the clock: a command delay of
`"T1+0.3"` is 0.3 s after the fake heard the first toggle, `"DCLOSING+0.1"` 0.1 s after ratgdo logged
`Door state=CLOSING`. If that state came and went inside a burst of late log lines, the window has
passed (or the line was a stale one): the run stops as incomplete with `not sent: CLOSING was not
ratgdo's current state after the trigger` instead of sending the command against the wrong state; rerun
it. Times from the start drift by half a second between runs, which is the whole
window. The `lag2` reply mode reports the state from the second and later toggles 0.5 s late; much
longer and ratgdo's 2 s wait for the next state expires first, so the sequence under test never runs.

The fake's Wi-Fi can deliver a new door state late: 1.7 to 6.2 s in one run, past ratgdo's own timeout. The run
counts from the fake's `status set to` line, starts the commands only after a query was answered with the
starting state, and is incomplete when a state took over 1 s to reach the fake. Rows of your own need the same:
a state sent is not yet a state reported.

Compare main and the PR by the toggles (`Sent byte: [30]`), the `Door action` and `Door state` lines;
lines from the two devices can arrive in a different order, and position estimates depend on the
durations the board has learned.

- **Stray bytes**: `Ignoring byte` is logged at Verbose, so the build needs `logger: level: VERBOSE` and the Log
  level select set to it. A byte that the panel's next one follows within 100 ms is not a lone byte: go on
  until enough were really dropped.
- **Noise on the bench wires**: one ESP8266 rig read about 16 stray bytes a minute (about 40 per 1000, mostly FF) on the
  PR and on `main`, so a row that wants no `Ignoring byte` fails by chance. For a change to the packet reader, replay
  both boards' logged bytes, with their times, through both readers with `tests/door_control/door.py`, and add random
  bytes and gaps: the two must give the same packets and the same `Ignoring` and `Discard` lines.
- **Matched timing**: compare two builds only on tries where the second command reached both after the same
  delay. One that came 0.35 s late on one build and 3.2 s on the other read as a behaviour change.
- **The command queue burst** (ratgdo/esphome-ratgdo#868) is a standing row for any change to the
  queued command path: Open, then Close, a light toggle and a lock toggle together 1.2 s later, or swept
  0 to 700 ms after `Door state=OPENING`. Send the burst only after ratgdo logged OPENING: one sent before
  sends no STOP at all and tests nothing. A STOP still pending expires 2 s later by the clock, and under
  emulation the queued light and lock bytes take poll slots in that window, which is why the row needs
  them and not the Close alone.
- From STOPPED the fake opener runs the other way from its last move, as a single-button opener does
  (after OPENING, a press closes). Read the end state against that, not against a fixed direction.
- While the door state is unknown an Open, Close or Stop sends no press; use a Toggle.
- "The opener stops answering" timings read from the fake's log lines spread about 0.2 s either way,
  because those lines arrive over Wi-Fi. Measure from the fake's own line, not from the command.

In the reboot + command case a press can start inside the panel's first byte (quiet time -11 to
-17 ms) on `main` too, so one such press is not a PR failure: compare the quiet-time histograms of the
PR and `main`.

**Press rows on an ESP8266** (ratgdo/esphome-ratgdo#1026): the fake sends the echo of ratgdo's bytes itself, and late.
When an Open met a panel poll, a false Button event came on both builds (5 of 18 tries each, none in 4 between polls).
The late echo is the likely cause, so run the row on `main` too and note where each press landed.

### Aimed tries

A row that needs an event inside a few 100 ms misses it in many tries. Score each try on what happened:

- Take the times from the opener: its report of the new state against ratgdo's press as it arrived. Name the tries
  that missed the moment and why (reported too early, event after the second press, press lost, which means that it is
  not in the opener's own list), count them for each build, and give their end state. They are neither failures nor
  passes.
- A lost release leaves the opener holding its button, and the first press of the next try does nothing. Have the fake
  log both, and start a try only with the button up.
- Behind a 0x37 panel plan for 1 hit in 2 tries. Its polls also collide with ratgdo's bytes: 39 of 763 presses in one
  run, none of 183 with an 889LM or panel emulation. That takes opener, panel and ratgdo on one line; on separate wires
  nothing collides. Repeat a try with a garbled byte on both builds, and count those too.
- A command that waits behind a Stop expires 2.5 s after it on 1.0. Give the time from the Stop to the byte that
  reports the stop, and sort the tries by it: with the line busy 1.8 s and a 0x37 panel, every build drops the command.
- Set up until it worked: a Close that teaches the duration can be lost as well, and then every position move is
  refused. Repeat the full moves until both durations are there.
- **Positions and encoder rows**: let ratgdo emulate the panel, and start after its search (SKILL.md, "Invalid runs").
  With a simulated panel about 1 press in 12 is lost on every build, and the row ends somewhere else.

**The wall button stops the door behind a Stop** (ratgdo/esphome-ratgdo#1276): a door with 4 s of travel, and an opener
that stops on a press. As it reaches 100 %, not yet reported, send a Stop and 40 or 300 ms later an Open, both from an
on-device script. The Stop's press sends the door down. Press the wall button 60 to 650 ms after the first CLOSING, with
the line free and busy for 0.9 and 1.8 s. A try counts when the opener reported the stop before ratgdo's second press.
Before #1276: STOPPED in 36 of 36, the Open was lost; with it OPEN in 38 of 38.

**A lost Stop near the top, beam blocked** (ratgdo/esphome-ratgdo#1267, #1274): Close from OPEN, the opener misses the
next press, and a Stop goes out 0.2 s after the door starts. Then the beam turns the door.

- Aim the turn just before the second press: 0.18 to 0.24 s after the Stop with an 889LM, 0.3 to 1.0 s with a 0x37
  panel. Run it with an opener that stops on a press and one that turns.
- No press may start the door down. Before #1274 one did in 16 of 48 tries on ESP8266 and 9 of 48 on ESP32, but only in
  2 of 48 with turns spread over 0.1 to 1.2 s.
- Controls: the same Stop with a clear beam, a Stop of an opening door, and a second Stop after the turn.

**No beam sensor**: ratgdo takes the beam from the opener's 0x39 answers. Set both the opener's answer and the pin, or
the state flickers on every build.

### Lock and light commands

Rows from ratgdo/esphome-ratgdo#1025. The fake has `set_light` for the light state and `send_byte` for a press at the
wall panel (light 0x32 then 0x33, lock 0x34 then 0x35), but neither changes the other. The lock state is bit 3 of the
0x3A answer (set means unlocked), which `set_light` overwrites. Add what the fake lacks: set the lock state, toggle
the light or lock on a press, ignore the next press, and hold the line busy (not with 38, 3A and 39: ratgdo
takes them for a panel, stops polling and can show an old door state; "Wall panels" below). Start each row from a known
state that ratgdo already shows, and compare the state at the opener with the entity at the end.

- Lock twice 100 ms apart: one press, ends locked. Before #1025 two presses, and it ended unlocked.
- Lock, then Unlock 1 s later and 10 s later: two presses, ends unlocked.
- Lock and Unlock in one script; Lock, then Unlock 300 ms later with the line busy for 2 s: no press.
- Lock, Unlock, Lock 30 ms apart: one press, ends locked. On a free line the first press is already out after about
  40 ms and the other two cancel; with the line busy for 1.5 s the one press goes out when it clears. Run both.
- The opener ignores one press: the entity goes back by itself after about 6 s, and a later Lock works.
- The wall panel changes the lock, also 1 s after ratgdo's own press: the entity follows.
- Releases: a light press is followed by two, a lock press by one, 3.5 s later. A check that wants two for the lock
  fails on every build.
- Light triggers: `on_turn_off` runs once at every boot, on `main` too. Leave the boot out of the row's count.
- Light On from off: one press, ON at once. On, then Off 100 ms later: a second press 0.75 s after the first, ends off.
  The wall panel turns the light on: the entity follows in about 1.4 s.

### Wall panels

ratgdo looks for a wall panel for 35 s after boot, and emulates one 36 s after the search starts. It counts one as found once it decodes the door or
light state from the panel's polls, or hears a 0x31 while still looking; otherwise it emulates one
(`No wall panel detected. Switching to emulation mode.`) and polls 38, 3A, 39 every 250 ms itself.
While it emulates one, five polls it did not send within 3 s also count as a panel (`Wall panel
detected`). Once a panel was seen, ratgdo emulates none until it restarts, not even after a Sync.
Model a panel the way the issue logs show real ones, or the case tests something no install does.

Presses go out in ratgdo's own poll slots (about 260 ms) when it emulates the panel, so on a real opener
a release lands about 520 or 780 ms after its press. Behind a 0x37 panel the lock press waits for the next
0x37 poll (a 1.29 s cycle).

**A 0x37 wall panel.** Some digital panels poll 0x37 and the opener does not answer ratgdo's 0x38
status queries behind them. `set_panel_0x37` (true) turns the fake into one, from the capture in
ratgdo/esphome-ratgdo#723: `37 40 53 3A 39` every 1.3 s with the opener's answers (`37 02`, `40 00`, `40 80` while the motor runs,
`53 20`, `3A` with the light status, `39 00`), and 0x38 queries logged as `rx 0x38 unanswered (0x37 panel)`. ratgdo finds
the panel from the light state in the `3A` answer, so no emulation starts. The door state never
decodes, since the opener does not answer 0x38 behind such a panel (#723), so `Discard incomplete
packet: [38 ...]` every 10 s and `Triggering sync failed actions.` about 50 s after boot are expected;
turn `set_panel_answers` on when a case needs the door state, and then wait at least 14 s for it
(ratgdo's idle 0x38 lands on the fake's 1.29 s cycle about every 11.6 s). After every 0x37 ratgdo
injects a 0x38 while it thinks the door moves, otherwise about every 10 s, so count the `rx 0x38`
lines per 20 s to see the rate.

Every 0x3A answer (the opener's, the 0x37 panel's and the standard panel's) reports one light
state: on (0x5C) from boot, `set_light` (false) for the 0x58 light-off traffic #723 shows at idle.

**A standard (889LM style) panel.** `set_panel_standard` (true) polls 38, 3A, 39 in turn every 250 ms,
each answered as the opener answers. On from before ratgdo boots, ratgdo finds it from the decoded
states. After a power cut an 889LM can take from 30 s to several minutes to boot (its battery charges
first; ratgdo/esphome-ratgdo#235, #272, #311), so turning it on 40 s or more after ratgdo boots
tests the handover: ratgdo logs `Wall panel detected` and stops emulating within a few seconds (with
`emulate_wall_panel: always` it goes on; with `never` it sent no polls before, and logs nothing). The fake logs each of the panel's answered 0x38 polls
as `panel 0x38 -> door 0x05` as it sends them, so `secplus1_door.py` accepts them in place of ratgdo's
own queries only when ratgdo also logged a decoded `Door state=`; the door scenarios then run with
this panel on.

A panel can drop out for a few seconds and come back: an 889LM browns out and reboots when ratgdo
transmits (ratgdo/esphome-ratgdo#336, #460). Model that as `set_panel_standard` false, then true a few
seconds later; no emulation should start. Do not model a panel that only polls 0x37, or one that goes away for good
while ratgdo runs: neither shows up in the reports.

**Search, Sync and emulation** (ratgdo/esphome-ratgdo#1277). Count the searches, the emulation starts and the line
`Wall panel detected` from each start. A search for "panel detected" counts `No wall panel detected` as well:

| Row | Expected |
|---|---|
| Boot with a panel | found in under 2 s, no emulation |
| Boot without one | one search, emulation once, 36.0 s after the search starts |
| No panel, Sync 12 and 25 s after the boot | the search starts over, emulation once, 36.0 s after the Sync |
| Sync while it emulates | one search, emulation once, 36.0 s later |
| Sync with a panel found | nothing |
| No panel, Sync at 20 s, a 0x37 panel at 25 s | found within 2 s, no emulation in the next 50 s |

After every emulation start count each kind of poll at the opener for 10 s: about 13, one every 0.75 s. Twice that
is a second emulation.

Back to the 0x37 panel:

- A toggle sets "door moving" only from a known STOPPED, OPEN or CLOSED state. With a panel that never
  answers from boot the state stays unknown and a Home Assistant toggle changes nothing. Turn
  `set_panel_answers` on for about a minute after boot so ratgdo reads the state, then off before the
  case. A toggle press seen on the bus (0x30 then 0x31 by `send_byte`) sets it from any state.
- Since ratgdo/esphome-ratgdo#794 "door moving" expires 100 s after the last sign of motion
  ("No door-at-rest status after the move; polling at the idle rate"); before it the injections never
  stopped.

## Security+ 2.0 with a fake opener and encoder

Two classic ESP32 boards run the Security+ 2.0 door logic of an encoder build without an opener: one
is the ratgdo (`templates/bench_secplus2_enc.yaml`, `v25board_esp32_d1_mini` with `base_enc.yaml`), the
other plays the opener (`templates/secplus2_fake_opener.yaml`). It was built to test the command queue
and the encoder path of the "door never left CLOSED" mark (ratgdo/esphome-ratgdo#802, now on `main`).

- **Wiring** (3.3 V on both sides): ratgdo D1 (GPIO22, TX) to the fake's GPIO21 (RX), ratgdo D2 (GPIO21,
  RX) to the fake's GPIO22 (TX), grounds together. Both sides invert the UART, as the real board does.
- **The ratgdo build** drives its own encoder pins (D5 = GPIO18, D6 = GPIO19) with
  `templates/fake_encoder_esp32.yaml` and pulses D7 with `templates/obstruction_fake_esp32.yaml`, so
  ratgdo finds an obstruction sensor and a Close goes out as CLOSE. Copy it next to a secrets.yaml with
  `fake_encoder_esp32.*` and `obstruction_fake_esp32.yaml` / `obstfake_esp32.h`, and set CHECKOUT as for
  the D1 mini bench build. `base_enc.yaml` has no Encoder Reverse switch; add
  `templates/encoder_reverse_switch.yaml` to the packages to flip it by hand. Leave it out of builds for
  the boot cases: it restores its own saved direction at boot, over the one the calibration saved.
- **The fake** is built from `templates/` itself (its component is in `templates/components/`), with a
  secrets.yaml there. It uses the secplus library at the commit ratgdo builds with on ESP-IDF, its own
  client id and rolling code, and sends the 1.3 ms preamble ratgdo sends. It logs every packet it
  decodes: `RX rc=<rolling> id=<client> DOOR OPEN press` or `cmd=080 ...`, and `STATUS door=CLOSED sent`.
  `pulse=` at the end of an `RX` line is the length in µs of the preamble before that packet, measured at the fake's pin:
  1299 to 1312 from both an ESP32 and an ESP8266. 0 means none seen, or two that cannot be told apart. `RX decode failed`
  and `RX partial packet dropped` have it too.
- **Check the line** after both boot: the fake answers ratgdo's boot queries (GET_STATUS, GET_OPENINGS,
  four GET_PAIRED_DEVICES), and no `RX decode failed`, `RX partial packet dropped`, `RX overflow` or
  `RX skipped` of 8 bytes or more appears.
- **Without Wi-Fi**: on a bad link (a 278 ms ping, a Stop 11 s late) a timing run driven over the API is void.
  Ping both boards first, and drive the encoder steps and the fake's reports from on-device scripts or over the
  USB serial port, so that only ratgdo's own commands use the API.
- **Run** `scripts/secplus2_encoder.py run DUT FAKE OUT calib c1 c2 ...`. It sets ratgdo's Log level to
  Verbose, decodes ratgdo's own `Encode` and `cmd=` lines inline (`=> TX rc=2181 DOOR OPEN press`,
  `=> RX STATUS door=STOPPED`), and prints a `VERDICT` line per case. The boot cases also need
  `--serial-port PORT --capture <esphome>/.agents/skills/hardware-test/scripts/serial_capture.py`, since
  the boot lines come before the API. Give both for `restart` too when `lost_replies.py` will read OUT. `secplus2_encoder.py view OUT c4` prints one case's timeline,
  both sides decoded, with ratgdo's `[W]` and `[E]` lines. Run `calib` (or `calibrev`) first: the cases start from the learned closed end.
  For a control build from before #802 add `--old-firmware`, so `calib` accepts its save without the
  direction bits. The run exits 0 only when it finished and every verdict is PASS.

The fake's door, timed from captures of a real opener: a DOOR_ACTION release is answered 1.0 s later
with OPENING (MOTOR_ON 0.9 s after it, then every 5 s) or CLOSING (MOTOR_ON 6.2 s after, then every
6.5 s), and OPEN or CLOSED after the rest of `travel_ms` (12 s for a full travel). A STOP before the motor
started is answered STOPPED (that opener's usual answer to an Open, then a Close 80 ms later; it
sometimes answers CLOSED, `set_early_stop_reply` 2). For an Open there see "An Open soon after a Close".
A STOP while moving gives STOPPED; at rest, the
door again. GET_STATUS is answered in 150 ms, GET_OPENINGS in 170 ms, LIGHT and LOCK with a STATUS 300 ms
later. Every STATUS has the beam-clear bit set, as a real opener with a clear beam sends it. A packet
that fails to encode or write is logged as an error and dropped, with no `sent` line. A DOOR_ACTION
release acts only on the press just before it (same action and client id, its rolling code may differ); a release with
no matching press, a press while another is held, a press with no release within 10.5 s (ratgdo drops
its queue after 10 s of busy line) or by the driver's reset between cases, or any other packet between a
press and its release logs an `UNPAIRED` warning and the press or release is ignored, and the driver
fails the case on it. The driver also fails a case whose press the fake has not seen released by the
verdict. A packet the fake could not decode makes the case INVALID, and so
do an `RX overflow`, an `RX skipped N bytes` with N of 8 or more (a lost header; the preamble and reset
noise stay under that), and a packet it could not encode, write or queue, one a busy line held back over
500 ms, or an `[E][obstfake` line from the DUT. A full event queue drops the whole door plan it was building, with an error naming the command. Its actions:
`report(door)` sends a STATUS now and cancels the plan, `set_door(door)` changes only the next query's
answer, `play("1200:4,2100:M,3600:3")` sends states (or M, MOTOR_ON) at those ms (a bad token or a full
queue rejects the whole spec with an error, and the case is INVALID), `set_auto(false)` stops
it answering door commands, `ignore_presses(n)` makes it miss the next n presses with their releases,
`noise(ms)` keeps the line busy (it must end before the case does), and `set_travel_ms` / `set_react_ms` change the timing. Door nibbles: 1 OPEN,
2 CLOSED, 3 STOPPED, 4 OPENING, 5 CLOSING. `report` and `set_door` reject any other value with an error, and the case
is INVALID; so do `set_early_stop_reply` with anything but 2 or 3 and the timing setters outside 0 to
600000 ms.

An A80 is an Open, then a Close 80 ms later: the press pair that reaches a door at the bottom as an Open
and a STOP. The verdicts are for builds with #802; on an older control read the presses and states, not
the word.

| Case | What it does | Expected with #802 |
|---|---|---|
| `calib` / `calibrev` | Calibration reset, a full open and close with soft-stop steps; the steps start 0.3 s after the command, so the direction check runs | `initial upper(max) boundary set to 120` and `lower(min) ... 0`; `calibrev` also logs `Auto-calibrated encoder direction: reverse_encoder=1`, ends -120 / 0. The driver needs OPEN then CLOSE presses, both door states, ends exactly 120 apart and ratgdo's own save (read back by `read_saved_encoder`) with max_cal 1 and min_cal 3 (7 after `calibrev`; 1 with `--old-firmware`); it first waits for the DUT's uptime to pass 125 s |
| `m1` | Open; the opener answers STOPPED 1.5 s later without moving; then a Close | only OPEN, CLOSED shown, the Close sends nothing (before #802: STOPPED, CLOSE); INVALID unless ratgdo received the STOPPED |
| `c1` | A80, encoder still | OPEN, STOP, `Door never left CLOSED`, CLOSED, no Close (before #802: OPEN press, CLOSE press and OPEN release on one rolling code) |
| `c2` | A80, 1 step off the bottom before the STOPPED | CLOSED, only OPEN and STOP |
| `c3` | A80, 3 steps off before the STOPPED | STOPPED, then the queued CLOSE goes out (OPEN, STOP, CLOSE) and the door closes |
| `c4` | A80, STOPPED shown as CLOSED, then 3 steps up | at step 2 `Encoder shows the door off the bottom`, STOPPED at the end, only OPEN and STOP |
| `c5a` / `c5b` | A80 with no calibration / only the closed end learned, 3 steps off the bottom (in the direction ratgdo kept through the reset) before or after the STOPPED; each subcase redoes the calibration reset (and for c5b the one-end close) first | only OPEN and STOP, CLOSED, a later Close sends nothing; afterwards run `calib` again |
| `c6` | c2, c4 and c3 after `calibrev` (the closed end at the top of the count); INVALID after `calib` | as c2, c4, c3 |
| `c7` / `c7s` | The opener reports CLOSED 1 step early, then the last step and a settling step; A80 0.5 s later / after ratgdo's status read | CLOSED, only OPEN and STOP |
| `c9` / `c9s` | As c7 with CLOSED 3 steps early and soft-stop steps 300, 500, 800 ms apart | CLOSED, only OPEN and STOP |
| `c8a` / `c8b` | Restart onto the opener's STOPPED with the count at the closed end (ratgdo's own save) / 3 steps off it (written by `set_saved_encoder` with the run's direction bits, 3 or 7) | CLOSED / STOPPED |
| `boot<bits><a\|b\|c\|o>` | `set_saved_encoder` writes the count at the closed end (a), 1 step in (b), 2 off (c) or the open end (o), `min_cal` = bits; restart onto STOPPED, A80 3 s after the 45 s boot capture | a, b with bits 0 and 1 both set (3 or 7): CLOSED, then only OPEN and STOP; c, o, or either bit clear: STOPPED, then OPEN, STOP, CLOSE and the door closes |
| `bootreal` / `bootrealrev` / `bootold` | The same boot on ratgdo's own save: after `calib` / after `calibrev` (INVALID after the other one) / a save from before #802 (flash without erasing) | CLOSED / CLOSED / STOPPED and CLOSE, as before #802 |

`boot<bits>` writes `min_cal` raw, so it carries the flag bits #802 keeps there: bit 0 (1) the end is
calibrated, bit 1 (2) the direction is known, bit 2 (4) reverse. 1 is the old layout, 3 direction known
normal, 7 direction known reverse; ratgdo uses the closed end at boot only with bits 0 and 1 both set.
With bit 1 set the case needs the calibration its bit 2 names (3 after `calib`, 7 after `calibrev`), or it
is INVALID: the saved direction would contradict the saved count. The
boot cases read the boot over a 45 s serial capture and run their A80 3 s after it ends; the closed mark
loaded at boot holds until the door moves, so the wait does not change the result. Every boot case needs
ratgdo's `Encoder: loaded cal` line in the capture, with the values `set_saved_encoder` wrote when it wrote
them (ratgdo's own save: the count at the closed end, and for `bootold` no direction bit), and ratgdo's
receipt of the fake's STOPPED, or the case is INVALID: a STOPPED with no calibration loaded proves nothing. Utility cases:
`closed` (back to CLOSED at the closed end: PASS, or INVALID when the reset fails or no closed end is learned, since the count is then unchecked), `query`, `restart`, `sleep<S>`, `sanity`.

Bench facts learned:

- The API sometimes delivers the two A80 commands in one burst; ratgdo then replaces the queued Open with
  the Close ("Removing queued OPEN") and never sends OPEN. The driver marks such a try INVALID and retries.
- The Encoder sensor publishes only on a change (nan after a boot); the driver steps out and back to read
  it.
- Which stops save the count: see "Saved settings and reboots". A boot off the bottom (`c8b`, `boot<bits>c`)
  writes it with `set_saved_encoder`, so it is the same on both.
- On encoder builds the cover's restored position does not set the closed mark, but a restored
  calibration with both ends and the direction known does (CLOSED_REPORTED); without one the mark starts
  LEFT after a boot.
- A boot case that writes `min_cal` without the bits `calib` leaves (anything but 3, or 7 after
  `calibrev`), and `bootold`, leave ratgdo unfit for the calibrated cases: they are INVALID until the next
  `calib` or `calibrev` passes.
- A CLOSING within 2 s of opening steps flips `reverse_encoder` (the direction check). The A80 cases hold
  the fake's answer to the next Close for 3 s and recalibrate if a flip shows.
- A Wi-Fi roam scan can drop the API connection mid case; the driver reconnects and marks that case
  INVALID (its log has a gap), so rerun it. If the Log level does not go back to Verbose, every later
  verdict is INVALID. A case whose Log level leaves Verbose while connected is INVALID too; a reboot's
  own state before the driver restores Verbose is not counted. The DUT's door presses must match the
  door presses the fake decoded (`RX rc=.. DOOR X press`), from the restored Verbose after a restart, or
  the case is INVALID: a lost log line would read as a press never sent.
- The driver checks that each case's encoder steps landed where the case says, from ratgdo's
  `Encoder: step=` lines: the steps off the bottom before ratgdo receives the STOPPED, the steps after
  it after. A lost or late step makes the case INVALID.
- The cases that start from the closed end are INVALID until a `calib` (or `calibrev`) passes: a fresh
  bench, a failed calib, `c5a` and `c5b` all leave no closed end. The driver follows the ends ratgdo
  snaps or extends (`boundary snapped to ... (min=.. max=..)`) and keeps them in the state file. At the
  start it reads the DUT's saved calibration and drops the state file's ends when they differ (a reflash
  or a calibration outside the driver): rerun `calib`.
- The reset to CLOSED between cases needs ratgdo's receipt of the opener's CLOSED STATUS: a
  `Door state=CLOSED` from the encoder alone is not enough.
- An API error while sending a command makes that case INVALID; the command is not resent (it may have
  gone out), and the next case waits for the reconnect.
- The run stops at the start if the DUT has no Log level select or it does not go to Verbose: without
  ratgdo's `Encode` lines no press can be read.
- It also stops when the DUT's `Beam clear` switch is off or ratgdo's Obstruction sensor is not clear:
  the obstruction fake logs its boot errors before the API connects.

Limits against a real opener:

- No single-wire bus: ratgdo does not hear its own packets (the real bus echoes them garbled: an ESP8266 there
  logged only 3 of about 230 as `received mine`) and the two sides cannot collide; the fake only waits while ratgdo's
  line is busy.
- A press is ignored when the door is at that end or moves there, also with a start in the other direction still to come:
  Open then Close within a second at the bottom, or before a turn. What a real opener does there is not known.
- The door's timings are fixed averages; a real opener varies its query answers by 0.1 to 0.6 s.
- The driver injects the encoder steps, not the fake's door, so their timing against the opener's reports
  is scripted. No soft stop at the bottom unless the case adds one.
- No wall panel, no light, motion, battery or obstruction reports from the fake, no learn or pairing.

### An Open soon after a Close

A real opener obeyed the Open in 8 of 8, and the fake follows it. Until 2026-12-27 the fake ignored an Open in the first
second, so rows run before that show CLOSED here.

| Open after the Close | Real opener | Fake |
|---|---|---|
| 0.1 to 1.0 s | no CLOSING; OPENING 1.7 to 2.1 s after the Open, STOPPED 1.4 to 2.0 s later in 5 of 7, nothing more in 2 | OPENING after 1.8 s, STOPPED 1.7 s later |
| 2.0 s | CLOSING 1.3 s after the Close, OPENING 1.7 s after the Open, OPEN 4 s later | CLOSING after 1.0 s, OPENING 1.8 s after the Open, then OPEN after the way back |

- ratgdo shows STOPPED at 100 %. That is right, and the next Open ends it with OPEN.
- For a gap of 1.0 s set `set_react_ms` 1300, or the fake has reported CLOSING by then. `play("1800:4")` right after
  the Open leaves the STOPPED out.
- Take the gap from the two releases at the fake.
- The real opener ignored a CLOSE while the door opened. The fake turns the door.

### A Stop close to the opener's report

An Open, then a Stop: the opener can report OPENING within a millisecond of the Stop's release, and what ratgdo does next
depends on the order. Such a row gave 0 of 2 on one build and 2 of 2 on the other; over 27 runs per build it was chance.

- Sort the runs into three groups, and compare the builds inside each group:
  - OPENING first, and ratgdo read it (its own log has `Door state=OPENING`);
  - OPENING first, but not read, because ratgdo was sending at that moment;
  - the Stop's release first.
- The order in the fake's log alone is not enough: it cannot tell the first two groups apart.
- Move the fake's start delay (`set_react_ms`) to both sides of the release until each build has runs in every group. The
  release came about 0.29 to 0.34 s after the Open's, so 250 and 350 ms did it.

### A command from a log line

An `on_message` automation runs inside ratgdo's own log call, so its command arrives in the middle of a send. Run this
row for changes to the command queue or the send path. Add it to both builds, and set `armed` right before the press:

```yaml
globals:
  - id: armed
    type: bool
logger:
  on_message:
    - level: DEBUG
      then:
        - lambda: |-
            if (!id(armed) || strstr(message, "Sending packet") == nullptr)
              return;
            id(armed) = false;  // once, or the Stop's own line starts it again
            id(${id_prefix}_garage_door).make_call().set_command_stop().perform();
```

Expect one Open with its release, no restart within 15 s, and a light command that still works. A head of
ratgdo/esphome-ratgdo#1096 without the queue check in `pop_next()` sent the press without its release, and the hardware
watchdog restarted the ESP8266 after about 8 s, 10 of 10.

### Lost replies at boot

A reply the fake still had queued for a query from before the reset reaches a board that is not listening. In
ratgdo/esphome-ratgdo#1060 three of those were taken for collisions, against one real one.

- **Before every reset** of the ratgdo under test, call the fake's `ratgdo_reset` action, wait for its `RATGDO RESET`
  line, then reset. It drops the pending replies; a door on the move and auto close go on, as on a real opener.
  `secplus2_encoder.py` does this for its own restarts.
- **Count with** `scripts/lost_replies.py --pr OUT... --main OUT...`, not by hand. It takes only queries sent in the
  boot being judged, and names the time from the query and the ratgdo packet that met each lost reply. It needs every
  boot over serial: `secplus2_encoder.py`'s OUT has that when it ran with `--serial-port` and `--capture`. In your own
  script log ratgdo's serial port the whole time, and mark every boot, the first one too.
- **Report** lost/total answers for the PR and `main`, not "boots with a loss", and boot `main` as often as the PR.

### Busy line

The `noise` action (`ms`) keeps ratgdo's RX busy without a gap. After 10 s ratgdo logs `Line busy for 10s` and drops
what was waiting. Rows: a command during 11.5 s of noise, early after a boot and past 70 s of uptime; two commands
where the second replaces the first, with light and lock queued, during 2 s. Build with `logger: level: DEBUG`.

### Lost reports

A Security+ 2.0 opener sends a door state once as it changes, and then only about every 5 minutes. Real openers'
reports do get lost. Lose one on purpose in any PR that touches the Security+ 2.0 door state:

- Leave out one report per row: OPENING, CLOSING, the end, or the STOPPED. Use `set_auto(false)` and a `play`
  without that state.
- Cut the frame short instead, 13 of its 19 bytes, so that ratgdo starts to read a packet that never ends. The
  fake needs an action of its own for this.
- After every row compare the fake door's real position with the state and position ratgdo shows. "Half open but
  shown CLOSED" is a check of its own.

### Times kept in 16 bits

A time in 16 bit milliseconds comes round every 65.536 s. Send a command after 65.3 to 65.75 s and 131.1 to 131.3 s
without one, some within 150 ms after the multiple, and measure the idle time at the opener. Add a boot with a silent
opener: tries for 31 s and `sync failed` after 37 s, then the Sync button starts from the first try.

### A restart while a packet goes out

Ask for the restart right after the packet is handed over and 1 to 25 ms later, and log at that moment whether the UART
still sends. Only those tries count. On an ESP32 `on_shutdown` runs 57 ms or more after the send began and a packet
takes 21 ms, so a wait there is not tested by this (ratgdo/esphome-ratgdo#1255).

### Changes to the packet code

For a change to the secplus library or the send and receive code (ratgdo/esphome-ratgdo#1205):

- Count the packets sent and decoded at both ends, and the failures at both ends, over the whole run.
- Show that the tables were used: every ORDER and INVERT value hit, for each direction and each half of the packet. Jump the
  rolling code by a random number before some of the restarts to get there.
- Run the library alone on the chip too: 20,000 packets with different rolling codes, encoded and decoded, the same bytes
  from both versions, and the same wrong packets refused.
- When a packet does not decode, decode its bytes with `main`'s library on a computer before blaming either side.

### Battery and beam reports

Rows for BATTERY_STATUS (0x09d), OBST_1 (0x084) or a STATUS byte1 other than the fake's fixed 0x40 need an
action of their own in the fake. The values and what ratgdo makes of them are in
`BatteryState` (`ratgdo_state.h`) and above `beam_received_()` and `battery_received_()` (`secplus2_door.h`). Replay
the order real openers send them in, not only the values:

| Event | Packets, with the seconds after the first |
|---|---|
| Beam broken for about 1 s | OBST_1 byte2 08, OBST_2, STATUS still clear (byte1 0x60); as it clears OBST_1 00, OBST_2, STATUS 0x60 |
| Beam held broken | OBST_1 08; TTC_STATE byte1 0e at 3.8; OBST_1 01 at 4.2; STATUS with bit 6 off at 4.4; OBST_1 00 as it clears |
| A close refused, beam broken (remote or wall button) | OBST_1 00 with OBST_2 byte2 20, then OBST_1 08 and 01 again; OBST_2 keeps 20 as the beam clears and until the door has closed, then 00 |
| Power cut, full battery (LiftMaster 8550) | STATUS byte1 0x70; BATTERY_STATUS byte1 05 at 0.17. No 04 was seen after it in this run; in an earlier one, with a battery not yet charged, 04 came at 2.4 and 03 (low) at 21 |
| Power back (the same opener) | STATUS byte1 0x20; the battery report was lost, and the next one came 12 min 40 s later |

STATUS byte1 bit 4 (0x10) was set on battery (0x70, 0x30) and clear on mains (0x60, 0x20) on the 8550. Lose
the clearing OBST_1 in a row too.

### Auto close (TTC) on the fake opener

The fake runs auto close as the real opener in "Auto close (TTC) and wall controls" below does, timed
from its captures. It is off at boot: ratgdo's TTC_SET_LIMIT (0x402) or the `set_ttc_limit` action sets
the limit, and TTC_ACTION (0x408) 4 toggles hold, 5 turns it off. TTC_GET_LIMIT, TTC_GET_COUNTDOWN and
TTC_GET_STATE are answered about 160 ms later; a TTC_GET_STATE from ratgdo is first passed on (sent
back from the fake's id 20 ms later), as the real opener passes it on.

- **Counting**: about 1 s before it reports OPEN, the fake sends TTC_COUNTDOWN with the limit, its own
  TTC_GET_STATE 80 ms later and TTC_STATE Counting 75 ms after that, then a countdown every 63.5 s (the
  opener's slow minute). A hold ended with the door open starts the same sequence.
- **The check**: an answer is a TTC_STATE with byte1 0x01 from another id (`ttc: check answered`).
  Unanswered, the fake checks again 10.6 s before zero. At zero it sends the countdown 0 twice, then
  Closing alert and, 8.3 s later, Ready and the close; or, never answered, Disabled, and the door stays
  open.
- **Hold**: Holding while hold is on, Ready while idle, and Counting to Holding when hold turns on
  during a count. A close started during a count ends it with Ready.
- **Ending a count**: limit 0 (TTC_SET_LIMIT or the action) ends a count or closing alert with Disabled;
  a new nonzero limit applies to the next count and leaves hold as it is. Any door press during the
  closing alert (STOP, or an OPEN or CLOSE the door ignores, included) ends it with Ready, and the alert
  closes only a door that is open and still. A STOP in the last second of an opening, after the count
  started, ends it with Ready. A count's countdowns, checks and Counting still queued when it ends are
  dropped (`ttc: event .. dropped: its count ended`); replies to ratgdo's queries are not. Releasing a
  hold that is already off does nothing. The `set_ttc_limit` action reports TTC_LIMIT and the state after
  it, as TTC_SET_LIMIT does.
- **Knobs**: `TTC skip counting report` drops the Counting after the countdown (a lost report),
  `TTC read-back reply state` answers ratgdo's next TTC_GET_STATE once with that state byte (10
  Holding), `TTC check answer` (auto, answered, unanswered) overrides whether the check counts as
  answered, and the `TTC drop next limit reply` button loses the next TTC_LIMIT once.

## The TX pin at boot and restart

What ratgdo's output does before its first packet, for changes to pin setup, the UART or `on_shutdown()`.
A HIGH TX pulls the opener's line low. Record the edges with `templates/line_recorder.yaml` on a spare ESP32; only
pulses under about 5 µs, or widths that must be exact to less than 0.1 ms on every edge, need MCPWM capture instead.

- **Capture every case with a weak pull-up and again with a weak pull-down on TX.** A level that ignores
  the pull is driven; one that follows it is floating. With one pull a floating pin looks like a driven
  one: with the pull-down only, the float described below does not show at all.
- **Hold ratgdo's RX at the idle level** while recording, LOW at the pin as the recorder template does. A floating RX
  reads as a busy line, so ratgdo holds its packets back and the row is void.
- **An ESP8266 as the recorder** needs one plain `IRAM_ATTR` function per pin, calling an `always_inline`
  helper. A handler written as a C++ template ignores `IRAM_ATTR`, lands in flash and panics at the first
  edge, which looks like a recorder that does not answer.
- **Check the wiring by measurement**, driving each pin and reading the other end; labels misread by one
  pin have the capture watching the wrong wire.
- **Power-on, a software restart and the restart after an OTA are three cases.** Add
  `templates/boot_proof.yaml` to prove that a power-on really cut the power and to count boots ("Power-on"
  above, with its ESP32 limit), so an extra reset is not missed.
- **Reference values** on a bare ESP8266 with TX on GPIO5: the preamble is 1.30 ms HIGH and a bit
  104 µs. Before ratgdo/esphome-ratgdo#899 the early pin setup drove TX HIGH for 5.17 ms at every boot
  of a v2.5 build; since #899 nothing drives it before the UART setup, about 80 ms after the clock starts.
- **Before ratgdo/esphome-ratgdo#932 `on_shutdown()` made TX an input**, so from there to the next setup TX follows
  the board. With a pull-up on GPIO5 it was HIGH for 0.19 to 0.23 s at a software restart and 8.0 s at the restart
  after an OTA, when the ESP8266 copies the new image into place. With a pull-down it stayed LOW. Since #932 a
  Security+ build holds TX low while it restarts.
- **GPIO2 as TX** carries the ROM's boot text and is HIGH in the bootloader (about 7 s at an OTA) on every
  build: describe that part, and judge the PR on the rest.
- **A crash is a fourth case.** Before ratgdo/esphome-ratgdo#1020 an ESP32 held TX HIGH for 0.76 to 0.82 s after every
  abort or watchdog reset: the reset clears the inversion in the UART but not the pin's route to it. Give the test build
  serial commands for `abort()`, for a loop that hangs with interrupts on (task watchdog) and off (interrupt watchdog),
  and for the same freeze right after a send. The restart and OTA cases above are the
  controls; read `reset_reason=` from `boot_proof.yaml` after each run.
- **A hang while a byte goes out** (ESP8266, Security+ 1.0; ratgdo/esphome-ratgdo#1198). Build the hang into a copy of
  ESPHome's software UART, right after the start bit's edge (TX HIGH), and measure how long TX stays HIGH:

  | Hang | `main` | With the line release | Reset by |
  |---|---|---|---|
  | interrupts off, or inside an interrupt handler | 8.3 to 8.4 s | 15 ms | hardware watchdog |
  | interrupts on | 1.9 to 3.1 s | 15 ms | software watchdog |

  Hang it at a LOW bit and between two bytes too: TX must stay LOW. After a hardware watchdog reset nothing drives TX
  until the UART setup, on any build. For normal use check every bit's edges, the longest HIGH (4.17 ms at 1200 baud), and with a counter build how often the timer was armed and fired
  (0 times). For Wi-Fi load, let a second API client ask for the device info up to 20 times a second.
- **Let the board run for 65 s before the first forced crash after an OTA.** Under 60 s a crash can bring the old image
  back. Set `safe_mode: num_attempts: 200`, or ten crashes in a row can end in safe mode (SKILL.md, "Invalid runs").
- **Discard a run whose END says INCOMPLETE.** An edge is missing from it.
- Say which pin was captured. Another TX pin, or an ESP32, needs its own capture.

## Real opener cases (Security+ 2.0)

- **Reading a command**: each one is a press then a release, `Send command: DOOR_ACTION, data: 01:01:xx`
  then `01:00:xx`; xx is 01 for open, 00 for close and 03 for stop. A status query shows as `GET_STATUS`.
  Read every move from the cover state and the `Door state=` lines; nobody needs to watch the door.
- **Plan from the learned durations**: read `opening_duration` and `closing_duration` before a position
  case. They differ (a door that opens in 12 s can take 16 s to close).
- **Leave it as found**: end at CLOSED and set the closing delay back to 0 if the case changed it.
- **A lost API connection is not a restart.** Read the rolling code counter before and after: the same number shows that
  ratgdo sent nothing in between, and an uptime that goes on shows that it did not restart.
- **MOTOR_ON is optional**: not every opener sends it. Never make a row depend on it.
- **Boot sync**: ratgdo syncs 1 s after boot, before the API connects, so the boot packets are not in
  the API log. To see them, build a test-only copy with `SYNC_DELAY` in `ratgdo.cpp` at 20000 and change
  nothing else. Two boot kinds occur on every build: the opener sends packets before the API connects
  and the states are known at connect, or the opener is silent and the states fill in at the sync.
  The first boot after an OTA may sync only TTC, because the other values are already known; restart
  once more to see the full sync. The Sync button asks a synced hub only for the battery (0x09c), and the opener often
  does not answer that: press "Query status" to see a GET_STATUS and its STATUS.
- **A wall panel's rolling codes** (one Security+ 2.0 panel): a door press has a new code, and its release repeats the
  code of the panel's packet just before it. MOTION goes out about every 4.9 s while there is motion, each time with the
  same code. A repeated code from a panel is not a fault.
- **Moves from another remote**: a door move with no ratgdo command came from another remote; say so
  rather than reading it as a ratgdo action.

- **Moving the door with nobody there**, only with the owner's yes for that (SKILL.md, rule 1). This order closed a door 10
  times in two runs; none of them met a beam break or motion, so the reopening is untested:
  - Start only at CLOSED, unlocked and with the beam clear. Do a dry run first that only reads the states.
  - Before each Close: the door at rest, the beam clear and no motion for 20 s. Switch the light three times about 1 s
    apart as a warning, then check the beam and motion once more.
  - While it closes, send Open and end the run on a beam break or motion.
  - End the run at a state that is not the expected one, a move over 30 s, a changed paired device count, or learn on.

- **A forced crash** shows whether the line's level during a reset moves the door. Ask for it by name (SKILL.md, rule 1),
  and try the build on a bench board first.
  - Add one API action that calls `abort()`. The base yamls use the old `services:` key and ESPHome rejects `actions:`
    next to it, so write it as `services:` too.
  - Before each crash: 65 s of uptime, the door still, the beam and the motion sensor clear, and the light off (a light
    left on by the last run reads as an effect of this one). Set `safe_mode: num_attempts: 200` in the build.
  - Read the door state and the openings counter before, after the reconnect and 35 s later.
  - Use a plain restart of the same build as the control, and do as many crashes on `main`. Three runs are too few to
    claim a side effect: the light was on after 2 of the first 3, but only 2 of 7 overall.
  - Say before the run that the wall panel can end up unpaired, and have someone look at it afterwards: it was found
    unpaired after 13 forced crashes, 7 of them on a build that held the line low for 0.8 s each time.
  - One opener that does not move says nothing about other openers or the other protocol.
- **Door timers (closing delay, query status)**: open and close from Home Assistant and read CLOSED /
  OPEN timing from the cover state; with the operator, a wall button reversal mid close.
- **Entities and buttons**: `snapshot.py` before and after, diff the files; press each new button and
  read the state it changes (light, lock, toggle door). Learn mode only with the operator's yes.
- **Log level select**: traces appear only at Verbose, the select comes back as Normal after a reboot.
- **Decoding packets**: the `Received packet: [...]` lines are in the log at Normal too. `decode_wireline` in the
  secplus library's Python module takes those bytes, and `Secplus2::decode_packet_()` shows where the command and
  the data bytes are.
- **Flash and RAM**: the size lines of both compiles, plus free heap from the debug sensors over the same
  idle minutes; skip the heap part for changes that cannot allocate.
- **People at the door**: beam, wall button and motion cases need someone there; never move a door while
  someone is at the beam.

### Auto close (TTC) and wall controls

Seen on real Security+ 2.0 openers:

- **Countdown start**: the opener sends TTC_COUNTDOWN (0x40a), then its own TTC_GET_STATE (0x0a0), then
  0x0a1 Counting about 96 ms later. A paired TTC wall control answers that 0x0a0 with 0x0a1 (byte1 0x01,
  byte2 0x00, nibble 1) from its own fixed id, 143 to 148 ms after the query.
- **Answered**: the opener may still ask 0x0a0 again about 10.6 s before zero (seen on one cycle, not on
  another), and the wall control answers that too, about 143 ms later. A test must accept both patterns
  and judge the answer, not the number of checks. At zero the opener sends 0x0a1 0x0b (the closing
  alert, about 8.3 s), then 0x0c Ready, then closes.
- **Unanswered**: it asks 0x0a0 again about 10.6 s before zero; if that goes unanswered too it sends
  0x09 Disabled at zero and does not close. Testing auto close needs a paired TTC wall control or
  firmware that answers the check (ratgdo/esphome-ratgdo#821 waits about 300 ms and answers only if no
  wall control did).
- **The countdown runs slow**: a 60 s count took about 63 s between the 60 and 0 broadcasts, so a close
  time computed from the countdown is 3 to 4 s early and moves once at zero.
- **Settings**: 0x402 sets the time (seconds low, high, then 01); 0x408 (00.05.01) turns it off and the
  opener answers 0x09 Disabled. A set from Disabled turns it on again.
- **Wall controls on the bus**: each sends from its own fixed id family (three prefixes, like the
  opener's 0x20 / 0x22 / 0x24; some answer from another family). Reflashing the ratgdo can leave the
  wall control unpaired (offline; on a v2.0 board the D4 pin glitches at boot, fixed in hardware on v2.5;
  see "Wall controls across restarts"):
  after any flash on an install with one, check that packets from a fixed id other than the opener's
  still appear before reading TTC results. Some wall controls cannot be unpaired by hand, so the
  no-wall-control path can only be tested when a flash happens to drop it: check the bus for the wall
  control's ids after every flash, and say in the results when that path could not be tested.
- **After a flash that dropped it**: flash first, have the wall control paired again, then check it
  answers the countdown-start 0x0a0 before the paired rows.
- **A lost Counting report**: the opener's 0x0a1 Counting can arrive garbled (unreadable bytes about
  70 ms after its 0x0a0). Check what the firmware does then: whether it still answers the check, and
  whether the door closes at zero.
- With ratgdo/esphome-ratgdo#821:
  - test the "release the hold first" refusal with the door CLOSED; a time change is checked against the
    door state first, so with the door open that refusal is not reached;
  - test a countdown that arrives while Ready or Holding (counting should start);
  - test a reboot while Holding: the boot sync should read Holding back, with no Counting until the
    hold is released.

### Wall controls across restarts

Does a build make a paired wall control drop off? Someone has to watch its light, so plan their time:

- Have both images built and checked first, and start with the wall control paired and lit.
- Restart once, then ask what they saw before the next one: light stayed on, blinked and came back, or
  needs pairing again. The light can come back and the pairing still be lost, so wait about 20 s.
  The log agrees or not: packets from the wall control's own id after the restart.
- Count drops per build out of the restarts that began with it paired. A flash made while it is already
  unpaired does not count; flash the other build then, and it only has to be paired once.
- An OTA reboot and a restart from the button are different cases (see "The TX pin at boot and
  restart"). Count them apart.
- A drop can happen on either build, so a few restarts each decide nothing. Two of two against one of
  three is UNCLEAR. If the person has to stop, report the counts and stop there.

### Vehicle distance sensor

On a v3.2 board with the VL53L4CX distance sensor:

- It measures about 22.5 times a second with a raw spread of about 10 mm. The Log level select's
  "Verbose with distance" option logs every measurement.
- With a car parked under it, a person walking underneath changes nothing.
- Drive arrivals and departures by changing the "Vehicle distance target" number over the API; it feeds
  the real in-range and presence path. For a real target, lower the target so the car reads absent and
  hold a flat board under the sensor, or move the car.
- Arriving and leaving are only reported in the presence window that a door move opens: open the door,
  then move the car out (leaving) and back in (arriving). Arriving plays the beeper's alert and turns
  both LED switches on in the same publish; all three clear together.
- Beeper during a closing delay: the song repeats until the delayed action goes out. Count the
  `Playing song` lines per second; on `main` before ratgdo/esphome-ratgdo#843 a repeat started from
  `on_finished_playback` was cut off at once and the song restarted about 40 times a second (each
  `Playing song` logged before the `Playback finished` it follows from).

### Cover triggers

Add `logger.log` lines under `on_opening`, `on_closing` and `on_state_change` on the cover and count
them per move (full open, full close, an open stopped mid-travel, the restart). Since
ratgdo/esphome-ratgdo#845, opening and closing fire once per move start; before it they also fired on
every position publish (about 29 on a full open). `on_state_change` fires once per publish on both.
