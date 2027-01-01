"""Drive a ratgdo build over the native API and log what it reports, with host timestamps.

  drive.py HOST PLAN [--key NOISE_KEY] [--log OUT] [--filter REGEX] [--settle S]

PLAN is a comma separated list of tokens, run in order. "TOKEN@MS" sleeps MS milliseconds first.

  open | close | stop        Home Assistant cover open / close / stop
  pos=NN                     cover position NN percent
  toggle | sync | restart    press the Toggle door / Sync / Restart button (Sync needs one in the build)
  reset                      press Encoder Calibration Reset
  rev=0 | rev=1              Encoder Reverse switch
  soft=0 | soft=1            fake encoder soft stop at the end of fwd / back (on by default)
  odur=S | cdur=S            Opening / Closing duration numbers
  cdelay=S                   Closing delay number (templates/closing_delay.yaml)
  loglevel=NAME              Log level select (Verbose shows the traces)
  dn | up                    one fake encoder step, count down / up (templates/fake_encoder.yaml)
  dn*N | up*N                N steps 30 ms apart in one action call
  fwd | back | fwdh | backh  fake encoder travel (120 cycles with a soft stop, or 60 fast; count down / up)
  press=OBJECT_ID            press any button by object id
  wait=S                     sleep S seconds

The device log is subscribed at DEBUG and lines matching --filter are printed, and every entity state
change is printed. Dry contact builds log "Door action:" only when the Log level select is Verbose, so
start a plan with loglevel=Verbose when the pulses matter. The last line of a run that passed its checks is
"END door=(position, operation) enc=N", or "END restarted (connection dropped)" for a plan that ends with
restart, once the device closed the connection itself: a lost link proves no restart. A run that failed a check or was
cut off ends with "END incomplete: ..." and a non-zero exit.
Keep a raw serial capture as well: a filter that misses a line hides it here.

The run starts only once the door's state has arrived (printed as START). Every open, close, pos or
toggle that should move the door must be answered by a change of the cover's operation before the next
cover command (Stop included), or the run ends incomplete with exit 1; an Open at OPEN or a Close at
CLOSED is not expected to move it. When the plan injects encoder steps after the command (a dry contact
bench, where the cover moves only with the steps), the firmware's own Door action line counts instead,
so such plans start with loglevel=Verbose.
--no-motion-check turns that off for plans that expect the door to ignore a command.
press=close_with_warning counts as a close: the door moves about 9 s later, so put a wait=12 after it. A plan
that ends the warning with a Stop needs --no-motion-check.
A position that runs back during a move, or that only jumps at its end, ends the run incomplete too
(move_check.py), for example with A and B of an encoder swapped. So does a run that moves the door with no move
that could be judged: a plan that calibrates, moves by fwd or back, or by less than 0.2 of the travel needs
--no-position-check, which turns both off. A NOTE counts the moves that were not judged.
A fake travel must change the count. Put a wait= before it, so that the steps of the command before it are
over; without one a NOTE calls the travel not proven.
"""

import argparse
import asyncio
import contextlib
from dataclasses import dataclass
import re
import time

from _api import (
    Link,
    RunFailed,
    connect,
    door_command,
    door_state,
    execute,
    log_text,
    timeline,
)
from aioesphomeapi import LogLevel
import move_check

DEFAULT_FILTER = (
    r"Door state|Door action|Encoder|boundary|not moving|already sent|Moving to|"
    r"encoder keeps|obstruction|Obstruction|obstfake|calibration|[Ss]ync|\[[WE]\]|"
    r"cancelled|already at position|pending|Close using TOGGLE"
)
BURSTS = {
    "fwd": "enc_fwd",
    "back": "enc_back",
    "fwdh": "enc_fwd_half",
    "backh": "enc_back_half",
}
BUTTONS = {
    "toggle": "toggle_door",
    "sync": "sync",
    "restart": "restart",
    "reset": "encoder_calibration_reset",
}
# The entity each verb works on; press=OBJECT_ID names its own
ENTITY = {
    **BUTTONS,
    **BURSTS,
    "rev": "encoder_reverse",
    "soft": "enc_soft_stop",
    "odur": "opening_duration",
    "cdur": "closing_duration",
    "cdelay": "closing_delay",
    "loglevel": "log_level",
}
STEP_VERBS = {"dn", "up"}
# Verbs that change the encoder count other than by single steps
ENCODER_VERBS = {*BURSTS, "rev", "reset"}
# Verbs that move the count themselves
COUNT_VERBS = {*BURSTS, *STEP_VERBS, "reset"}
# A count that moved this recently may still be moving. After a fake travel longer: the last steps of a
# soft stop are up to 2.6 s apart (templates/fake_encoder.h)
COUNT_QUIET_S = 1.5
TRAVEL_QUIET_S = 3.0
# press= of one of these is read as its verb, so every check sees the same step
COUNT_BUTTONS = {ENTITY[verb]: verb for verb in (*BURSTS, "reset")}
# Verbs that can set the door moving; a plan that fails after one sends Stop
DOOR_VERBS = {"open", "close", "pos", "toggle"}
# Buttons that pulse the door; press= of any other button is not a door command
DOOR_BUTTONS = {"toggle_door"}
# Buttons that close the door, checked and cleaned up after like close. During the warning the door does not
# move yet, and a Stop keeps it open
CLOSE_BUTTONS = {"close_with_warning"}
# The Door action a command's first line must name; a dry contact Close without obstruction sensors
# goes out as a TOGGLE, and a toggle or a door button press is a TOGGLE
ANSWERS = {"open": {"OPEN"}, "close": {"CLOSE", "TOGGLE"}}


@dataclass
class Step:
    gap_ms: int
    verb: str
    value: str
    count: int
    text: str


def parse_plan(plan: str) -> list[Step]:
    """Every token checked before anything is sent; a bad one raises SystemExit naming it."""
    steps = []
    tokens = [t for t in plan.split(",") if t]
    for i, token in enumerate(tokens):
        action, _, gap = token.partition("@")
        verb, _, value = action.partition("=")
        count = 1
        if "*" in verb:
            verb, n = verb.split("*", 1)
            if verb not in STEP_VERBS or not n.isdigit() or int(n) < 1:
                raise SystemExit(
                    f"bad token {token!r}: only dn and up take *N (N >= 1)"
                )
            count = int(n)
        ok = True
        if gap and not gap.isdigit():
            ok = False
        elif verb in ("open", "close", "stop", *STEP_VERBS, *BUTTONS, *BURSTS):
            ok = value == ""
        elif verb == "pos":
            ok = value.isdigit() and 0 <= int(value) <= 100
        elif verb in ("rev", "soft"):
            ok = value in ("0", "1")
        elif verb in ("odur", "cdur", "cdelay", "wait"):
            try:
                ok = float(value) >= 0
            except ValueError:
                ok = False
        elif verb in ("loglevel", "press"):
            ok = value != ""
        else:
            raise SystemExit(f"unknown token {token!r}")
        if not ok:
            raise SystemExit(f"bad token {token!r}")
        if verb == "restart" and i != len(tokens) - 1:
            raise SystemExit(
                "restart must be the last token: the connection ends with it"
            )
        if verb == "press" and value in COUNT_BUTTONS:
            verb, value = COUNT_BUTTONS[value], ""
        steps.append(Step(int(gap) if gap else 0, verb, value, count, action))
    return steps


async def run(args: argparse.Namespace) -> None:
    """Run the plan, with the --log file closed on every path."""
    with timeline(args.log) as ev:
        await drive_plan(args, ev)


async def drive_plan(args: argparse.Namespace, ev) -> None:
    link = Link()
    restarting = False

    closing = False  # set before this script's own disconnect; a device reboot also reports expected=True

    async def on_stop(expected: bool) -> None:
        if closing:
            return
        await link.on_stop(expected)
        if not restarting:
            ev("DISCONNECTED (unexpected)")

    client = await connect(args.host, args.key, on_stop=on_stop)
    ents, svcs = await client.list_entities_services()
    key = {e.object_id: e.key for e in ents}
    name = {e.key: e.object_id for e in ents}
    svc = {s.name: s for s in svcs}
    # Every entity, button and action the plan names must exist before anything is sent, so a typo
    # cannot stop the run halfway with a door left moving
    verbs = {step.verb for step in args.steps}
    required = {"door"} | {ENTITY[v] for v in verbs if v in ENTITY}
    if verbs & (STEP_VERBS | ENCODER_VERBS):
        required.add("encoder")
    required |= {step.value for step in args.steps if step.verb == "press"}
    missing = sorted(obj for obj in required if obj not in key)
    if verbs & STEP_VERBS and "steps" not in svc:
        missing.append("steps action (templates/fake_encoder.yaml)")
    if missing:
        raise SystemExit(f"the device has no {', '.join(missing)}; nothing was sent")
    select = next((e for e in ents if e.object_id == "log_level"), None)
    options = list(getattr(select, "options", []) or [])
    if select is not None and not options and "loglevel" in verbs:
        ev("NOTE loglevel value not checked: the log level select lists no options")
    if bad := [
        s.value
        for s in args.steps
        if s.verb == "loglevel" and options and s.value not in options
    ]:
        raise SystemExit(
            f"loglevel {bad[0]!r} is not one of {options}; nothing was sent"
        )
    # When the plan only steps the fake encoder, the count must move by exactly what was sent
    expected_steps = None
    if verbs & STEP_VERBS and not verbs & (ENCODER_VERBS - {"rev"}):
        expected_steps = sum(
            s.count if s.verb == "up" else -s.count
            for s in args.steps
            if s.verb in STEP_VERBS
        )
    state: dict[str, object] = {}
    seen: list[str] = []  # every state and device log line, for move_check
    door_changes = [
        0
    ]  # every change of the cover's operation (a position update alone is not a reaction)
    decoded_state = [
        None
    ]  # the firmware's last logged "Door state=" (OPEN, CLOSED, STOPPED, ...)
    door_actions = [
        0
    ]  # ratgdo "Door action" log lines: the firmware acting on a command (Verbose)
    action_verbs: list[str] = []  # the action each of those lines names, in order
    # Each fake travel's own encoder changes, up to the next verb that moves the count
    travels: list[dict] = []
    count_busy = [0.0]  # when the count last changed or a verb that moves it was sent
    door_ops: list[
        str
    ] = []  # the cover's operation after each of those changes, in order
    # Door commands that should move the door. Each window runs to the next cover command and records the
    # counts when sent, at the first injected fake-encoder motion, and at its end.
    sent_moves: list[dict] = []
    pattern = re.compile(args.filter)
    # Cleanup bookkeeping. "moved": a door command may have set the door moving, so a failure sends
    # Stop. "stop": the plan's own stop attempt since then. "reversal": a command against the motion
    # under way, which the firmware carries out as STOP and then the move; until the cover has rested
    # and moved again, a cleanup Stop could land between the two and restart a single-button door.
    track: dict[str, object] = {
        "moved": False,
        "stop": None,
        "reversal": False,
        "rested": False,
        "want": None,  # the direction an Open or Close against the motion asked for
    }

    def saw(text: str) -> None:
        seen.append(f"{time.time():.3f} {text}")

    def on_state(s) -> None:
        obj = name.get(s.key)
        value = door_state(s) if obj == "door" else getattr(s, "state", None)
        if state.get(obj) != value:
            if obj == "door" and (state.get("door") or (None, None))[1] != value[1]:
                door_changes[0] += 1
                door_ops.append(value[1])
                if track["reversal"]:
                    if value[1] == "IDLE":
                        track["rested"] = True
                    elif track["rested"] or value[1] == track["want"]:
                        # The reversal's own move has started, after a rest or (a Security+ 2.0
                        # opener) straight from the old direction: a Stop is safe again
                        track.update(moved=True, stop=None, reversal=False, want=None)
            state[obj] = value
            if obj == "encoder":
                # The first report only says where the count stands
                if "encoder_start" in state:
                    count_busy[0] = time.time()
                    if travels and travels[-1]["open"]:
                        travels[-1]["changes"] += 1
                state.setdefault("encoder_start", value)
            saw(f"STATE {obj}={value}")
            ev(f"STATE {obj}={value}")

    def on_log(msg) -> None:
        text = log_text(msg)
        saw(text)
        if m := re.search(r"Door state=([A-Z]+)", text):
            decoded_state[0] = m.group(1)
        # "already fully open/closed. Ignoring door action: X" is the firmware refusing the command: it
        # takes the command's place in the order but never answers it
        if "door action" in text.lower():
            door_actions[0] += 1
            if "Ignoring door action" in text:
                action_verbs.append("IGNORED")
            else:
                m = re.search(r"Door action: ([A-Z_]+)", text)
                action_verbs.append(m.group(1) if m else "")
        # The firmware's own STOP (a position timer, a correction) also stopped the door: until the
        # cover rests and moves again, a cleanup pulse could restart a single-button opener. Only the
        # Verbose log shows it.
        if "Door action: STOP" in text and track["moved"]:
            track.update(
                moved=False,
                stop="the firmware's own STOP",
                reversal=True,
                rested=False,
                want=None,
            )
        if pattern.search(text):
            ev("LOG " + text[:160])

    client.subscribe_states(on_state)
    client.subscribe_logs(on_log, log_level=LogLevel.LOG_LEVEL_DEBUG)
    await asyncio.sleep(1.5)
    if "door" not in state:
        raise SystemExit("the door's starting state never arrived; nothing was sent")
    ev(f"START door={state['door']}")
    if "pos" in verbs and not any(
        s.verb == "loglevel" and s.value.lower() == "verbose" for s in args.steps
    ):
        ev(
            "WARNING: pos= without loglevel=Verbose: the firmware's own STOP does not show, so a cleanup"
            " Stop after a failure could restart a single-button door"
        )

    def expects_motion(verb: str, value: str) -> bool:
        """A door command the door should visibly answer; an Open at OPEN or a Close at CLOSED is skipped by design."""
        position, operation = state["door"]
        if operation != "IDLE" and verb in ("open", "close", "pos"):
            # Only a command that repeats the motion under way toward its end changes no operation: an
            # Open while opening, a Close while closing, pos=100 while opening, pos=0 while closing. Any
            # other position stops the door first, so it must be answered.
            end = (
                int(value) / 100 if verb == "pos" else {"open": 1.0, "close": 0.0}[verb]
            )
            toward = {1.0: "IS_OPENING", 0.0: "IS_CLOSING"}.get(end)
            return operation != toward
        # The cover shows STOPPED as IDLE at its last position, which can be 0 or 1: an end is only
        # trusted when the firmware's last decoded state says the door is there
        # The decoded state is only logged when it changes, so a board already at an end before this
        # run connected has none yet: then the end is taken as it is shown, with a note
        end = {"open": (1.0, "OPEN"), "close": (0.0, "CLOSED")}.get(verb)
        if end is not None:
            at_end = position >= 1.0 if verb == "open" else position <= 0.0
            if at_end and decoded_state[0] is None:
                ev(
                    f"NOTE {verb} at {end[1]} not checked: no decoded door state since connect"
                )
                return False
            return not (at_end and decoded_state[0] == end[1])
        if verb == "pos":
            if abs(position - int(value) / 100) > 0.02:
                return True
            ev(f"NOTE pos={value} not checked: the door is already within 2 % of it")
            return False
        return verb in ("toggle", "press")

    reverse = [
        None
    ]  # Encoder Reverse as the plan last set it; None: take the switch state
    changed_numbers: dict[
        str, object
    ] = {}  # saved numbers the plan set, with their value before
    net = {
        "sum": 0,
        "known": True,
    }  # what the batches should add up to, when every sign is known

    def step_sign(direction: int) -> int | None:
        """+1 or -1 per step of a batch sent with this dir, or None unless Encoder Reverse is known off.

        With reverse off a dn step (dir 1) counts down and an up step counts up. With it on, a bench
        board still counted dn down at run time, so the direction is not checked then.
        """
        rev = reverse[0] if reverse[0] is not None else state.get("encoder_reverse")
        return -direction if rev is False else None

    async def steps(n: int, period: int, direction: int) -> None:
        """Send one batch, wait until the device has run it, and check the count moved by n the right way."""
        values = {"n": n, "period_ms": period, "dir": direction}
        # A kit whose steps action takes extra arguments gets their zero value
        for arg in svc["steps"].args:
            values.setdefault(arg.name, 0)
        before = state.get("encoder")
        await execute(client, svc["steps"], values)
        # The action queues the steps and returns at once; wait out the sequence, then the last report
        await asyncio.sleep(n * (period + 2) / 1000 + 0.3)
        # On a slow link the steps start late, and so does the last report
        for _ in range(30):
            if before is None or abs(state["encoder"] - before) >= n:
                break
            await asyncio.sleep(0.1)
        sign = step_sign(direction)
        if sign is None:
            net["known"] = False
        else:
            net["sum"] += sign * n
        if before is None:
            ev("NOTE step count not checked for this batch: no encoder state before it")
            return
        moved = int(state["encoder"] - before)
        if abs(moved) != n:
            raise RunFailed(
                f"the encoder counted {abs(moved)} of {n} steps in one batch"
            )
        if sign is None:
            ev(
                "NOTE step direction not checked: Encoder Reverse is on or its state is unknown"
            )
        elif moved != sign * n:
            raise RunFailed(
                f"the encoder moved {moved} for {n} steps that should count"
                f" {'up' if sign > 0 else 'down'}: the count runs the wrong way"
            )

    async def stop_door() -> None:
        """Send one Stop and watch the cover; never send a second one.

        A second Stop is not safe to send from the cover state: on a single-button (dry contact) opener
        every Stop is a toggle pulse, so a retry while the cover still reports motion restarts the door,
        and a command the firmware delayed can start the door after the Stop. The script only reports.
        """
        door_command(client, key["door"], "stop")
        ev("SENT stop (the plan did not finish after a door command)")
        # Watch 6 s: a delayed command can still start the door after the Stop
        for _ in range(24):
            await asyncio.sleep(0.25)
        operation = state.get("door", (0, "IDLE"))[1]
        if link.ended.done():
            ev(
                "WARNING: the connection dropped while watching the Stop; the door state is unknown; check it"
            )
        elif operation != "IDLE":
            ev(
                f"WARNING: the Stop is unconfirmed (the door shows {operation}); the door may be moving; check it"
            )

    def answers(verb: str, value: str, against: bool) -> set[str]:
        """The Door action the first line after this command may name."""
        if verb == "pos":
            # A position move opens or closes toward its target (pos=0/100 are a Close/Open)
            up = int(value) / 100 > state["door"][0]
            allowed = {"OPEN"} if up else {"CLOSE", "TOGGLE"}
        else:
            allowed = set(ANSWERS.get(verb, {"TOGGLE"}))
        # An Open, Close or position move against the motion stops the door first
        return allowed | ({"STOP"} if against else set())

    def toward(verb: str, value: str) -> str | None:
        """The cover operation that shows the command's move, or None for a toggle (either way)."""
        if verb == "pos":
            return "IS_OPENING" if int(value) / 100 > state["door"][0] else "IS_CLOSING"
        return {"open": "IS_OPENING", "close": "IS_CLOSING"}.get(verb)

    def reacted(m: dict) -> bool:
        """The cover's operation changed in the window; with injected steps in it, a change before the
        first step or the firmware's own Door action line, since the steps change the cover by themselves.
        """
        end_ops = door_changes[0] if m["end_ops"] is None else m["end_ops"]

        def moved_as_asked(until: int) -> bool:
            # The cover must move the way the command asked; an earlier move ending (OPENING to IDLE)
            # is a change too, but not an answer. A toggle may go either way.
            ops = door_ops[m["ops"] : until]
            return m["toward"] in ops if m["toward"] else bool(ops)

        if m["step_ops"] is None:
            return moved_as_asked(end_ops)
        end_acts = door_actions[0] if m["end_acts"] is None else m["end_acts"]
        if moved_as_asked(m["step_ops"]):
            return True
        # Only the first Door action line after the command answers it, and only one naming that
        # command: a later line can be the firmware's own STOP (a position timer)
        if end_acts <= m["acts"]:
            return False
        return action_verbs[m["acts"]] in m["answers"]

    def shown() -> str:
        return f"door={state.get('door')} enc={state.get('encoder')}"

    def end_checks() -> None:
        """The run's own checks: net step count, a reaction to every door command, states arrived."""
        ev(f"CHECK {shown()}")
        if still := [t["text"] for t in travels if not t["changes"]]:
            raise RunFailed(
                f"the encoder counted no step of the fake travel {', '.join(still)}"
            )
        if early := [t["text"] for t in travels if t["early"]]:
            ev(
                f"NOTE fake travel not proven: {', '.join(early)}; the count was still moving when it"
                " was sent, so its steps can belong to the command before it (put a wait= between them)"
            )
        if expected_steps is None and verbs & STEP_VERBS:
            ev(
                "NOTE net step count not checked: the plan also moves the encoder by bursts or reset"
            )
        if expected_steps is not None and "encoder" in state:
            moved_by = int(state["encoder"] - state["encoder_start"])
            # With every batch's direction known the net count must match it with its sign;
            # otherwise only its size (Encoder Reverse flips the sign, not the count)
            want = net["sum"] if net["known"] else expected_steps
            if (moved_by != want) if net["known"] else (abs(moved_by) != abs(want)):
                raise RunFailed(
                    f"the encoder moved {moved_by}, the plan stepped {want}"
                )
        # Each door command must be answered by a change of the cover before the next cover command,
        # Stop included (a Stop sent before the door reports motion is rejected), or before the end
        if ignored := [
            m["text"]
            + (
                " (the firmware logged that it ignored it)"
                if m["acts"] < len(action_verbs)
                and action_verbs[m["acts"]] == "IGNORED"
                else ""
            )
            for m in sent_moves
            if not reacted(m)
        ]:
            hint = (
                " (a plan that injects encoder steps needs loglevel=Verbose, so the firmware's Door action line shows)"
                if any(m["step_ops"] is not None for m in sent_moves if not reacted(m))
                else ""
            )
            raise RunFailed(f"the door did not react to {', '.join(ignored)}{hint}")
        # Judged from the positions in between: the end report puts the last one right
        saw("CHECK")  # a move still going is judged by the time until now
        judged = move_check.read(seen)
        if skipped := sum(bool(v["skipped"]) for v in judged):
            ev(f"NOTE the position in {skipped} of {len(judged)} moves was not judged")
        for v in judged:
            if v["bad"]:
                bad = f"{v['name']}: {v['bad']}"
                if not args.no_position_check:
                    raise RunFailed(bad)
                ev(f"NOTE {bad}")
        if (
            (sent_moves or judged)
            and all(v["skipped"] for v in judged)
            and not args.no_position_check
        ):
            raise RunFailed(
                "the position was judged in no move; a plan that calibrates, moves by fwd or back, or by less"
                " than 0.2 of the travel needs --no-position-check"
            )
        if silent := [
            obj for obj in ("door", "encoder") if obj in required and obj not in state
        ]:
            raise RunFailed(f"no state ever arrived for {', '.join(silent)}")

    # a door command went out; a failure after it sends Stop before giving up
    try:
        for step in args.steps:
            if step.gap_ms:
                await asyncio.sleep(step.gap_ms / 1000)
            if link.ended.done():
                raise SystemExit(f"connection lost before {step.text!r}")
            verb, value = step.verb, step.value
            # What the step asks of the door
            asks = "close" if verb == "press" and value in CLOSE_BUTTONS else verb
            operation = state.get("door", (0, "IDLE"))[1]
            door_was_moving = operation != "IDLE"
            # A position move between the ends during motion is always STOP then the move, and an
            # Open or Close against the motion is too; both leave a stop phase before the door moves
            # again. The cover sends pos=100 and pos=0 as an Open and a Close.
            if verb == "pos" and value in ("0", "100"):
                going = "IS_OPENING" if value == "100" else "IS_CLOSING"
            else:
                going = {"open": "IS_OPENING", "close": "IS_CLOSING"}.get(asks)
            against = door_was_moving and (
                (verb == "pos" and going is None)
                or (going is not None and going != operation)
            )
            door_pulse = verb == "toggle" or (verb == "press" and value in DOOR_BUTTONS)
            checked = (
                asks in ("open", "close", "pos") or door_pulse
            ) and not args.no_motion_check
            # The previous command's window ends at the next cover command, Stop included. Injected
            # fake-encoder motion inside it is recorded: on a dry contact bench the cover only moves once
            # the plan steps the encoder, so those steps cannot count as the firmware's reaction
            if sent_moves and sent_moves[-1]["end_ops"] is None:
                last = sent_moves[-1]
                if asks in DOOR_VERBS or door_pulse or verb == "stop":
                    last["end_ops"], last["end_acts"] = door_changes[0], door_actions[0]
                elif (verb in STEP_VERBS or verb in ENCODER_VERBS) and last[
                    "step_ops"
                ] is None:
                    last["step_ops"] = door_changes[0]
            if checked and expects_motion(asks, value):
                sent_moves.append(
                    {
                        "text": step.text,
                        "verb": asks,
                        "answers": answers(asks, value, against),
                        "toward": toward(asks, value),
                        "ops": door_changes[0],
                        "acts": door_actions[0],
                        "step_ops": None,
                        "end_ops": None,
                        "end_acts": None,
                    }
                )
            if travels and verb in COUNT_VERBS:
                travels[-1]["open"] = False
            if verb in BURSTS:
                quiet = TRAVEL_QUIET_S if travels else COUNT_QUIET_S
                early = time.time() - count_busy[0] < quiet
                travels.append(
                    {"text": step.text, "changes": 0, "open": True, "early": early}
                )
            if verb in COUNT_VERBS:
                count_busy[0] = time.time()
            if verb in ("open", "close", "stop"):
                door_command(client, key["door"], verb)
            elif verb == "pos":
                client.cover_command(key["door"], position=int(value) / 100)
            elif verb in BUTTONS or verb in BURSTS:
                if verb == "restart":
                    # The connection ends with the reboot, so the checks run before it
                    await asyncio.sleep(args.settle)
                    if link.ended.done():
                        raise RunFailed(
                            "connection lost before the restart; no current state"
                        )
                    end_checks()
                    restarting = True
                    ev("SENT restart")
                    await link.restart(client, key["restart"])
                    ev("END restarted (connection dropped)")
                    return
                client.button_command(key[ENTITY[verb]])
            elif verb == "press":
                client.button_command(key[value])
            elif verb in ("rev", "soft"):
                client.switch_command(key[ENTITY[verb]], value == "1")
                if verb == "rev":
                    reverse[0] = value == "1"
            elif verb in ("odur", "cdur", "cdelay"):
                # Saved on the device: note the first value seen, so a failed run can name what it left changed
                changed_numbers.setdefault(ENTITY[verb], state.get(ENTITY[verb]))
                client.number_command(key[ENTITY[verb]], float(value))
            elif verb == "loglevel":
                client.select_command(key[ENTITY[verb]], value)
            elif verb in STEP_VERBS:
                await steps(step.count, 30, 1 if verb == "dn" else -1)
            elif verb == "wait":
                await asyncio.sleep(float(value))
                continue
            # press= of a door button counts like toggle; any other press leaves this as it was.
            # A Stop, or a toggle or press sent while the door moved, is the plan's own stop attempt:
            # cleanup sends no further pulse after it, since on a single-button opener that restarts the door
            # A command against the motion under way stops the door first (see track above). Either way,
            # once the cover has rested and then moves again, that is a new move and a Stop is safe again.
            # A close with a warning always leaves a Stop to send: only Security+ 2.0 has it, where a Stop never
            # starts a door
            if value in CLOSE_BUTTONS:
                track.update(moved=True, stop=None, reversal=False)
            elif verb == "stop" or (door_pulse and door_was_moving) or against:
                track.update(
                    moved=False,
                    stop=step.text,
                    reversal=True,
                    rested=False,
                    want=going
                    if against
                    else (
                        {"IS_OPENING": "IS_CLOSING", "IS_CLOSING": "IS_OPENING"}.get(
                            operation
                        )
                        if door_pulse and door_was_moving
                        else None
                    ),
                )
            elif asks in DOOR_VERBS or door_pulse:
                track.update(moved=True, stop=None, reversal=False)
            saw(f"SENT {step.text}")
            ev(f"SENT {step.text}")
        # The settle and the final check stay inside the guard: Ctrl-C or a failed check here
        # still stops a door the plan set moving
        await asyncio.sleep(args.settle)
        if link.ended.done():
            raise RunFailed("connection lost; no current state")
        end_checks()
    except BaseException:  # includes CancelledError and KeyboardInterrupt
        for obj, before in changed_numbers.items():
            ev(
                f"WARNING: {obj} is left at {state.get(obj)} (was {before}); it is saved on the device,"
                " set it back"
            )
        if track["moved"] and link.ended.done():
            ev("NOT SENT stop: the connection had already dropped; check the door")
        elif track["moved"]:
            try:
                await stop_door()
            except BaseException as err:  # noqa: BLE001 - keep the original error, report this one
                ev(f"stop after the failure did not go out: {err!r}; check the door")
        elif track["stop"]:
            operation = state.get("door", (0, "IDLE"))[1]
            ev(
                f"NOT SENT stop: the plan already sent {track['stop']} and the door shows {operation}; "
                "a rejected Stop or an unfinished reversal leaves the door moving; check the door"
            )
        raise
    closing = True
    with contextlib.suppress(Exception):
        await client.disconnect()
    ev(f"END {shown()}")


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("host")
    parser.add_argument("plan")
    parser.add_argument("--key", help="API encryption key, if the build sets one")
    parser.add_argument("--log", help="append the timeline to this file")
    parser.add_argument(
        "--filter", default=DEFAULT_FILTER, help="regex for device log lines to print"
    )
    parser.add_argument(
        "--settle", type=float, default=3.0, help="seconds to wait after the last token"
    )
    parser.add_argument(
        "--no-motion-check",
        action="store_true",
        help="do not fail when the door shows no change after a door command (plans that expect it to ignore one)",
    )
    parser.add_argument(
        "--no-position-check",
        action="store_true",
        help="do not fail when the position does not follow a move, or when no move can be judged",
    )
    args = parser.parse_args()
    args.steps = parse_plan(args.plan)
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
