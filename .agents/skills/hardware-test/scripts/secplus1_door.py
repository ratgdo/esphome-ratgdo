"""A Security+ 1.0 door for a ratgdo build, played through templates/secplus1_fake_opener.yaml.

  secplus1_door.py RATGDO_HOST FAKE_HOST SCENARIO OUT [--key KEY] [--fake-key KEY]

The fake opener logs each byte it hears; every 0x30 (TOGGLE_DOOR_PRESS) moves the model door here,
and the new status goes back to the fake for ratgdo's next 0x38 query. A moving door reaches its end
TRAVEL seconds later. Each scenario sets the starting state, what a toggle does to a closing door
(stop or reverse; openers differ) and the Home Assistant commands to send. The ratgdo and fake log
lines and the cover states are appended to OUT with host timestamps. The run ends with one line:
"END fake door=..." when it went as its scenario expects, "END FAIL" when the toggles or the end state are
wrong, or "END incomplete" when it proved nothing; the last two exit 1. Run the same scenarios on main and
on the PR and compare the timelines too.

A state change counts from the fake's own "status set to" line, not from when this script sent it: the
commands start once the fake has answered a query with the starting state, and a state that reaches the
fake later than LATE seconds after its toggle makes the run incomplete, since ratgdo stops waiting at 2 s.

A command's delay can wait for an event instead of the clock: "T2+0.3" is 0.3 s after the fake heard
the second toggle, "DCLOSING+0.1" is 0.1 s after ratgdo logged Door state=CLOSING. With the reply mode
"lag2" the fake reports the state from the second and later toggles LAG seconds late, so the opener
still reads the old state after a toggle that changed it. Keep LAG well under ratgdo's 2 s wait for
the next state, or the sequence expires before the case happens.
"""

import argparse
import asyncio
import contextlib
import re
import time

from _api import (
    RunFailed,
    connect,
    door_command,
    door_state,
    end_line,
    execute,
    log_text,
    stamp,
)
from aioesphomeapi import LogLevel

CODES = {
    "OPEN": 0x02,
    "CLOSED": 0x05,
    "STOPPED": 0x00,
    "OPENING": 0x01,
    "CLOSING": 0x04,
}
TRAVEL = 8.0

SCENARIOS = {
    # name: (start state, closing toggle model, reply to toggles, [(delay s, HA command)],
    #        (toggles the fake hears, the door's end state) on current main)
    # Comparing two builds alone passes when both are wrong the same way
    "open_from_stopped": ("STOPPED", "stop", True, [(3, "open")], (3, "OPEN")),
    "stop_while_closing": (
        "OPEN",
        "reverse",
        True,
        [(3, "close"), (6, "stop")],
        (3, "STOPPED"),
    ),
    "close_while_opening": (
        "CLOSED",
        "stop",
        True,
        [(3, "open"), (6, "close")],
        (3, "CLOSED"),
    ),
    "open_from_stopped_no_reply": (
        "STOPPED",
        "stop",
        False,
        [(3, "open")],
        (1, "STOPPED"),
    ),
    "open_close_from_ends": (
        "CLOSED",
        "stop",
        True,
        [(3, "open"), (16, "close")],
        (2, "CLOSED"),
    ),
    # Close while ratgdo still reads CLOSING after an Open's second toggle (ratgdo/esphome-ratgdo#790)
    "open_then_close_while_closing": (
        "STOPPED",
        "stop",
        "lag2",
        [(3, "open"), ("DCLOSING+0.1", "close")],
        (2, "STOPPED"),
    ),
    # Close right after an Open's first toggle, before ratgdo has read CLOSING
    "open_then_close_before_closing": (
        "STOPPED",
        "stop",
        "lag2",
        [(3, "open"), ("T1", "close")],
        (2, "STOPPED"),
    ),
    # Close behind a Stop whose second toggle is still to go
    "stop_then_close_while_closing": (
        "CLOSING",
        "reverse",
        True,
        [(3, "stop"), ("T1+0.3", "close")],
        (3, "CLOSED"),
    ),
}
LAG = 0.5
LATE = 1.0
APPLY_WAIT = 10.0  # seconds for the fake to log that it took a state
START_WAIT = 20.0  # seconds for a status query answered with the starting state
LEVEL_WAIT = (
    5.0  # seconds for the Log level select's state, at the start and after the restore
)
# The Door action the first line after a command must name. A Close goes out as a TOGGLE when there
# are no obstruction sensors, and an Open or Close against the motion stops the door first (STOP).
ANSWERS = {"open": {"OPEN"}, "close": {"CLOSE", "TOGGLE"}, "stop": {"STOP"}}
AGAINST = {"open": "CLOSING", "close": "OPENING"}
# Commands (by index) that log no Door action line by design: a Close while ratgdo reads CLOSING
# keeps the move
SILENT_COMMANDS = {"open_then_close_while_closing": {1}}
# (command index, state) that ratgdo must not have read, even once, when it acts on the command: from the
# first read on it sends other toggles
BEFORE_READ = {"open_then_close_before_closing": (1, "CLOSING")}
# What a toggle does from a state that does not depend on the opener model or the last travel
TOGGLE = {"CLOSED": "OPENING", "OPEN": "CLOSING", "OPENING": "STOPPED"}
GDO_LINES = re.compile(
    r"Door|door|expired|Sent byte: \[30\]|TOGGLE|Wall panel|emulation|Dropping|sequence|\[[WE]\]"
)


def parse_trigger(at: float | str) -> tuple[str, float | int | str, float]:
    """A command's delay: ("time", s, 0), ("toggle", n, s) or ("state", NAME, s)."""
    if not isinstance(at, str):
        return ("time", at, 0.0)
    what, _, after = at.partition("+")
    if what.startswith("T") and what[1:].isdigit():
        return ("toggle", int(what[1:]), float(after or 0))
    if what.startswith("D") and what[1:] in CODES:
        return ("state", what[1:], float(after or 0))
    raise SystemExit(f"bad command delay {at!r}")


def next_state(state: str, last_dir: str, closing_model: str) -> str:
    """The door state after a toggle press."""
    if state in TOGGLE:
        return TOGGLE[state]
    if state == "CLOSING":
        return "STOPPED" if closing_model == "stop" else "OPENING"
    return (
        "CLOSING" if last_dir == "OPENING" else "OPENING"
    )  # STOPPED: reverse the last travel


async def run(args: argparse.Namespace, ev) -> None:
    if args.scenario not in SCENARIOS:
        raise SystemExit(
            f"unknown scenario {args.scenario!r}; one of {', '.join(SCENARIOS)}"
        )
    start, closing_model, reply, commands, expected = SCENARIOS[args.scenario]
    problems = []  # anything that makes the run incomplete; checked before END
    finished = False  # set before this script's own disconnects

    def lost(which):
        async def on_stop(_expected: bool) -> None:
            if not finished:
                problems.append(f"{which} connection dropped")
                ev(f"DISCONNECTED {which}")

        return on_stop

    fake = await connect(args.fake, args.fake_key, on_stop=lost("fake opener"))
    _, svcs = await fake.list_entities_services()
    set_status = next((s for s in svcs if s.name == "set_status"), None)
    if set_status is None:
        raise SystemExit(
            "the fake opener has no set_status action; flash templates/secplus1_fake_opener.yaml"
        )
    gdo = await connect(args.ratgdo, args.key, on_stop=lost("ratgdo"))
    ents, _ = await gdo.list_entities_services()
    key = {e.object_id: e.key for e in ents}
    if "door" not in key:
        raise SystemExit("the ratgdo build has no door cover entity")
    door = {"state": start, "last_dir": "OPENING", "timer": None}
    triggers = [
        parse_trigger(at) for at, _ in commands
    ]  # bad ones stop the run before anything is sent
    changed = asyncio.Event()  # a log line the run waits for arrived
    tasks = []
    queries = [0]  # status queries the fake answered; none means the line is dead
    unanswered = [0]  # status queries left unanswered: the fake's 0x37 panel mode is on
    panel_answers = [
        0
    ]  # the fake's standard panel polls it answered; logged as sent, not as received
    toggles = [0]  # toggle presses the fake heard
    actions = [0]  # ratgdo Door action lines (Verbose only)
    action_verbs = []  # the action each of those lines names, in order
    action_reads = []  # the last state ratgdo had read before each of those lines
    ha = {"door": None}  # the last door state ratgdo published
    # ratgdo's current door state, as its log last gave it, and the last status it read from the fake: one
    # that it reads only once ("Door maybe") does not become its state
    decoded = {"state": None, "read": None}
    seen = []  # every "Door state=" ratgdo logged, in order
    applied = []  # every status byte the fake logged as taken, in order
    answered = []  # the status bytes the fake answered queries with since it last took a new one

    async def wait_until(done, seconds) -> bool:
        """Wait for log lines until done() holds; False when it did not in time."""
        try:
            async with asyncio.timeout(seconds):
                while not done():
                    changed.clear()
                    await changed.wait()
        except TimeoutError:
            return False
        return True

    async def report(state, toggled_at=None):
        """Give the fake a new status and wait until it logs that it took it."""
        at = len(applied)
        await execute(fake, set_status, {"door": CODES[state]})
        if not await wait_until(lambda: CODES[state] in applied[at:], APPLY_WAIT):
            problems.append(f"the fake never logged that it took {state}")
        elif toggled_at is not None and (took := time.monotonic() - toggled_at) > LATE:
            problems.append(
                f"the fake took {state} {took:.1f} s after its toggle, too close to ratgdo's 2 s wait"
            )
        ev(f"FAKE reports door={state}")

    def background(coro):
        task = asyncio.ensure_future(coro)

        def done(t):
            if not t.cancelled() and t.exception() is not None:
                problems.append(f"background step failed: {t.exception()!r}")
                ev(f"FAILED {t.exception()!r}")

        task.add_done_callback(done)
        tasks.append(task)
        return task

    def finish_travel(target, moving):
        async def travel():
            await asyncio.sleep(TRAVEL)
            if door["state"] == moving:
                door["state"] = target
                await report(target)

        if door["timer"]:
            door["timer"].cancel()
        door["timer"] = background(travel())

    async def on_toggle(press):
        toggled_at = time.monotonic()
        if not reply:
            ev(f"FAKE toggle ignored (state {door['state']})")
            return
        nxt = next_state(door["state"], door["last_dir"], closing_model)
        if nxt in ("OPENING", "CLOSING"):
            door["last_dir"] = nxt
            finish_travel("OPEN" if nxt == "OPENING" else "CLOSED", nxt)
        elif door["timer"]:
            door["timer"].cancel()
        door["state"] = nxt
        if reply == "lag2" and press >= 2:
            # The model changes now; the opener reports it LAG s later
            ev(f"FAKE door={nxt}, reported in {LAG} s")
            await asyncio.sleep(LAG)
        await report(nxt, toggled_at)

    def fake_log(m):
        t = log_text(m)
        if "rx 0x38 unanswered" in t:
            unanswered[0] += 1
        elif "rx 0x38" in t:
            queries[0] += 1
        elif "panel 0x38" in t:
            # The fake logs these as it sends them, so they show nothing reached ratgdo
            panel_answers[0] += 1
        if m := re.search(r"0x38 -> door 0x([0-9A-F]{2})", t):
            answered.append(int(m.group(1), 16))
            changed.set()
        if m := re.search(r"status set to 0x([0-9A-F]{2})", t):
            applied.append(int(m.group(1), 16))
            answered.clear()
            changed.set()
        if "rx 0x30" in t:
            toggles[0] += 1
            changed.set()
            ev(f"LINE toggle press (0x30) #{toggles[0]}")
            background(on_toggle(toggles[0]))
        elif re.search(r"rx 0x3[1-7]", t):
            ev("LINE " + t.split("]: ", 1)[-1])

    def gdo_log(m):
        t = log_text(m)
        if "Door action" in t:
            actions[0] += 1
            m = re.search(r"Door action: ([A-Z_]+)", t)
            action_verbs.append(m.group(1) if m else "")
            action_reads.append(decoded["read"])
            # A state unchanged since before the run shows only here
            if m := re.search(r"door state: ([A-Z]+)", t):
                decoded["state"] = m.group(1)
        if m := re.search(r"Door maybe ([A-Z]+)", t):
            decoded["read"] = m.group(1)
        if m := re.search(r"Door state=([A-Z]+)", t):
            decoded["state"] = decoded["read"] = m.group(1)
            seen.append(m.group(1))
            changed.set()
        if GDO_LINES.search(t):
            ev("GDO " + t[:150])

    def gdo_state(s):
        if getattr(s, "key", None) == key.get("log_level"):
            level["now"] = s.state
            before.setdefault("log_level", s.state)
            changed.set()
        if getattr(s, "key", None) == key.get("door"):
            ha["door"] = door_state(s)
            ev(f"HA door={ha['door']}")

    fake.subscribe_logs(fake_log, log_level=LogLevel.LOG_LEVEL_DEBUG)
    gdo.subscribe_logs(gdo_log, log_level=LogLevel.LOG_LEVEL_VERBOSE)
    # The log level the board had, set back at the end. The device sends the select's state when the
    # subscription starts; the run waits for it, so Verbose is never taken for the board's own level.
    before = {}
    level = {"now": None}

    async def wait_level(want=None) -> bool:
        """Wait for a log level state (or the one named); False when it did not arrive in time."""
        return await wait_until(
            lambda: level["now"] is not None and want in (None, level["now"]),
            LEVEL_WAIT,
        )

    gdo.subscribe_states(gdo_state)
    set_verbose = False
    if "log_level" in key:
        if level["now"] is None and not await wait_level():
            raise SystemExit(
                "the Log level select's state never arrived; nothing was changed or sent"
            )
        gdo.select_command(key["log_level"], "Verbose")
        set_verbose = True
    else:
        problems.append(
            "this build has no Log level select; the Door action and toggle lines need Verbose"
        )
    try:
        ev(
            f"SCENARIO {args.scenario}: start {start}, closing toggle {closing_model}, replies {reply}"
        )
        await report(start)
        if not await wait_until(lambda: CODES[start] in answered, START_WAIT):
            problems.append(f"no status query was answered with {start} before the run")
        sent_actions = []  # the Door action count when each command went out
        loop = asyncio.get_running_loop()
        began = loop.time()
        since = 0  # a state trigger counts states logged after the previous command
        for (kind, what, after), (_, cmd) in zip(triggers, commands, strict=True):
            if kind == "time":
                await asyncio.sleep(max(0.0, began + what - loop.time()))
            else:
                done = (
                    (lambda: toggles[0] >= what)
                    if kind == "toggle"
                    # Latched, so a state that a burst of late log lines carried in and out is
                    # reported as a missed window below instead of a 30 s timeout
                    else (lambda: what in seen[since:])
                )
                if not await wait_until(done, 30):
                    problems.append(
                        f"{cmd} never sent: no {'toggle ' + str(what) if kind == 'toggle' else what} in 30 s"
                    )
                    break
                await asyncio.sleep(after)
                if kind == "state" and decoded["state"] != what:
                    # Sending now would test a different path: the command's window has passed
                    problems.append(
                        f"{cmd} not sent: {what} was not ratgdo's current state after the trigger"
                        f" (now {decoded['state']}); likely late log lines, rerun the scenario"
                    )
                    break
            sent_actions.append((actions[0], decoded["state"]))
            since = len(seen)
            door_command(gdo, key["door"], cmd)
            ev(f"HA {cmd}")
        await asyncio.sleep(TRAVEL + 6)
        if unanswered[0]:
            problems.append(
                f"the fake left {unanswered[0]} status queries unanswered: its 0x37 panel mode is on"
                " (set_panel_0x37 false for these scenarios)"
            )
        if queries[0] == 0 and not (panel_answers[0] and seen):
            # With the standard panel on, ratgdo sends no 0x38 itself; its decoded "Door state="
            # lines are the proof that the panel's answers reached it
            problems.append(
                f"ratgdo decoded no door state from the fake's {panel_answers[0]} panel status answers:"
                " check the fake-to-ratgdo wiring and the line inversion"
                if panel_answers[0]
                else "the fake opener answered no status query: check the wiring and the line inversion"
            )
        # Every HA command is answered by its own Door action line (Verbose) before the next command
        # goes out: a later line, such as the firmware's own STOP, cannot stand in for one it ignored.
        # A scenario that sends commands must also put at least one toggle on the line
        silent = SILENT_COMMANDS.get(args.scenario, set())
        for i, (at, was) in enumerate(sent_actions):
            cmd = commands[i][1]
            end = sent_actions[i + 1][0] if i + 1 < len(sent_actions) else actions[0]
            if i in silent:
                # Logs nothing by design; a Door action line here means ratgdo acted on it after all
                if end > at:
                    problems.append(
                        f"HA {cmd} (command {i + 1}) should log no Door action line, but ratgdo logged"
                        f" {action_verbs[at]!r}"
                    )
                continue
            if end <= at:
                problems.append(
                    f"ratgdo logged no Door action line for HA {cmd} (command {i + 1};"
                    " is the log level Verbose?)"
                )
                continue
            if BEFORE_READ.get(args.scenario) == (i, action_reads[at]):
                problems.append(
                    f"ratgdo had already read {action_reads[at]} when it acted on HA {cmd}, which is another"
                    " case; rerun the scenario"
                )
            # Only the first line after the command answers it, and it must name that command: a
            # later one can be the firmware's own (a retry, a STOP)
            allowed = ANSWERS[cmd] | ({"STOP"} if AGAINST.get(cmd) == was else set())
            if action_verbs[at] not in allowed:
                problems.append(
                    f"the first Door action after HA {cmd} (command {i + 1}) was {action_verbs[at]!r},"
                    f" not one of {sorted(allowed)}"
                )
        if commands and not toggles[0]:
            problems.append("the fake opener heard no toggle press")
        if door["state"] in ("OPENING", "CLOSING"):
            problems.append(
                f"the fake door is still {door['state']} at the end, so the end state was not checked"
            )
        # The fake-to-ratgdo direction: at rest, ratgdo must publish the end the fake reports
        want = {"OPEN": 1.0, "CLOSED": 0.0}.get(door["state"])
        # STOPPED keeps the last known position (it can be 0 or 1), so it is proven by the states in
        # ratgdo's log together with an idle cover, not by the position
        stopped_ok = (
            decoded["state"] == decoded["read"] == "STOPPED"
            and ha["door"] is not None
            and ha["door"][1] == "IDLE"
        )
        if (want is not None and ha["door"] != (want, "IDLE")) or (
            door["state"] == "STOPPED" and not stopped_ok
        ):
            problems.append(
                f"ratgdo shows {ha['door']} while the fake reports {door['state']}: check the fake-to-ratgdo wire"
                + (
                    ", or run a scenario that ends OPEN or CLOSED first, so ratgdo logs that it reads STOPPED"
                    if door["state"] == "STOPPED" and decoded["read"] is None
                    else ""
                )
            )
        counts = f"{queries[0]} status queries answered, {toggles[0]} toggles, {actions[0]} Door action lines"
        if problems:
            raise RunFailed(f"incomplete: {'; '.join(problems)} ({counts})")
        if (toggles[0], door["state"]) != expected:
            raise RunFailed(
                f"FAIL: {toggles[0]} toggles and the door {door['state']}, not {expected[0]} and"
                f" {expected[1]} ({counts})"
            )
    finally:
        finished = True
        for task in tasks:
            if not task.done():
                task.cancel()
        if set_verbose:
            target = before["log_level"]
            try:
                gdo.select_command(key["log_level"], target)
                if not await wait_level(target):
                    ev(
                        f"WARNING: the log level shows {level['now']}, not {target} as before the run;"
                        " set it back"
                    )
            except Exception as err:  # noqa: BLE001 - report, then go on closing
                ev(f"WARNING: the log level was not set back to {target}: {err!r}")
        with contextlib.suppress(Exception):
            await gdo.disconnect()
        with contextlib.suppress(Exception):
            await fake.disconnect()
    ev(f"END fake door={door['state']} ha door={ha['door']} ({counts})")


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("ratgdo")
    parser.add_argument("fake")
    parser.add_argument("scenario")
    parser.add_argument("out")
    parser.add_argument(
        "--key", help="API encryption key of the ratgdo build, if it sets one"
    )
    parser.add_argument(
        "--fake-key", help="API encryption key of the fake opener, if it sets one"
    )
    args = parser.parse_args()
    with open(args.out, "a") as out:

        def ev(msg: str) -> None:
            line = f"{stamp()} {msg}"
            print(line, flush=True)
            out.write(line + "\n")
            out.flush()

        with end_line(ev):
            asyncio.run(run(args, ev))


if __name__ == "__main__":
    main()
