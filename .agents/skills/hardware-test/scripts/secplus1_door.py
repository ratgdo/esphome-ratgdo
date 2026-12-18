"""A Security+ 1.0 door for a ratgdo build, played through templates/secplus1_fake_opener.yaml.

  secplus1_door.py RATGDO_HOST FAKE_HOST SCENARIO OUT

The fake opener logs each byte it hears; every 0x30 (TOGGLE_DOOR_PRESS) moves the model door here,
and the new status goes back to the fake for ratgdo's next 0x38 query. A moving door reaches its end
TRAVEL seconds later. Each scenario sets the starting state, what a toggle does to a closing door
(stop or reverse; openers differ) and the Home Assistant commands to send. The ratgdo and fake log
lines and the cover states are appended to OUT with host timestamps. Run the same scenarios on main
and on the PR and compare: the toggles (`Sent byte: [30]`) and door states must match.
"""

import argparse
import asyncio
import contextlib
import inspect
import re
import time

from aioesphomeapi import APIClient, LogLevel

_parser = argparse.ArgumentParser(
    description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
)
_parser.add_argument("ratgdo")
_parser.add_argument("fake")
_parser.add_argument("scenario")
_parser.add_argument("out")
_parser.add_argument(
    "--key", help="API encryption key of the ratgdo build, if it sets one"
)
_parser.add_argument(
    "--fake-key", help="API encryption key of the fake opener, if it sets one"
)
ARGS = _parser.parse_args()
RATGDO, FAKE, SCENARIO, OUT = ARGS.ratgdo, ARGS.fake, ARGS.scenario, ARGS.out
CODES = {
    "OPEN": 0x02,
    "CLOSED": 0x05,
    "STOPPED": 0x00,
    "OPENING": 0x01,
    "CLOSING": 0x04,
}
TRAVEL = 8.0

SCENARIOS = {
    # name: (start state, closing toggle model, reply to toggles, [(delay s, HA command)])
    "open_from_stopped": ("STOPPED", "stop", True, [(3, "open")]),
    "stop_while_closing": ("OPEN", "reverse", True, [(3, "close"), (6, "stop")]),
    "close_while_opening": ("CLOSED", "stop", True, [(3, "open"), (6, "close")]),
    "open_from_stopped_no_reply": ("STOPPED", "stop", False, [(3, "open")]),
    "open_close_from_ends": ("CLOSED", "stop", True, [(3, "open"), (16, "close")]),
}

out = open(OUT, "a")  # noqa: SIM115
t0 = time.monotonic()


def ev(msg):
    line = f"{time.monotonic() - t0:7.2f} {msg}"
    print(line, flush=True)
    out.write(line + "\n")
    out.flush()


async def main():
    if SCENARIO not in SCENARIOS:
        raise SystemExit(
            f"unknown scenario {SCENARIO!r}; one of {', '.join(SCENARIOS)}"
        )
    start, closing_model, reply, commands = SCENARIOS[SCENARIO]
    problems = []  # anything that makes the run incomplete; checked before END

    def lost(which):
        async def on_stop(_expected: bool) -> None:
            if not finished:
                problems.append(f"{which} connection dropped")
                ev(f"DISCONNECTED {which}")

        return on_stop

    finished = False
    fake = APIClient(FAKE, 6053, None, noise_psk=ARGS.fake_key)
    await fake.connect(login=True, on_stop=lost("fake opener"))
    _, svcs = await fake.list_entities_services()
    set_status = next(s for s in svcs if s.name == "set_status")
    gdo = APIClient(RATGDO, 6053, None, noise_psk=ARGS.key)
    await gdo.connect(login=True, on_stop=lost("ratgdo"))
    ents, _ = await gdo.list_entities_services()
    key = {e.object_id: e.key for e in ents}
    door = {
        "state": start,
        "last_dir": "OPENING" if start != "CLOSING" else "CLOSING",
        "timer": None,
    }

    async def put(state):
        # The model only changes once the fake has taken the new status
        result = fake.execute_service(set_status, {"door": CODES[state]})
        if inspect.isawaitable(result):  # a coroutine in newer aioesphomeapi releases
            await result
        door["state"] = state
        ev(f"FAKE door={state}")

    tasks = []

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
        async def run():
            await asyncio.sleep(TRAVEL)
            if door["state"] == moving:
                await put(target)

        if door["timer"]:
            door["timer"].cancel()
        door["timer"] = background(run())

    async def on_toggle():
        s = door["state"]
        if not reply:
            ev(f"FAKE toggle ignored (state {s})")
            return
        if s == "CLOSED":
            nxt = "OPENING"
        elif s == "OPEN":
            nxt = "CLOSING"
        elif s == "OPENING":
            nxt = "STOPPED"
        elif s == "CLOSING":
            nxt = "STOPPED" if closing_model == "stop" else "OPENING"
        else:  # STOPPED: the opposite of the last direction
            nxt = "CLOSING" if door["last_dir"] == "OPENING" else "OPENING"
        if nxt in ("OPENING", "CLOSING"):
            door["last_dir"] = nxt
            finish_travel("OPEN" if nxt == "OPENING" else "CLOSED", nxt)
        await put(nxt)

    queries = [0]  # status queries the fake answered; none means the line is dead

    def fake_log(m):
        t = re.sub(r"\x1b\[[0-9;]*m", "", m.message.decode(errors="replace"))
        if "rx 0x38" in t:
            queries[0] += 1
        if "rx 0x30" in t:
            ev("LINE toggle press (0x30)")
            background(on_toggle())
        elif re.search(r"rx 0x3[1-7]", t):
            ev("LINE " + t.split("]: ", 1)[-1])

    def gdo_log(m):
        t = re.sub(r"\x1b\[[0-9;]*m", "", m.message.decode(errors="replace"))
        if re.search(
            r"Door|door|expired|Sent byte: \[30\]|TOGGLE|Wall panel|emulation|\[[WE]\]",
            t,
        ):
            ev("GDO " + t[:150])

    def gdo_state(s):
        if getattr(s, "key", None) == key.get("door"):
            ev(f"HA door=({round(s.position, 2)}, {s.current_operation.name})")

    fake.subscribe_logs(fake_log, log_level=LogLevel.LOG_LEVEL_DEBUG)
    gdo.subscribe_logs(gdo_log, log_level=LogLevel.LOG_LEVEL_VERBOSE)
    gdo.subscribe_states(gdo_state)
    if "log_level" in key:
        gdo.select_command(key["log_level"], "Verbose")
    else:
        ev(
            "WARNING: this build has no Log level select; the Door action and toggle lines need Verbose"
        )
    try:
        await scenario(
            start, commands, model=(closing_model, reply), key=key, gdo=gdo, put=put
        )
        for task in tasks:
            if not task.done():
                task.cancel()
        finished = True
        if queries[0] == 0:
            problems.append(
                "the fake opener answered no status query: check the wiring and the line inversion"
            )
        if problems:
            ev(f"END incomplete: {'; '.join(problems)}")
            raise SystemExit(1)
        ev(f"END fake door={door['state']} ({queries[0]} status queries answered)")
    finally:
        finished = True
        for task in tasks:
            if not task.done():
                task.cancel()
        with contextlib.suppress(Exception):
            if "log_level" in key:
                gdo.select_command(key["log_level"], "Normal")
                await asyncio.sleep(0.5)
        with contextlib.suppress(Exception):
            await gdo.disconnect()
        with contextlib.suppress(Exception):
            await fake.disconnect()


async def scenario(start, commands, *, model, key, gdo, put):
    """Set the starting state, send the Home Assistant commands, and let the door finish."""
    ev(
        f"SCENARIO {SCENARIO}: start {start}, closing toggle {model[0]}, replies {model[1]}"
    )
    await put(start)
    last = 0
    for at, cmd in commands:
        await asyncio.sleep(at - last)
        last = at
        if cmd == "open":
            gdo.cover_command(key["door"], position=1.0)
        elif cmd == "close":
            gdo.cover_command(key["door"], position=0.0)
        elif cmd == "stop":
            gdo.cover_command(key["door"], stop=True)
        ev(f"HA {cmd}")
    await asyncio.sleep(TRAVEL + 6)


asyncio.run(main())
