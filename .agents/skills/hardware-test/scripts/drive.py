"""Drive a ratgdo build over the native API and log what it reports, with host timestamps.

  drive.py HOST PLAN [--key NOISE_KEY] [--log OUT] [--filter REGEX] [--settle S]

PLAN is a comma separated list of tokens, run in order. "TOKEN@MS" sleeps MS milliseconds first.

  open | close | stop        Home Assistant cover open / close / stop
  pos=NN                     cover position NN percent
  toggle | sync | restart    press the Toggle door / Sync / Restart button (Sync needs one in the build)
  reset                      press Encoder Calibration Reset
  rev=0 | rev=1              Encoder Reverse switch
  odur=S | cdur=S            Opening / Closing duration numbers
  loglevel=NAME              Log level select (Verbose shows the traces)
  dn | up                    one fake encoder step, count down / up (templates/fake_encoder.yaml)
  dn*N | up*N                N steps 30 ms apart in one action call
  fwd | back | fwdh | backh  fake encoder bursts (120 or 60 cycles, count down / up)
  press=OBJECT_ID            press any button by object id
  wait=S                     sleep S seconds

The device log is subscribed at DEBUG and lines matching --filter are printed, and every entity state
change is printed. Dry contact builds log "Door action:" only when the Log level select is Verbose, so
start a plan with loglevel=Verbose when the pulses matter. The last line is "END door=(position, operation) enc=N".
Keep a raw serial capture as well: a filter that misses a line hides it here.
"""

import argparse
import asyncio
import contextlib
from dataclasses import dataclass
import inspect
import re
import time

from aioesphomeapi import APIClient, LogLevel

DEFAULT_FILTER = (
    r"Door state|Door action|Encoder|boundary|not moving|already sent|Moving to|"
    r"encoder keeps|obstruction|Obstruction|obstfake|calibration|[Ss]ync|\[[WE]\]"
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
            if verb not in ("dn", "up") or not n.isdigit() or int(n) < 1:
                raise SystemExit(
                    f"bad token {token!r}: only dn and up take *N (N >= 1)"
                )
            count = int(n)
        ok = True
        if gap and not gap.isdigit():
            ok = False
        elif verb in ("open", "close", "stop", "dn", "up", *BUTTONS, *BURSTS):
            ok = value == ""
        elif verb == "pos":
            ok = value.isdigit() and 0 <= int(value) <= 100
        elif verb == "rev":
            ok = value in ("0", "1")
        elif verb in ("odur", "cdur", "wait"):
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
        steps.append(Step(int(gap) if gap else 0, verb, value, count, action))
    return steps


def stamp() -> str:
    now = time.time()
    return (
        time.strftime("%H:%M:%S", time.localtime(now))
        + f".{int(now * 1000) % 1000:03d}"
    )


async def connect(
    host: str, key: str | None, tries: int = 60, on_stop=None
) -> APIClient:
    error: Exception | None = None
    for _ in range(tries):
        try:
            client = APIClient(host, 6053, None, noise_psk=key)
            await client.connect(login=True, on_stop=on_stop)
            return client
        except Exception as err:  # noqa: BLE001 - the device may still be booting
            error = err
            await asyncio.sleep(1)
    raise SystemExit(f"could not connect to {host}: {error!r}")


async def run(args: argparse.Namespace) -> None:
    out = open(args.log, "a") if args.log else None  # noqa: SIM115

    def ev(msg: str) -> None:
        line = f"{stamp()} {msg}"
        print(line, flush=True)
        if out:
            out.write(line + "\n")
            out.flush()

    dropped = asyncio.Event()
    restarting = False

    closing = False  # set before this script's own disconnect; a device reboot also reports expected=True

    async def on_stop(_expected: bool) -> None:
        if closing:
            return
        dropped.set()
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
    required = {"door"}
    if verbs & {"dn", "up", "fwd", "back", "fwdh", "backh", "rev", "reset"}:
        required.add("encoder")
    needs = {
        "rev": "encoder_reverse",
        "odur": "opening_duration",
        "cdur": "closing_duration",
        "loglevel": "log_level",
    }
    required |= {needs[v] for v in verbs if v in needs}
    required |= {BUTTONS[v] for v in verbs if v in BUTTONS}
    required |= {BURSTS[v] for v in verbs if v in BURSTS}
    required |= {step.value for step in args.steps if step.verb == "press"}
    missing = sorted(obj for obj in required if obj not in key)
    if verbs & {"dn", "up"} and "steps" not in svc:
        missing.append("steps action (templates/fake_encoder.yaml)")
    if missing:
        raise SystemExit(f"the device has no {', '.join(missing)}; nothing was sent")
    select = next((e for e in ents if e.object_id == "log_level"), None)
    options = list(getattr(select, "options", []) or [])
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
    if verbs & {"dn", "up"} and not verbs & {
        "fwd",
        "back",
        "fwdh",
        "backh",
        "reset",
        "rev",
    }:
        expected_steps = sum(
            s.count if s.verb == "up" else -s.count
            for s in args.steps
            if s.verb in ("dn", "up")
        )
    state: dict[str, object] = {}
    pattern = re.compile(args.filter)

    def on_state(s) -> None:
        obj = name.get(s.key)
        if obj == "door":
            value = (round(s.position, 2), s.current_operation.name)
        else:
            value = getattr(s, "state", None)
        if state.get(obj) != value:
            state[obj] = value
            if obj == "encoder" and "encoder_start" not in state:
                state["encoder_start"] = value
            ev(f"STATE {obj}={value}")

    def on_log(msg) -> None:
        text = re.sub(r"\x1b\[[0-9;]*m", "", msg.message.decode(errors="replace"))
        if pattern.search(text):
            ev("LOG " + text[:160])

    client.subscribe_states(on_state)
    client.subscribe_logs(on_log, log_level=LogLevel.LOG_LEVEL_DEBUG)
    await asyncio.sleep(1.5)

    async def steps(n: int, period: int, direction: int) -> None:
        values = {"n": n, "period_ms": period, "dir": direction}
        # A kit whose steps action takes extra arguments gets their zero value
        for arg in svc["steps"].args:
            values.setdefault(arg.name, 0)
        result = client.execute_service(svc["steps"], values)
        if inspect.isawaitable(result):  # a coroutine in newer aioesphomeapi releases
            await result

    moved = (
        False  # a door command went out; a failure after it sends Stop before giving up
    )
    try:
        for step in args.steps:
            if step.gap_ms:
                await asyncio.sleep(step.gap_ms / 1000)
            if dropped.is_set():
                raise SystemExit(f"connection lost before {step.text!r}")
            verb, value = step.verb, step.value
            if verb == "open":
                client.cover_command(key["door"], position=1.0)
            elif verb == "close":
                client.cover_command(key["door"], position=0.0)
            elif verb == "stop":
                client.cover_command(key["door"], stop=True)
            elif verb == "pos":
                client.cover_command(key["door"], position=int(value) / 100)
            elif verb in BUTTONS:
                client.button_command(key[BUTTONS[verb]])
                if verb == "restart":
                    restarting = True
                    ev("SENT restart")
                    try:
                        await asyncio.wait_for(dropped.wait(), 30)
                    except TimeoutError:
                        raise SystemExit(
                            "the device never dropped the connection after restart"
                        ) from None
                    ev("END restarted (connection dropped)")
                    return
            elif verb == "press":
                client.button_command(key[value])
            elif verb == "rev":
                client.switch_command(key["encoder_reverse"], value == "1")
            elif verb in ("odur", "cdur"):
                client.number_command(
                    key["opening_duration" if verb == "odur" else "closing_duration"],
                    float(value),
                )
            elif verb == "loglevel":
                client.select_command(key["log_level"], value)
            elif verb in ("dn", "up"):
                await steps(step.count, 30, 1 if verb == "dn" else -1)
            elif verb in BURSTS:
                client.button_command(key[BURSTS[verb]])
            elif verb == "wait":
                await asyncio.sleep(float(value))
                continue
            # Any button press counts: press=toggle_door (or another door button) moves the door too
            moved = moved or verb in ("open", "close", "pos", "toggle", "press")
            ev(f"SENT {step.text}")
        # The settle and the final check stay inside the guard: Ctrl-C or a failed check here
        # still stops a door the plan set moving
        await asyncio.sleep(args.settle)
        if dropped.is_set():
            ev("END connection lost; no current state")
            raise SystemExit(1)
        ev(f"END door={state.get('door')} enc={state.get('encoder')}")
        if expected_steps is not None and "encoder" in state:
            moved_by = int(state["encoder"] - state["encoder_start"])
            if moved_by != expected_steps:
                ev(
                    f"END incomplete: the encoder moved {moved_by}, the plan stepped {expected_steps}"
                )
                raise SystemExit(1)
        if silent := [
            obj for obj in ("door", "encoder") if obj in required and obj not in state
        ]:
            ev(f"END incomplete: no state ever arrived for {', '.join(silent)}")
            raise SystemExit(1)
    except BaseException:  # includes CancelledError and KeyboardInterrupt
        if moved and dropped.is_set():
            ev("NOT SENT stop: the connection had already dropped; check the door")
        elif moved:
            try:
                client.cover_command(key["door"], stop=True)
                ev("SENT stop (the plan did not finish after a door command)")
                await asyncio.sleep(0.5)
            except BaseException as err:  # noqa: BLE001 - keep the original error, report this one
                ev(f"stop after the failure did not go out: {err!r}; check the door")
        raise
    closing = True
    with contextlib.suppress(Exception):
        await client.disconnect()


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
    args = parser.parse_args()
    args.steps = parse_plan(args.plan)
    asyncio.run(run(args))


if __name__ == "__main__":
    main()
