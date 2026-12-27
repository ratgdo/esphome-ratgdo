"""Record a ratgdo build's entities, their states and its config dump, for an A/B comparison.

  snapshot.py HOST OUT [--key NOISE_KEY] [--restart]

Writes one line per entity (type, object id, name, device class, category, icon), every state the
device sends in the first 15 s, and the ratgdo lines of the config dump. Run it against both builds
and diff the two files: an entity that appeared, vanished or changed its name or class shows up at once.
--restart reboots first, which also shows that saved settings come back after a reboot.
"""

import argparse
import asyncio
import contextlib
from pathlib import Path
import re
import time

from _api import NO_GOODBYE, connect, door_state, log_text
from aioesphomeapi import LogLevel


async def run(args: argparse.Namespace) -> None:
    t0 = time.monotonic()
    with Path(args.out).open("w", encoding="utf-8") as out:

        def ev(msg: str) -> None:
            # Elapsed time goes to the console only: the file holds stable records, so an A/B diff of two
            # snapshots shows only what changed
            print(f"+{time.monotonic() - t0:7.2f} {msg}", flush=True)
            out.write(msg + "\n")
            out.flush()

        # Any drop of the connection in use counts: a reboot closes it with expected=True too, and the
        # capture ends before this script disconnects
        dropped = asyncio.Event()

        said_goodbye = False

        async def on_stop(expected: bool) -> None:
            nonlocal said_goodbye
            said_goodbye = expected
            dropped.set()

        client = await connect(args.host, args.key, on_stop=on_stop)
        if args.restart:
            # The press is only proven when the connection it was sent on drops; a reboot fast enough
            # to finish between two probes is still seen this way
            ents, _ = await client.list_entities_services()
            restart = next((e.key for e in ents if e.object_id == "restart"), None)
            if restart is None:
                raise SystemExit("the build has no Restart button; --restart needs one")
            client.button_command(restart)
            try:
                await asyncio.wait_for(dropped.wait(), 30)
            except TimeoutError:
                raise SystemExit(
                    "the device never dropped the connection after the restart press"
                ) from None
            if not said_goodbye:
                raise SystemExit(NO_GOODBYE)
            ev("connection dropped after restart")
            await asyncio.sleep(2)
            dropped.clear()
            client = await connect(args.host, args.key, on_stop=on_stop)
            ev("reconnected after restart")
        info = await client.device_info()
        ev(f"DEVICE {info.esphome_version} {info.compilation_time}")
        ents, _ = await client.list_entities_services()
        name = {}
        for e in sorted(ents, key=lambda e: (type(e).__name__, e.object_id)):
            name[e.key] = e.object_id
            ev(
                f"ENT {type(e).__name__} {e.object_id} name={e.name!r} "
                f"dc={getattr(e, 'device_class', '')!r} cat={e.entity_category.name} icon={e.icon!r}"
            )

        if not ents:
            ev("EMPTY: the device listed no entities; the snapshot is incomplete")
            raise SystemExit(1)
        got = {"states": 0, "config": 0}

        def on_state(s) -> None:
            got["states"] += 1
            value = getattr(s, "state", None)
            if type(s).__name__ == "CoverState":
                value = door_state(s)
            ev(
                f"STATE {name.get(s.key)}={value!r} missing={getattr(s, 'missing_state', None)}"
            )

        def on_log(msg) -> None:
            text = log_text(msg)
            if "[C]" in text and re.search(r"ratgdo|RATGDO", text):
                got["config"] += (
                    1  # ratgdo's own dump; Wi-Fi or logger [C] lines do not count
                )
            if re.search(r"ratgdo|RATGDO|Encoder|\[[WE]\]", text):
                ev("LOG " + text.replace("\n", " | "))

        client.subscribe_states(on_state)
        client.subscribe_logs(
            on_log, log_level=LogLevel.LOG_LEVEL_DEBUG, dump_config=True
        )
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(dropped.wait(), 15)
        if dropped.is_set():
            ev("DISCONNECTED before the 15 s capture ended; the snapshot is incomplete")
            raise SystemExit(1)
        await client.disconnect()
        if not got["states"] or not got["config"]:
            ev(
                f"EMPTY: {got['states']} states and {got['config']} ratgdo config dump lines arrived; the snapshot is incomplete"
            )
            raise SystemExit(1)


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("host")
    parser.add_argument("out")
    parser.add_argument("--key")
    parser.add_argument("--restart", action="store_true")
    asyncio.run(run(parser.parse_args()))


if __name__ == "__main__":
    main()
