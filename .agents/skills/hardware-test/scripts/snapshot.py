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
import re
import time

from aioesphomeapi import APIClient, LogLevel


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
    t0 = time.monotonic()
    with open(args.out, "w") as out:

        def ev(msg: str) -> None:
            line = f"+{time.monotonic() - t0:7.2f} {msg}"
            print(line, flush=True)
            out.write(line + "\n")

        client = await connect(args.host, args.key)
        if args.restart:
            # The press is only proven when the connection it was sent on drops; a reboot fast enough
            # to finish between two probes is still seen this way
            dropped = asyncio.Event()

            # A reboot closes the connection with expected=True too, so any drop counts here
            async def on_stop(_expected: bool) -> None:
                dropped.set()

            with contextlib.suppress(Exception):
                await client.disconnect()
            client = await connect(args.host, args.key, on_stop=on_stop)
            ents, _ = await client.list_entities_services()
            client.button_command(next(e.key for e in ents if e.object_id == "restart"))
            try:
                await asyncio.wait_for(dropped.wait(), 30)
            except TimeoutError:
                raise SystemExit(
                    "the device never dropped the connection after the restart press"
                ) from None
            ev("connection dropped after restart")
            await asyncio.sleep(2)
        # The capture below counts only if this connection stays up for all of it
        lost = asyncio.Event()

        async def on_capture_stop(_expected: bool) -> None:
            lost.set()  # the capture ends before this script disconnects, so any drop is early

        with contextlib.suppress(Exception):
            await client.disconnect()
        client = await connect(args.host, args.key, on_stop=on_capture_stop)
        if args.restart:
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
                value = (round(s.position, 2), s.current_operation.name)
            ev(
                f"STATE {name.get(s.key)}={value!r} missing={getattr(s, 'missing_state', None)}"
            )

        def on_log(msg) -> None:
            text = re.sub(r"\x1b\[[0-9;]*m", "", msg.message.decode(errors="replace"))
            if "[C]" in text:
                got["config"] += 1
            if re.search(r"ratgdo|RATGDO|Encoder|\[[WE]\]", text):
                ev("LOG " + text.replace("\n", " | "))

        client.subscribe_states(on_state)
        client.subscribe_logs(
            on_log, log_level=LogLevel.LOG_LEVEL_DEBUG, dump_config=True
        )
        with contextlib.suppress(TimeoutError):
            await asyncio.wait_for(lost.wait(), 15)
        if lost.is_set():
            ev("DISCONNECTED before the 15 s capture ended; the snapshot is incomplete")
            raise SystemExit(1)
        await client.disconnect()
        if not got["states"] or not got["config"]:
            ev(
                f"EMPTY: {got['states']} states and {got['config']} config dump lines arrived; the snapshot is incomplete"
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
