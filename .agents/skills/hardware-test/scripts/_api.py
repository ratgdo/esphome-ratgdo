"""Native API helpers shared by drive.py, snapshot.py and secplus1_door.py."""

import asyncio
import contextlib
import inspect
from pathlib import Path
import re
import time

from aioesphomeapi import (
    APIClient,
    APIConnectionError,
    BadNameAPIError,
    EncryptionPlaintextAPIError,
    InvalidAuthAPIError,
    InvalidEncryptionKeyAPIError,
    RequiresEncryptionAPIError,
)

ANSI = re.compile(r"\x1b\[[0-9;]*m")
# Errors a retry cannot clear: the key, the encryption setting or the device name is wrong. A name
# that does not resolve is retried, since a .local name is gone while the device reboots.
PERMANENT = (
    BadNameAPIError,
    EncryptionPlaintextAPIError,
    InvalidAuthAPIError,
    InvalidEncryptionKeyAPIError,
    RequiresEncryptionAPIError,
)
# A device that restarts closes its connections first; a lost link does not
NO_GOODBYE = "the device did not close the connection after the restart press: no proof of a restart"
# Home Assistant cover commands by verb
COVER = {"open": {"position": 1.0}, "close": {"position": 0.0}, "stop": {"stop": True}}


async def connect(
    host: str, key: str | None, timeout: float = 60, on_stop=None
) -> APIClient:
    """Connect and log in, retrying once a second while the device boots, for `timeout` seconds.

    The limit is time, not tries: one try against a device that accepts and never answers takes up to a
    minute itself, and is cut short at the limit."""
    error: Exception | None = None
    end = time.monotonic() + timeout
    while error is None or time.monotonic() < end:
        try:
            async with asyncio.timeout(end - time.monotonic()):
                client = APIClient(host, 6053, None, noise_psk=key)
                await client.connect(login=True, on_stop=on_stop)
            return client
        except PERMANENT as err:
            raise SystemExit(f"could not connect to {host}: {err!r}") from None
        except (
            APIConnectionError,
            OSError,
            TimeoutError,
        ) as err:  # the device may still be booting
            error = err
            await asyncio.sleep(1)
    raise SystemExit(f"could not connect to {host}: {error!r}")


class Link:
    """How one connection of connect() ended, with its on_stop; each connection needs a new one."""

    def __init__(self) -> None:
        # True when the device closed the connection itself
        self.ended: asyncio.Future[bool] = asyncio.get_running_loop().create_future()

    async def on_stop(self, goodbye: bool) -> None:
        if not self.ended.done():
            self.ended.set_result(goodbye)

    async def restart(self, client: APIClient, key: int) -> None:
        """Press the Restart button; SystemExit unless the device then closes this connection."""
        client.button_command(key)
        try:
            goodbye = await asyncio.wait_for(asyncio.shield(self.ended), 30)
        except TimeoutError:
            raise SystemExit(
                "the device never dropped the connection after the restart press"
            ) from None
        if not goodbye:
            raise SystemExit(NO_GOODBYE)


def log_text(msg) -> str:
    """A device log line as plain text."""
    return ANSI.sub("", msg.message.decode(errors="replace"))


def door_state(s) -> tuple[float, str]:
    """A cover state as (position, operation), the form every timeline prints."""
    return round(s.position, 2), s.current_operation.name


def door_command(client: APIClient, key: int, verb: str) -> None:
    """Send a Home Assistant open, close or stop to the cover."""
    client.cover_command(key, **COVER[verb])


async def execute(client: APIClient, service, values: dict) -> None:
    """Run an API action; execute_service is a coroutine in newer aioesphomeapi releases."""
    result = client.execute_service(service, values)
    if inspect.isawaitable(result):
        await result


class RunFailed(SystemExit):
    """A run that ended with a result of its own that is not a pass: exit code 1, "END <word>: <why>"."""

    def __init__(self, why: str, word: str = "incomplete") -> None:
        super().__init__(1)
        self.end = f"{word}: {why}"


@contextlib.contextmanager
def end_line(ev):
    """Log the END line of a run that raises, after its cleanup, so its log cannot read as a finished one."""
    try:
        yield
    except RunFailed as err:
        ev(f"END {err.end}")
        raise
    except BaseException as err:
        ev(f"END incomplete: cut off by {err!r}")
        raise


def stamp() -> str:
    """Wall-clock time with milliseconds, so timelines from different scripts line up."""
    now = time.time()
    return (
        time.strftime("%H:%M:%S", time.localtime(now))
        + f".{int(now * 1000) % 1000:03d}"
    )


@contextlib.contextmanager
def timeline(path):
    """The run's ev(): prints a line with its time and appends it to path, if given; closes with end_line()."""
    with (
        Path(path).open("a", encoding="utf-8")
        if path
        else contextlib.nullcontext() as out
    ):

        def ev(msg: str) -> None:
            line = f"{stamp()} {msg}"
            print(line, flush=True)
            if out:
                out.write(line + "\n")
                out.flush()

        ev("RUN START")  # capture_diff.py reads an appended file from its last one
        with end_line(ev):
            yield ev
