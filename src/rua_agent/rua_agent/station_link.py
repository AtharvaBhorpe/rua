"""A link to NormaCore Station: the newest register dump of every servo on every bus, and register writes.

Station (one binary, `pixi run station`) owns the serial buses. Its Python client is vendored under vendor/norma_core
(MIT) and imports itself by absolute paths, so that directory goes on sys.path here.
"""

import asyncio
import logging
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent / "vendor" / "norma_core"))
from software.station.shared.station_py import new_station_client, send_commands  # noqa: E402
from target.gen_python.protobuf.drivers.st3215 import st3215  # noqa: E402
from target.gen_python.protobuf.station import commands, drivers  # noqa: E402

log = logging.getLogger("rua.station")
QUIET_S = 3.0   # no state for this long: connect again


def decode(entry: bytes) -> dict:
    """One `st3215/inference` entry -> {bus serial: {servo id: register dump}}. A servo without a dump is left out."""
    out = {}
    for b in st3215.InferenceStateReader(memoryview(entry)).get_buses() or []:
        if b.get_bus() is not None:
            out[b.get_bus().get_serial_number()] = {m.get_id(): bytes(m.get_state()) for m in b.get_motors() or [] if len(m.get_state() or b"")}
    return out


class StationLink:
    def __init__(self, host="127.0.0.1:8888"):
        self.host = host
        self._state, self._client, self._loop, self._stop = ({}, 0.0), None, None, False

    def start(self):
        threading.Thread(target=lambda: asyncio.run(self._run()), daemon=True, name="station-link").start()

    def stop(self):
        self._stop = True

    def latest(self):
        """(state, the time.monotonic() it arrived at); ({}, 0.0) before the first."""
        return self._state

    async def _run(self):
        self._loop = asyncio.get_running_loop()
        while not self._stop:
            try:
                self._client = await new_station_client(self.host, log)
                q = asyncio.Queue()
                self._client.follow("st3215/inference", q)
                while not self._stop:
                    e = await asyncio.wait_for(q.get(), QUIET_S)
                    while not q.empty():   # only the newest: the client stalls the whole connection behind a slow reader
                        e = q.get_nowait()
                    if e is None:          # the stream ended
                        break
                    self._state = (decode(bytes(e.Data)), time.monotonic())
            except Exception as err:       # Station not up, gone quiet, or the connection dropped: try again
                log.warning("Station link: %r", err)
            finally:
                if self._client is not None:
                    self._client.close_connection()
                    self._client = None
            await asyncio.sleep(1.0)

    def _send(self, serial, **kind):
        if self._client is None:
            raise ConnectionError(f"not connected to Station at {self.host}")
        cmd = commands.DriverCommand(type=drivers.StationCommandType.STC_ST3215_COMMAND,
                                     body=st3215.Command(target_bus_serial=serial, **kind).encode())
        asyncio.run_coroutine_threadsafe(asyncio.wait_for(send_commands(self._client, [cmd]), 1.0), self._loop).result(2.0)

    def write(self, serial, servo, register, value: bytes):
        self._send(serial, write=st3215.ST3215WriteCommand(motor_id=servo, address=register, value=value))

    def sync_write(self, serial, register, values: dict):
        self._send(serial, sync_write=st3215.ST3215SyncWriteCommand(
            address=register, motors=[st3215.ST3215SyncWriteCommand_MotorWrite(motor_id=i, value=v) for i, v in values.items()]))
