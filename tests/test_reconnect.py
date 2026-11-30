"""A telnet connection the unit has reset must be replaced, not reused.

Found 2026-11-30: the Converge reset xap_controller's telnet session. The write
raised ConnectionResetError, XAPCommand turned it into XAPCommError and kept the
dead socket, and TelnetConnection.open() - a no-op while it holds a writer - never
made a new one. Every command and every test_connection() after that failed at
once with ECONNRESET, for ten days, until the integration was reloaded.

These drive the real TelnetConnection; only the socket underneath it is faked.
"""

import asyncio
import pathlib
import sys
import threading

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))

from XAPX00.XAPX00 import XAPX00, XAPCommError, TelnetConnection  # noqa: E402


class Unit:
    """The far end: answers VER while the current socket is alive."""

    def __init__(self):
        self.connects = 0
        self.refuse_connect = False
        self.silent = False


class FakeSocket:
    def __init__(self, unit):
        self.unit = unit
        self.dead = False
        self.pending = ""

    # writer side
    def write(self, text):
        if self.dead:
            raise ConnectionResetError(104, "Connection reset by peer")
        self.pending += "OK> #D0 VER 4.4.0.31\r"

    async def drain(self):
        if self.dead:
            raise ConnectionResetError(104, "Connection reset by peer")

    def close(self):
        if self.dead:
            raise ConnectionResetError(104, "Connection reset by peer")

    # reader side
    async def read(self, n):
        if self.unit.silent:
            await asyncio.sleep(10)
        if self.dead or not self.pending:
            return ""
        out, self.pending = self.pending[:n], self.pending[n:]
        return out


class FakeTelnet(TelnetConnection):
    def __init__(self, unit):
        self.unit = unit
        self.host, self.port, self.timeout = "converge", 23, 0.2
        self.username = self.password = None
        self._reader = self._writer = None
        self._loop = asyncio.new_event_loop()
        self.sock = None

    async def _async_connect(self):
        if self.unit.refuse_connect:
            raise ConnectionRefusedError(111, "Connection refused")
        self.unit.connects += 1
        self.sock = FakeSocket(self.unit)
        self._reader = self._writer = self.sock


def make_xap():
    unit = Unit()
    x = XAPX00.__new__(XAPX00)
    x.XAPType = "CP880T"
    x.XAPCMD = "#D"
    x.unit_types = {}
    x._commlock = threading.Lock()
    x._maxgain_cache = {}
    x.connection_type = "telnet"
    x.telnet_host, x.telnet_port = "converge", 23
    x.connectionLive = 0
    x._last_attempt = 0
    x._retry_interval = 0
    x.UID = None
    x._serialconn = FakeTelnet(unit)
    return x, unit


def test_a_reset_connection_is_replaced_and_the_command_retried():
    x, unit = make_xap()
    assert x.XAPCommand("VER") == "4.4.0.31"
    assert unit.connects == 1

    x._serialconn.sock.dead = True          # the unit drops the session

    assert x.XAPCommand("VER") == "4.4.0.31"
    assert unit.connects == 2
    assert x.connectionLive == 1


def test_a_failed_reconnect_does_not_leave_the_dead_socket_behind():
    x, unit = make_xap()
    x.XAPCommand("VER")
    x._serialconn.sock.dead = True
    unit.refuse_connect = True              # unit briefly unreachable

    with pytest.raises(XAPCommError):
        x.XAPCommand("VER")
    assert x.connectionLive == 0

    unit.refuse_connect = False             # unit back
    assert x.XAPCommand("VER") == "4.4.0.31"
    assert x.connectionLive == 1


def test_test_connection_recovers_after_a_reset():
    x, unit = make_xap()
    assert x.test_connection() is True
    x._serialconn.sock.dead = True
    unit.refuse_connect = True
    assert x.test_connection() is False

    unit.refuse_connect = False
    assert x.test_connection() is True


def test_a_timeout_drops_the_connection_so_a_late_reply_is_not_misread():
    x, unit = make_xap()
    x.XAPCommand("VER")
    unit.silent = True                      # accepts the command, never answers

    with pytest.raises(XAPCommError):
        x.XAPCommand("VER")
    assert x._serialconn._writer is None    # the next command starts on a fresh session
