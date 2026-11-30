"""
XAPX00 Control.

Adapted to python and XAP 800
Jay Love (jsloveiv@gmail.com)
(C) 2017

Based on the javascript library ap800js.lib:
Gentner/ClearOne AP800 Automatic Mixer Control Library
Copyright (C) 2005 Kade Consulting, LLC.  All rights reserved.
Author: Dan Rudman (dantelope)

This script may be freely copied and modified so long as it carries a
reference to the above copyright.  Any modifications to this script
must use this license and, thus, must itself be freely copyable and
modifiable under the same terms.


Issues:
Matrix Routing:
  Wildcard is not accepted for channels, why not?
  Add ability to turn off all matrix entries
  Is matrix retained after poweroff? Add ability to clear by default?
"""

import sys
import asyncio
try:
    import serial
    _SERIAL_AVAILABLE = True
except ImportError:
    serial = None
    _SERIAL_AVAILABLE = False
import logging
import math
import time
import warnings
import string
from threading import Lock
from functools import wraps

try:
    import telnetlib3
    _TELNETLIB3_AVAILABLE = True
except ImportError:
    _TELNETLIB3_AVAILABLE = False

testing = 0

from . import __version__

_LOGGER = logging.getLogger(__name__)
if 0:
    import sys
    out_hdlr = logging.StreamHandler(sys.stdout)
    out_hdlr.setFormatter(logging.Formatter('%(asctime)s %(message)s'))
    out_hdlr.setLevel(logging.DEBUG)
    _LOGGER.addHandler(out_hdlr)
    _LOGGER.setLevel(logging.DEBUG)

# Global Constants
XAP800_CMD = "#5"
XAP400_CMD = "#7"
CP880_CMD = "#1"
CP880T_CMD = "#D"
CP880TA_CMD = '#H'
XAP800TYPE = "XAP800"
XAP400TYPE = "XAP400"
CP880TYPE = "CP880"
CP880TTYPE = "CP880T"
CP880TATYPE = "CP880TA"
EOM = "\r"
DEVICE_MAXMICS = "Max Number of Microphones"
matrixGeo = {'XAP800': 12, 'XAP400': 8, 'CP880':12, 'CP880T':12, 'CP880TA':12}
# The command prefix is "#<type><id>", and the type is per MODEL, not per chain:
# an 880T is "#D<id>" while a plain 880 on the same expansion bus is "#1<id>".
# A mixed chain therefore needs a prefix per unit, not one for the connection.
typeCmd = {XAP800TYPE: XAP800_CMD, XAP400TYPE: XAP400_CMD, CP880TYPE: CP880_CMD,
           CP880TTYPE: CP880T_CMD, CP880TATYPE: CP880TA_CMD}
nogainGroups = ('E')

def stereo(func):
    """
    Call as stereo.

    This will take every method that starts with get or set
    and call it twice, the second time incrementing the second argument
    by 1, which should be the channel argument. If the method is a matrix
    method, both the input and output channels (params 1 & 2) will be
    incremented.
    """
    @wraps(func)
    def stereoFunc(*args, **kwargs):
        # trying to find a way to have a method
        # calling another method not do the stereo repeat
        # so if calling an internal func from a stereo func,
        # add the stereo kw arg to call
        # it will be removed before calling underlying func

        if 'stereo' in kwargs.keys():
            _stereo = kwargs['stereo']
            del(kwargs['stereo'])
        else:
            _stereo = 1
        res = func(*args, **kwargs)
        if args[0].stereo and _stereo:  # self.stereo
            _LOGGER.debug("Stereo Command {}:{}".format(func.__name__, args))
            largs = list(args)
            if isinstance(largs[1], str):
                largs[1] = chr(ord(largs[1])+1)
            else:
                largs[1] = largs[1] + 1
            if func.__name__[3:9] == "Matrix":  # do stereo on input and output
                _LOGGER.debug("Matrix Stereo Command {}".format(func.__name__))
                if isinstance(largs[2], str):
                    largs[2] = chr(ord(largs[2])+1)
                else:
                    largs[2] = largs[2] + 1
            res2 = func(*largs, **kwargs)
            if res != res2:
                _LOGGER.debug("Stereo out of sync {} : {}".format(res, res2))
                warnings.warn("Stereo out of sync", RuntimeWarning)
        if res is not None:
            return res
    return stereoFunc


def is_number(s):
    """ Returns True if string is a number. """
    if isinstance(s,str):
        return s.replace('.','',1).replace('-','',1).isdigit()
    else:
        return False

# Guard against log10(0) for a fully muted level, and keep db2linear the
# inverse of linear2db by applying the same offset in both directions.
# (Mute is expressed with setMute, not with a gain value; linear2db(0) still
# clamps to -99 dB rather than returning a defined mute level.)
_GAIN_EPSILON = 0.000001

# How far above a channel's MAXGAIN a requested level may sit before the clamp
# says so. It exists because of _GAIN_EPSILON above: db2linear applies the
# offset, so a channel sitting exactly ON its ceiling does not read back a clean
# 1.0 - it is 1.0000000115 on the 2026.04.22 build and 0.999999 here. A bare
# `> ceiling` test would therefore log an overshoot of 0.00 dB on every startup
# for a channel that is exactly where it was asked to be.
GAIN_CLAMP_TOLERANCE_DB = 0.005

def _clamp_to_ceiling(dbgain, maxdb, channel, group, unitCode):
    """Hold an absolute gain at the channel's MAXGAIN, and say so if it was over.

    MAXGAIN is not enforced by the hardware. The Converge Pro / XAP reference gives
    GAIN's only bound as the internal range (-65..20), documents no interaction
    with MAX, and gives MAX that same range - written to -15.00 with GAIN left at
    -7.50, the unit simply leaves the level above its own stated maximum. So the
    ceiling means whatever software makes it mean, and this is where that happens:
    setPropGain maps a 1.0 level onto MAXGAIN, and without this a caller handing
    it 10.0 writes +20 dB against a 0 dB ceiling without complaint.

    Relative writes go through _resolve_relative, which reads the current level,
    applies the delta and lands here - so they are bounded too.
    """
    over = dbgain - maxdb
    if over <= GAIN_CLAMP_TOLERANCE_DB:
        return dbgain
    _LOGGER.warning(
        "Unit %s %s%s: requested %.2f dB is %.2f dB above its %.2f dB MAXGAIN; "
        "holding at the ceiling", unitCode, group, channel, dbgain, over, maxdb)
    return maxdb


def _relative_target_db(current_db, delta_db, maxdb, channel, group, unitCode):
    """Turn a relative gain request into a bounded absolute one.

    A delta cannot be clamped as a delta. Shrinking it so current + delta lands
    exactly on the ceiling does not help, because XAPCommand retries a command
    after a telnet no-response and a retried RELATIVE write applies its delta a
    second time - current + 2 * delta, back over the ceiling, with nothing said.

    Resolving against the current level and writing absolute is what actually
    bounds it, and it makes the write idempotent, so the retry that caused the
    problem becomes harmless. The cost is one extra round trip to read GAIN, paid
    only by relative writes; nothing in this library emits one by default.

    The trade is that a concurrent writer's change between the read and the write
    is overwritten rather than composed with. The Converge allows a single control
    session, so there is not normally a second writer to lose.
    """
    return _clamp_to_ceiling(current_db + delta_db, maxdb, channel, group, unitCode)


def db2linear(db, maxref=0):
    """Convert a db level to a linear level of 0-1.

    If maxref is provided, the return value is a proportion of maxref
    """
    return max(0.0, 10.0 ** ((float(db) - maxref) / 20.0) - _GAIN_EPSILON)

def linear2db(gain, maxref=0):
    """Convert a linear volume level of 0-1 to db.

    if maxref is provided, then gain parameter provided is used
    as a proportion of maxref. This is to allow the use of the
    maxgain level.
    """
    dbdiff = 20.0 * math.log10(float(gain) + _GAIN_EPSILON)
    return min(max(maxref + dbdiff, -99), 99)

class XAPCommError(Exception):
    """ Communications Error """
    pass

class XAPRespError(Exception):
    """ XAP Responded With Error """
    pass


class TelnetConnection:
    """Synchronous wrapper around telnetlib3 that mimics the pyserial interface.

    Exposes open(), close(), write(), readline(), and reset_input_buffer()
    so it can be used as a drop-in replacement for the pyserial object used
    by XAPX00.  The underlying TCP connection is kept persistent — open() is
    a no-op when already connected, and close() is likewise a no-op.  Call
    disconnect() to tear down the connection explicitly.
    """

    def __init__(self, host, port=23, timeout=5, username=None, password=None):
        if not _TELNETLIB3_AVAILABLE:
            raise ImportError(
                "telnetlib3 is required for telnet connections. "
                "Install it with: pip install telnetlib3"
            )
        self.host = host
        self.port = port
        self.timeout = timeout
        self.username = username
        self.password = password
        self._reader = None
        self._writer = None
        self._loop = asyncio.new_event_loop()

    # ------------------------------------------------------------------
    # Internal async helpers
    # ------------------------------------------------------------------

    def _run(self, coro):
        return self._loop.run_until_complete(coro)

    async def _async_read_until(self, prompt):
        """Read characters until the given prompt string is found."""
        buf = ''
        while True:
            ch = await asyncio.wait_for(self._reader.read(1), timeout=self.timeout)
            if not ch:
                break
            buf += ch
            if buf.endswith(prompt):
                break
        return buf

    async def _async_connect(self):
        reader, writer = await asyncio.wait_for(
            telnetlib3.open_connection(self.host, self.port),
            timeout=self.timeout,
        )
        self._reader = reader
        self._writer = writer

        if self.username is not None:
            _LOGGER.debug("telnet: waiting for login prompt")
            prompt = await self._async_read_until('ser: ')
            _LOGGER.debug("telnet: got login prompt: %r", prompt)
            writer.write(self.username + '\r')
            _LOGGER.debug("telnet: sent username, waiting for password prompt")
            prompt = await self._async_read_until('pass: ')
            _LOGGER.debug("telnet: got password prompt: %r", prompt)
            writer.write((self.password or '') + '\r')
            _LOGGER.debug("telnet: sent password, consuming banner")
            await asyncio.sleep(0.5)
            banner = await asyncio.wait_for(self._reader.read(4096), timeout=1)
            _LOGGER.debug("telnet: post-login banner: %r", banner)

    async def _async_readline(self):
        """Read until \\r (XAP EOM), since the device doesn't send \\n.

        Returns the line as a string (without the \\r), or None on EOF.
        """
        async def read_until_cr():
            buf = []
            while True:
                ch = await self._reader.read(1)
                if not ch:      # EOF
                    return None
                if ch == '\r':
                    break
                if ch != '\n':  # skip bare \n (telnet may send \r\n)
                    buf.append(ch)
            return ''.join(buf)

        return await asyncio.wait_for(read_until_cr(), timeout=self.timeout)

    async def _async_drain(self):
        await self._writer.drain()

    async def _async_drain_input(self):
        try:
            await asyncio.wait_for(self._reader.read(4096), timeout=0.1)
        except asyncio.TimeoutError:
            pass

    # ------------------------------------------------------------------
    # pyserial-compatible interface
    # ------------------------------------------------------------------

    def open(self):
        """Connect if not already connected."""
        if self._writer is not None:
            return
        self._run(self._async_connect())

    def reconnect(self):
        """Tear down any existing connection and re-establish it (with login)."""
        self.disconnect()
        self._run(self._async_connect())

    def close(self):
        """No-op — the telnet connection is kept persistent between commands.

        Call disconnect() to actually tear down the connection.
        """
        pass

    def disconnect(self):
        """Tear down the telnet connection.

        Safe on a connection the peer has already reset: closing a dead writer can
        raise, and a failure here must not stop the next open() from reconnecting.
        """
        writer = self._writer
        self._reader = None
        self._writer = None
        if writer is not None:
            try:
                writer.close()
            except Exception as e:  # noqa: BLE001 - the socket is being discarded anyway
                _LOGGER.debug("telnet: ignoring error closing a dead connection: %s", e)

    def write(self, data: bytes) -> int:
        """Send bytes to the device (decoded to str for telnetlib3)."""
        text = data.decode()
        self._writer.write(text)
        self._run(self._async_drain())
        return len(data)

    def readline(self) -> bytes:
        """Read one line from the device and return it as bytes."""
        line = self._run(self._async_readline())
        if line is None:
            return b''
        if isinstance(line, str):
            return line.encode()
        return line

    def reset_input_buffer(self):
        """Drain any buffered input from the device."""
        self._run(self._async_drain_input())

def parseUnitTypes(unit_types):
    """{unitCode: type} -> {int: type}, rejecting an unknown type up front.

    Keys may be strings, since this usually arrives from a config text field.
    """
    parsed = {}
    for unit, utype in (unit_types or {}).items():
        if utype not in typeCmd:
            raise ValueError("unit_types[%r]: unknown device type %r (one of %s)"
                             % (unit, utype, ", ".join(typeCmd)))
        parsed[int(unit)] = utype
    return parsed


class XAPX00(object):
    """XAPX000 Module."""

    def __init__(self, comPort="/dev/ttyUSB0", baudRate=38400,
                 stereo=0, XAPType=XAP800TYPE,
                 connection_type="serial", telnet_host=None, telnet_port=23,
                 telnet_username="clearone", telnet_password="converge",
                 unit_types=None):
        """Initialize the XAPX00 controller.

        Args:
            comPort: Serial port path (used when connection_type="serial").
            baudRate: Baud rate for serial connection (default 38400).
            stereo: Enable stereo mode (repeats commands for paired channels).
            XAPType: Device type — "XAP800", "XAP400", "CP880", "CP880T" or
                "CP880TA". Sets the command prefix for every unit on the chain
                that unit_types does not name.
            unit_types: Optional {unitCode: type} for a chain of mixed models,
                e.g. {2: "CP880"} for a plain 880 hanging off two 880Ts. A unit
                not listed uses XAPType. Without this a mixed chain is
                unreachable past the first model: "#D2 VER" is never answered
                by a unit that only listens for "#12".
            connection_type: Transport to use — "serial" or "telnet".
            telnet_host: Hostname or IP address (required for connection_type="telnet").
            telnet_port: Telnet port number (default 23).
            telnet_username: Telnet login username (default "clearone").
            telnet_password: Telnet login password (default "converge").
        """
        _LOGGER.info("XAPX00 version: {}".format(__version__))
        self.connection_type = connection_type
        self.stereo       = stereo
        self.XAPType      = XAPType
        self.matrixGeo    = matrixGeo[self.XAPType]
        self.XAPCMD       = typeCmd.get(XAPType, XAP400_CMD)
        self.unit_types   = parseUnitTypes(unit_types)
        self.timeout      = 2
        self.connectionLive = 0
        self.input_range  = range(1, 13)
        self.output_range = range(1, 13)
        self.convertDb    = 1  # translate levels between linear(0-1) and db
        self._lastcall    = time.time()
        self._maxtime     = 60 * 60 * 1  # 1 hour
        self._maxrespdelay = 5
        self._sleeptime   = 0.25
        self.ExpansionChannels = string.ascii_uppercase[string.ascii_uppercase.find('O'):]
        # A-H inclusive: the 880/880T/880TA/8i/SR1212 have eight processing blocks
        # (Converge Pro manual p.157); the 840T has four (A-D). find('H') is H's own
        # index, so the old slice stopped at G and dropped the last block.
        self.ProcessingChannels = string.ascii_uppercase[:string.ascii_uppercase.find('H') + 1]
        self._commlock = Lock()
        self._last_attempt = 0
        self._retry_interval = 10  # seconds between connection attempts when unit is offline
        self._serialconn = None
        self.UID = None
        # MAXGAIN is static per channel — nothing changes it but setMaxGain —
        # so cache it rather than re-fetching a constant on every gain write.
        # Keyed (unitCode, group, channel); cleared on reconnect in case the
        # unit was reconfigured while we were away.
        self._maxgain_cache = {}

        if connection_type == "telnet":
            if telnet_host is None:
                raise ValueError("telnet_host is required when connection_type='telnet'")
            self.telnet_host = telnet_host
            self.telnet_port = telnet_port
            self.telnet_username = telnet_username
            self.telnet_password = telnet_password
            self.get_telnet_connection()
        else:
            if not _SERIAL_AVAILABLE:
                raise ImportError("pyserial is required for serial connections. Install it with: pip install pyserial")
            self.comPort      = comPort
            self.baudRate     = baudRate
            self.byteLength   = serial.EIGHTBITS
            self.stopBits     = serial.STOPBITS_ONE
            self.parity       = serial.PARITY_NONE
            self.get_serial_port()

        self.test_connection()
        _LOGGER.debug("XAPX00 __init__ complete")

    def get_serial_port(self):
        _LOGGER.debug("XAPX00.get_serial_port")
        serialconn = serial.serial_for_url(self.comPort, timeout=self.timeout,
                                           baudrate=self.baudRate,
                                           write_timeout=self.timeout,
                                           do_not_open=True)
        self._serialconn = serialconn

    def get_telnet_connection(self):
        """Create a TelnetConnection and assign it to _serialconn."""
        _LOGGER.debug("XAPX00.get_telnet_connection host=%s port=%s",
                      self.telnet_host, self.telnet_port)
        self._serialconn = TelnetConnection(
            host=self.telnet_host,
            port=self.telnet_port,
            timeout=self.timeout,
            username=self.telnet_username,
            password=self.telnet_password,
        )

    def connect(self, check=False):
        """Open serial port and check connection.
        This method was originally used when a persistent connection was assumed.
        No longer used."""
        _LOGGER.info("connect called, shouldn't be")
        return
        # if self.connected:
        #     return
        # self.serial = self.get_serial_port()
        # if check:
        #     _LOGGER.info("Connecting to XAPX00 at " + str(self.baudRate) +
        #                  " baud...")
        #     # Ensure connectivity by requesting the UID of the first unit
        #     self.serial.reset_input_buffer()
        #     self.serial.write(("%s0 SERECHO 1 %s" % (self.XAPCMD,EOM)).encode())
        #     self.serial.readlines(3) #clear response
        #     uid = self.getUniqueId(0)
        #     _LOGGER.info("Connected, got uniqueID %s", str(uid))
        # self.connected = 1

    def disconnect(self):
        """Disconnect from the device.

        For telnet connections this tears down the TCP connection.
        For serial connections this is a no-op (serial is opened/closed
        per-command and never held open persistently).
        """
        if self.connection_type == "telnet" and self._serialconn is not None:
            _LOGGER.info("disconnect: closing telnet connection")
            self._serialconn.disconnect()
            self.connectionLive = 0
        # if self.connected:
        #     self.serial.close()
        #     self.connected = 0

    def send(self, data):
        """Send the specified data string to the XAP800

        Returns:
            number of bytes sent
        """
        _LOGGER.info("Old style send called")
        return
        # self._commlock.acquire()
        # try:
        #     self._serialconn.open() # = self.get_serial_port()
        #     _LOGGER.debug("Sending: %s", data)
        #     if not testing:
        #         bytessent = self._serialconn.write(data.encode())
        #         return bytessent
        #     else:
        #         return len(data)
        # finally:
        #     if self._serialconn is not None:
        #         self._serialconn.close()
        #     self._commlock.release()

    def readResponse(self, numElements=1): #, serial_conn=None):
        """Get response from unit.

        Args:
        numElements: How many response components to return,
                     starts from end of resposne

        Returns:
            response string from unit
        """
        blank = 0
        while 1:
            resp = self._serialconn.readline().decode()
            _LOGGER.debug("readResponse raw: %r" % resp)
            if 'ERROR' in resp:
                raise XAPRespError(resp)
            if resp.find('#') > -1:
                break
            if resp == '':
                if self.connection_type == 'telnet':
                    blank +=1
                    if blank >2:
                        raise XAPCommError('No Response')
                    else:
                        continue  # blank lines are normal on telnet; timeout handles no-response
                else:
                    raise XAPCommError('No Response')
#                    return None  # serial empty read means no data coming
        respitems = resp.split("#", maxsplit=1)[1].split()
        if numElements == 1:
            return respitems[-1]
        else:
            return respitems[-numElements:]
        
    def unitPrefix(self, unitCode=0):
        """The "#<type>" a command to this unit must start with.

        Per unit, because a chain can mix models and each model answers only
        to its own type character.
        """
        utype = self.unit_types.get(int(unitCode), self.XAPType)
        return typeCmd.get(utype, self.XAPCMD)

    def discoverUnitType(self, unitCode):
        """Find which model a chained unit is, by asking VER under each prefix.

        A unit answers only its own "#<type><id>", so the prefix that gets a
        VER reply is the model. The configured type (or an existing override)
        is tried first, so a correctly described chain costs one command per
        unit; a wrong guess costs one timeout per model tried. The answer is
        remembered in unit_types. Returns the type, or None if nothing on the
        chain answered to that id under any model - off, unplugged from the
        expansion bus, or set to a different id.
        """
        unitCode = int(unitCode)
        first = self.unit_types.get(unitCode, self.XAPType)
        candidates = [first] + [t for t in typeCmd if t != first]
        saved = self.unit_types.get(unitCode)
        for utype in candidates:
            self.unit_types[unitCode] = utype
            try:
                ver = self.getVersion(unitCode=unitCode)
            except (XAPCommError, XAPRespError, OSError) as e:
                _LOGGER.debug("unit %s is not a %s (%s): %s", unitCode, utype,
                              typeCmd[utype], e)
                continue
            if utype != self.XAPType:
                _LOGGER.info("unit %s answers as %s (%s%s), version %s",
                             unitCode, utype, typeCmd[utype], unitCode, ver)
            else:
                # Same as the connection default - no override needed.
                self.unit_types.pop(unitCode, None)
            return utype
        # Restore whatever was configured rather than leaving the last guess.
        if saved is None:
            self.unit_types.pop(unitCode, None)
        else:
            self.unit_types[unitCode] = saved
        _LOGGER.warning("unit %s did not answer VER as any known model (%s); "
                        "is it powered, on the expansion bus, and set to id %s?",
                        unitCode, ", ".join(typeCmd), unitCode)
        return None

    def _drop_telnet(self):
        """Discard a telnet connection that has failed, so the next open() makes a new one.

        TelnetConnection.open() is a no-op while it holds a writer. Before this,
        a connection the unit had reset was kept after the failure, so every later
        command and every test_connection() wrote into the same dead socket and
        failed at once with ECONNRESET - forever, until the integration was
        reloaded. Seen 2026-11-25 to 11-30: ten days of routing failures while the
        unit answered a fresh telnet login immediately.
        """
        if self.connection_type == "telnet" and self._serialconn is not None:
            self._serialconn.disconnect()

    def XAPCommand(self, command, *args, **kwargs):
        """Call command and return value.

        Raises XAPCommError if the unit is unreachable or returns an error.
        """
        self._commlock.acquire()
 #       serialconn = None
        try:
            self._serialconn.open()
            unitCode = kwargs.get('unitCode', 0)
            rtnCount = kwargs.get('rtnCount', 1)
            args = [str(x) for x in args]
            xapstr = "%s%s %s %s %s" % (self.unitPrefix(unitCode), unitCode, command,
                                        " ".join(args), EOM)
            _LOGGER.debug("sending command: {}".format(xapstr))
            try:
                self._serialconn.write(xapstr.encode())
                res = self.readResponse(numElements=rtnCount)
            except (XAPCommError, ConnectionError, EOFError) as e:
                # ConnectionError: the unit reset the TCP connection - typically
                # noticed on the next write, long after it happened. Retrying once on
                # a fresh connection is as safe as the no-response retry, since gain
                # writes go out absolute (see _relative_target_db).
                if self.connection_type == 'telnet':
                    _LOGGER.warning("Telnet connection failed (%s); reconnecting and retrying %s",
                                    e or "no response", command)
                    # The unit may have been reconfigured while we were away.
                    self._maxgain_cache.clear()
                    self._serialconn.reconnect()
                    self._serialconn.write(xapstr.encode())
                    res = self.readResponse(numElements=rtnCount)
                else:
                    raise
            self.connectionLive = 1
            return res
        except XAPRespError as e:
            raise
        except (OSError, TimeoutError, asyncio.TimeoutError, EOFError) as e:
            self.connectionLive = 0
            self._drop_telnet()
            raise XAPCommError("Command {} failed: {}".format(command, e)) from e
        finally:
            if self._serialconn is not None:
                self._serialconn.close()
            self._commlock.release()

    def test_connection(self):
        """Return True if connection works, False if not.

        Applies a backoff so repeated calls don't hammer the port while the
        unit is offline — retries at most once every _retry_interval seconds.
        """
        _LOGGER.debug('test_connection')
        now = time.time()
        if not self.connectionLive and (now - self._last_attempt) < self._retry_interval:
            return False
        self._last_attempt = now

        self._commlock.acquire()
        try:
            if hasattr(self, 'baudRate'):
                _LOGGER.debug("Connecting to XAPX00 at " + str(self.baudRate) + " baud...")
            else:
                _LOGGER.debug("Connecting to XAPX00 via telnet %s:%s...", self.telnet_host, self.telnet_port)
            self._serialconn.open() #will get an exception here if device not present / invalid path
            if hasattr(self, 'comPort'):
                _LOGGER.debug('commport opened: %s' % self.comPort)
            str_to_write= "%s0 UID %s" % (self.XAPCMD, EOM)
            _LOGGER.debug("writing: %s" % str_to_write)
            bytes_written = self._serialconn.write(str_to_write.encode())
            if bytes_written < 1:
                raise XAPCommError('XAPCommError - test_connection: %s written' % bytes_written)                
            resp = self.readResponse()
            _LOGGER.debug('test_connection response: %s' % resp)
            if resp not in (None, ''):
                self.connectionLive = 1
                _LOGGER.debug('connected, UID: %s' % resp)
                if self.UID is None:
                    self.UID = resp
                return True #isinstance(uid, str)
        except (XAPCommError, OSError, TimeoutError, asyncio.TimeoutError, EOFError) as e:
            _LOGGER.debug('Exception in test_connection: %s\n setting conectionLive=False' % e)
            self.connectionLive = 0
            self._drop_telnet()
            return False
        finally:
            if self._serialconn is not None:
                self._serialconn.close()
            self._commlock.release()
    
    def reset(self):
        """Reset connection."""
        warnings.warn("Clearing Serial Connection")
        self._serialconn.reset_input_buffer()

    def getUniqueId(self, unitCode=0):
        """Requests the unique ID of the target XAP800.

        This is a hex value preprogrammed at the factory.

        unitCode - the unit code of the target XAP800
        """
        res = self.XAPCommand("UID", unitCode=unitCode)
        return res
    
    def getVersion(self, unitCode=0):
        """Requests the hardware version of the target XAP.
        """
        res = self.XAPCommand("VER", unitCode=unitCode)
        return res
    
    @stereo
    def setDecayRate(self, channel, decayRate, unitCode=0):
        """Modify the decay rate for the specified XAP800.

        unitCode:   the unit code of the target XAP800
        channel:    1-8
        decayRate:  the rate of decay
                       1 = slow, 2 = medium, 3 = fast
        """
        # Ensure compliance with level boundary conditions
        if decayRate < 1:
            decayRate = 1
        elif decayRate > 3:
            decayRate = 3
        res = self.XAPCommand("DECAY", channel, decayRate, unitCode=unitCode)
        return int(res)


    @stereo
    def getDecayRate(self, channel, unitCode=0):
        """Request the decay rate for the specified XAP800.

        channel: 1-8
        unitCode - the unit code of the target XAP800
        """
        res = self.XAPCommand("DECAY", channel, unitCode=unitCode)
        return int(res)

    @stereo
    def setEchoCanceller(self, channel, isEnabled=True, unitCode=0):
        """Enable/Disable the echo canceller.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        isEnabled - true to enable the channel, false to disable
        """
        if self.XAPType == XAP800TYPE:
            ec = "AEC"
        else:
            ec = "EC"
        res = self.XAPCommand(ec, channel, "1" if isEnabled else "0", unitCode=unitCode)
        return int(res)


    @stereo
    def getEchoCanceller(self, channel, unitCode=0):
        """Enable or disable the echo canceller for the channel-unit.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        isEnabled - true to enable the channel, false to disable
        """
        if self.XAPType == XAP800TYPE:
            ec = "AEC"
        else:
            ec = "EC"
        res = self.XAPCommand(ec, channel, unitCode=unitCode)
        return int(res)

    @stereo
    def getMaxGain(self, channel, group="I", unitCode=0, **kwargs):
        """Get max gain setting for a channel."""
        if group in nogainGroups: #E is expansion, GAIN is set on source unit, so return max
            raise Exception('Gain not available on Expansion Bus')
        key = (unitCode, group, str(channel))
        if key in self._maxgain_cache:
            return self._maxgain_cache[key]
        resp = self.XAPCommand("MAX", channel, group, unitCode=unitCode)
        if is_number(resp):
            maxdb = float(resp)
            self._maxgain_cache[key] = maxdb
            return maxdb
        else:
            raise XAPCommError

    @stereo
    def setMaxGain(self, channel, gain, group="I", unitCode=0):
        """Set max gain setting for a channel."""
        if group in nogainGroups: #E is expansion, GAIN is set on source unit, so return max
            raise Exception('Gain not available on Expansion Bus')
        self._maxgain_cache.pop((unitCode, group, str(channel)), None)
        resp = self.XAPCommand("MAX", channel, group, gain, unitCode=unitCode)
        if is_number(resp):
            self._maxgain_cache[(unitCode, group, str(channel))] = float(resp)
            return resp
        else:
            raise XAPCommError

    @stereo
    def getPropGain(self, channel, group="I", unitCode=0):
        """Get gain level for a channel relative to that channel's maxgain setting

        Returned as linear scale of 0-1, with 1=maxgain
        """
        if group in nogainGroups: #E is expansion, GAIN is set on source unit, so return max
            raise Exception('Gain not available on Expansion Bus')
        maxdb = self.getMaxGain(channel, group=group, unitCode=unitCode,
                                stereo=0)
        resp = self.XAPCommand("GAIN", channel, group, unitCode=unitCode, rtnCount=2)[0]
        if is_number(resp):
            resp = db2linear(resp, maxdb)
            return resp
        else:
            raise XAPCommError("resp={}".format(resp))

    @stereo
    def setPropGain(self, channel, gain, isAbsolute=1, group="I", unitCode=0):
        """Set gain level for a channel relative to that channel's maxgain setting.

        Gain input is on a linear scale of 0-1, with 1=maxgain
        """
        if group in nogainGroups: #E is expansion, GAIN is set on source unit, so return max
            raise Exception('Gain not available on Expansion Bus')
        maxdb = self.getMaxGain(channel, group, unitCode, stereo=0)
        dbgain = linear2db(gain, maxdb)  # if self.convertDb else gain
        if isAbsolute == 1:
            dbgain = _clamp_to_ceiling(dbgain, maxdb, channel, group, unitCode)
        else:
            dbgain = _relative_target_db(
                self._current_gain_db(channel, group, unitCode),
                dbgain, maxdb, channel, group, unitCode)
            isAbsolute = 1
        dbgain = "{0:.4f}".format(dbgain)
        _LOGGER.debug("setPropGain: linear:{}, max:{}, db:{}".format( gain, maxdb, dbgain)) 
        resp = self.XAPCommand("GAIN", channel, group, dbgain, "A" if isAbsolute == 1 else "R",
                               unitCode=unitCode, rtnCount=2)[0] 
        if is_number(resp):
            return db2linear(resp, maxdb)
        else:
            raise XAPCommError

    def _current_gain_db(self, channel, group, unitCode):
        """The channel's GAIN in dB, unconverted.

        getGain applies db2linear when convertDb is set; resolving a relative
        write needs the raw dB, and needs it without the stereo repeat.
        """
        resp = self.XAPCommand("GAIN", channel, group, unitCode=unitCode, rtnCount=2)[0]
        if is_number(resp):
            return float(resp)
        raise XAPCommError

    @stereo
    def getGain(self, channel, group="I", unitCode=0):
        """Get gain level for a channel/group, 0 - 1"""
        if group == 'E': #E is expansion, GAIN is set on source unit, so return max
            raise Exception('Gain not available on Expansion Bus')
        else:
            resp = self.XAPCommand("GAIN", channel, group, unitCode = unitCode,
                                   rtnCount=2)[0]
        if is_number(resp):
            return db2linear(resp) if self.convertDb else resp
        else:
            raise XAPCommError

    @stereo
    def setGain(self, channel, gain, isAbsolute=1, group="I", unitCode=0):
        """Sets the gain on the specified channel for the specified XAP800.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, A-D, 1-2, or * for all)
        channelType - the type of channel (I for input, O for output,
                                           S for subbus)
        gain - the amount of gain to apply, 0 - 1.
        isAbsolute - true if the level specified is an absolute setting,
                     false if it's a relative movement.
        """
        if group in nogainGroups: #E is expansion, GAIN is set on source unit, so return max
            raise Exception('Gain not available on Expansion Bus')
        gain = linear2db(gain) if self.convertDb else gain
        maxdb = self.getMaxGain(channel, group, unitCode, stereo=0)
        if isAbsolute == 1:
            gain = _clamp_to_ceiling(gain, maxdb, channel, group, unitCode)
        else:
            gain = _relative_target_db(
                self._current_gain_db(channel, group, unitCode),
                gain, maxdb, channel, group, unitCode)
            isAbsolute = 1
        gain = "{0:.4f}".format(gain)
        resp = self.XAPCommand("GAIN", channel, group, gain, "A" if isAbsolute == 1 else "R",
                               unitCode=unitCode, rtnCount=2)[0]
        if is_number(resp):
            return db2linear(resp) if self.convertDb else resp
        else:
            raise XAPCommError

    @stereo
    def getLevel(self, channel, group="I", stage="I", unitCode=0):
        """Requests the db level of the target channel on the specified XAP800.

        read-only

        channel - the target channel (1-8, A-D)
        unitCode - the unit code of the target XAP800
        group - the target channel type
        stage - See documentation
        """
        resp = self.XAPCommand("LVL", channel, group, stage, unitCode=unitCode)
        if is_number(resp):
            return float(resp)
        else:
            raise XAPCommError

    def getLabel(self, channel, group, unitCode=0):
        """Retrieve the text label assigned to an inpout or ouput"""
        resp = self.XAPCommand("LABEL", channel, group, unitCode=unitCode)
        return resp
    
    @stereo
    def setMatrixRouting(self, inChannel, outChannel, state=1, inGroup="I",
                         outGroup="O", unitCode=0):
        """Set the routing matrix for the target channel.

        unitCode - the unit code of the target XAP800
        inChannel - the target input channel or group (1-25 see
                    page 64 of the XAP800 manual for
                    details)
        outChannel - the target output channel or group (1-25 see
                    page 64 of the XAP800 manual for
                    details)
        inGroup - input group (I-inlts, M=mics, L=line, ...
        outGroup - otput group (O=all Outputs 1-12, P=processing A-H, ...
        state - 0=off, 1=on (line inputs only), 2=toggle (line only),
               3=Non-Gated (mic only), 4=Gated (mic only), Null=currrent mode
        """
        res = self.XAPCommand("MTRX",inChannel, inGroup,
                   outChannel, outGroup, state, unitCode=unitCode)
        return res

    @stereo
    def getMatrixRouting(self, inChannel, outChannel, inGroup="I",
                         outGroup="O", unitCode=0, **kwargs):
        """Gets the routing matrix for the target channel

        Args:
            unitCode - the unit code of the target XAP800
            inChannel - the target input channel (1-25 see
                    page 64 of the XAP800 manual for
                    details)
            outChannel - a hex value specifying the output mix as a
                 series of bit flags (again, see pg 64).
            inGroup - input group (I-inlts, M=mics, L=line, ...
            outGroup - otput group (O=all Outputs 1-12, P=processing A-H, ...

        Return:
            state: 0=off, 1=on (line inputs only), 2=toggle (line only),
               3=Non-Gated (mic only), 4=Gated (mic only), Null=currrent mode
        """
        resp = self.XAPCommand("MTRX",inChannel, inGroup,
                   outChannel, outGroup, unitCode=unitCode)
        return resp

    def getMatrixRoutingReport(self, unitCode=0):
        """Returns a matrix of levels as a list of lists"""
        routingMatrix = []
        for x in range(0, self.matrixGeo):
            routingMatrix.append([])
            for y in range(0, self.matrixGeo):
                routingMatrix[x].append(self.getMatrixRouting(
                    x + 1, y + 1, unitCode=unitCode, stereo=0))
        return routingMatrix

    @stereo
    def setMatrixLevel(self, inChannel, outChannel, level=0,
                       isAbsolute=1, inGroup="I", outGroup="O", unitCode=0):
        """Sets the matrix level at the crosspoint.

        unitCode:   the unit code of the target XAP800
        inChannel:  the target input channel or group (1-25 see
                    page 64 of the XAP800 manual for
                    details)
        outChannel: the target output channel or group (1-25 see
                    page 64 of the XAP800 manual for
                    details)
        inGroup:  input group (I-inlts, M=mics, L=line, ...
        outGroup: output group (O=all Outputs 1-12, P=processing A-H, ...
        level:    0 - 1
        """
        level = linear2db(level) if self.convertDb else level
        resp = self.XAPCommand("MTRXLVL", inChannel, inGroup,
                   outChannel, outGroup, level, "A" if isAbsolute == 1
                               else "R", unitCode=unitCode, rtnCount=2)[0]

        return db2linear(resp) if self.convertDb else resp

    @stereo
    def getMatrixLevel(self, inChannel, outChannel, inGroup="I",
                       outGroup="O", unitCode=0, **kwargs):
        """
        Gets the matrix level at the crosspoint

        unitCode - the unit code of the target XAP800
        inChannel - the target input channel (1-12 see
                page 64 of the XAP800 manual for
                details)
        outChannel - target output channel, 1-12
        inGroup - input group (I-inlts, M=mics, L=line, ...
        outGroup - otput group (O=all Outputs 1-12, P=processing A-H, ...
        """
        resp = self.XAPCommand("MTRXLVL", inChannel, inGroup,
                   outChannel, outGroup, unitCode=unitCode, rtnCount=2)[0]

        return db2linear(resp) if self.convertDb else resp

    def getMatrixLevelReport(self, unitCode=0):
        """Returns a matrix of levels as a list of lists"""
        levelMatrix = []
        for x in range(0, self.matrixGeo):
            levelMatrix.append([])
            for y in range(0, self.matrixGeo):
                levelMatrix[x].append(self.getMatrixLevel(
                    x + 1, y + 1, unitCode=unitCode, stereo=0))
        return levelMatrix

    @stereo
    def setMute(self, channel, isMuted=1, group="I", unitCode=0):
        """Mutes the target channel on the specified XAP800.

        Args:
        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8 or *, A-D, 1-2)
        group -   I=Input, O=Output, M=Mike, etc
        isMuted - 1 to mute, 0 to unmute, 2 to toggle
        """
        resp = self.XAPCommand("MUTE", channel, group, str(isMuted),
                   unitCode=unitCode)
        return int(resp)

    @stereo
    def getMute(self, channel, group="I", unitCode=0):
        """Mutes the target channel on the specified XAP800.

        Args:
        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8 or *, A-D, 1-2)
        group -   I=Input, O=Output, M=Mike, etc
        Return:
            isMuted - 1=muted, 0=not muted
        """
        resp = self.XAPCommand("MUTE", channel, group, unitCode=unitCode)
        return int(resp)

    @stereo
    def setRamp(self, channel, group, rate, target, unitCode=0):
        """Ramp the gain.

        Ramp gain at the specified rate in db/sec to the target
        or to max / min if target is blank (space).
        """
        resp = self.XAPCommand("Ramp", channel, group, rate, target, unitCode=unitCode)
        return int(resp)

#  below here not tested very much ###
    def setAdaptiveAmbient(self, channel, group="M", isEnabled=1, unitCode=0):
        """Modifies the state of the adaptive ambient for the specified microphone(s).

        Args:
            unitCode - the unit code of the target XAP800
            channel - 1-8 for specific mic channel, or * for all mics
            group:  "M"ike, "O"utput, "I"nput, etc
            isEnabled - 1 to enable, 0 to disable
        """
        resp = self.XAPCommand("AAMB", channel, group, ("1" if isEnabled else "0"), unitCode=unitCode)
        return int(resp)

    def getAdaptiveAmbient(self, channel, group="M", unitCode=0):
        """Requests the state of the adaptive ambient for the specified mic(s).

        unitCode - the unit code of the target XAP800
        channel - 1-8 for specific mic channel, or * for all mics
        """
        resp = self.XAPCommand("AAMB", channel, group, unitCode=unitCode)
        return int(resp)

    def setAutoGainControl(self, channel, isEnabled, group="I", unitCode=0):
        """Modifies the state of the automatic gain control (AGC) for the mic(s).

        unitCode - the unit code of the target XAP800
        channel - 1-8 for specific mic channel, or * for all mics
        isEnabled - true to enable, false to disable
        """
        resp = self.XAPCommand("AGC", channel, group, ("1" if isEnabled else "0"), unitCode=unitCode)
        return bool(resp)

    def getAutoGainControl(self, channel, group="I", unitCode=0):
        """Requests the state of the automatic gain control (AGC) for the mic.

        unitCode - the unit code of the target XAP800
        channel - 1-8 for specific mic channel, or * for all mics
        """
        resp = self.XAPCommand("AGC", channel, group, unitCode=unitCode)
        return bool(resp)
    
    def setAmbientLevel(self, channel, levelInDb, unitCode=0):
        """Sets the fixed ambient level of the specified XAP800.

        This value will only be set if adaptive ambient is disabled.

        Args:
            unitCode - the unit code of the target XAP800
            levelInDb - the ambient level in dB (0 to -70)
        """
        # Ensure compliance with level boundary conditions
        if levelInDb > 0:
            levelInDb = 0
        elif levelInDb < -70:
            levelInDb = -70
        resp = self.XAPCommand("AMBLVL", channel, levelInDb, unitCode=unitCode)
        return float(resp)

    def getAmbientLevel(self, channel, unitCode=0):
        """Requests the fixed ambient level of the specified XAP800.

        Args:
            channel: mic channel 1-9
            unitCode - the unit code of the target XAP800
        """
        resp = self.XAPCommand("AMBLVL", channel, unitCode=unitCode)
        return float(resp)

    def getSetBaudRate(self, baudRate, unitCode=0):
        """Set the baud rate for the RS232 port on the specified XAP800.

        unitCode - the unit code of the target XAP
        baudRate - the baud rate (9600, 19200, or 38400)
        """
        if self.XAPType == XAP400TYPE:
            baudRateCode = {9600: 1, 19200: 2, 38400: 3, " ": " ", "":" "}
            rateBaudCode = {v: k for k, v in baudRateCode.items()}
            baud = baudRateCode.get(baudRate,3)
        else:
            baud = baudRate
        res = self.XAPCommand("BAUD", baud, unitCode=unitCode)
        if self.XAPType == XAP400TYPE:
            res = rateBaudCode.get(res, 0)
        return res

    def setChairmanOverride(self, channel, isEnabled=0, unitCode=0):
        """Modifies the state of the chairman override for the specified microphone(s).

        unitCode - the unit code of the target XAP800
        channel - 1-8 for specific mic channel, or * for all mics
        isEnabled - 0=off, 1=om, 2=toggle
        """
        resp = self.XAPCommand("CHAIRO", channel, "1" if isEnabled else "0", unitCode=unitCode)
        return int(resp)

    def getChairmanOverride(self, channel, unitCode=0):
        """Modifies the state of the chairman override a microphone(s).

        unitCode - the unit code of the target XAP800
        channel - 1-8 for specific mic channel, or * for all mics
        isEnabled - 0=off, 1=om, 2=toggle
        """
        resp = self.XAPCommand("CHAIRO", channel, unitCode=unitCode)
        return int(resp)

    def setPreset(self, preset, state=1, unitCode=0):
        """Run the preset.

        state: 0: state=off
        state: 1: execute preset, set state=on
        state: 2: execute preset, set state=off
        """
        resp = self.XAPCommand("PRESET", preset, state, unitCode=unitCode)
        return int(resp)

    def getPreset(self, preset, unitCode=0):
        """Get the preset state"""
        resp = self.XAPCommand("PRESET", preset, unitCode=unitCode)
        return int(resp)

    def usePreset(self, preset, unitCode=0):
        """Cause the XAP800 to swap its settings for the given preset.

        Args:
            unitCode - the unit code of the target XAP800
            preset - the preset to switch to (1-6)
        """
        resp = self.XAPCommand("PRESET", preset, unitCode=unitCode)
        return int(resp)

    def getEchoReturnLoss(self, channel, unitCode=0):
        """Request the status of the echo return loss.

        unitCode - the unit code of the target XAP800
        channel - the target channel
        """
        resp = self.XAPCommand("ERL", channel, unitCode=unitCode)
        return int(resp)

    def getEchoReturnLossEnhancement(self, channel, unitCode=0):
        """Request the status of the echo return loss enhancement.

        unitCode - the unit code of the target XAP800
        channel - the target channel
        """
        resp = self.XAPCommand("ERLE", channel, unitCode=unitCode)
        return int(resp)

    def enableEqualizer(self, channel, isEnabled=True, unitCode=0):
        """Enable or disable the equalizer for channel-unit.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        isEnabled - true to enable the channel, false to disable
        """
        resp = self.XAPCommand("EQ", channel, "1" if isEnabled else "0", unitCode=unitCode)
        return bool(resp)

    def setDefaultMeter(self, channel, isInput, unitCode=0):
        """Modify the default meter.

        unitCode - the unit code of the target XAP800
        channel - the input or output to set as the meter
                  (1-8 or A-D)
        isInput - true if the channel is an input, false
                  if the channel is an output.
        """
        self.send(XAP800_CMD + unitCode + " DFLTM " + channel + " " +
                  ("I" if isInput else "O") + EOM)
        return int(self.readResponse())

    def getDefaultMeter(self, unitCode=0):
        """Request the default meter.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " DFLTM " + EOM)
        return int(self.readResponse())

    def toggleEqualizer(self, channel, unitCode=0):
        """Toggle the equalizer for the specified channel-unit.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " EQ " + channel + " 2" + EOM)
        return int(self.readResponse())

    def requestEqualizer(self, channel, unitCode=0):
        """Request the status of the equalizer for channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " EQ " + channel + EOM)
        return int(self.readResponse())

    def enableHardwareFlowControl(self, isEnabled=True, unitCode=0):
        """Enables or disables hardware flow control for the specified XAP800.

        unitCode - the unit code of the target XAP800
        isEnabled - true to enable the channel, false to disable
        """
        self.send(XAP800_CMD + unitCode + " FLOW " +
                  ("1" if isEnabled else "0") + EOM)
        return int(self.readResponse())

    def requestHardwareFlowControl(self, unitCode=0):
        """Request the status of the hardware flow control for the specified XAP800.

        unitCode - the unit code of the target XAP800
        isEnabled - true to enable the channel, false to disable
        """
        self.send(XAP800_CMD + unitCode + " FLOW " + EOM)
        return int(self.readResponse())

    def enableFirstMicPriorityMode(self, isEnabled=True, unitCode=0):
        """Enable or disable first microphone priority mode.

        unitCode - the unit code of the target XAP800
        isEnabled - true to enable the channel, false to disable
        """
        self.send(XAP800_CMD + unitCode + " FMP " +
                  ("1" if isEnabled else "0") + EOM)
        return int(self.readResponse())

    def requestFirstMicPriorityMode(self, unitCode=0):
        """Request the first microphone priority mode.

        unitCode - the unit code of the target XAP800
        isEnabled - true to enable the channel, false to disable
        """
        self.send(XAP800_CMD + unitCode + " FMP " + EOM)
        return int(self.readResponse())

    def setFrontPanelPasscode(self, passcode, unitCode=0):
        """Set the front panel passcode for the specified XAP800.

        unitCode - the unit code of the target XAP800
        passcode - the passcode to use for the front panel
        """
        self.send(XAP800_CMD + unitCode + " FPP " + passcode + EOM)
        return int(self.readResponse())

    def requestFrontPanelPasscode(self, unitCode=0):
        """Request the front panel passcode for the specified XAP800.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " FPP " + EOM)
        return int(self.readResponse())

    def requestGate(self, unitCode):
        """Request the gating status for the specified XAP800.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " GATE " + EOM)
        return int(self.readResponse())

    def setGatingMode(self, channel, mode, unitCode=0):
        """Set the gating mode on the specified channel for the specified XAP800.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        mode - the gating mode
               1 = AUTO
               2 = MANUAL ON
               3 = MANUAL OFF
               4 = OVERRIDE ON
               5 = OVERRIDE OFF
        """
        self.send(XAP800_CMD + unitCode + " GMODE " + channel + " " +
                  mode + EOM)
        return int(self.readResponse())

    def requestGatingMode(self, channel, unitCode=0):
        """Request the gating mode on the specified channel for the specified XAP800.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " GMODE " + channel + EOM)
        return int(self.readResponse())

    def setGateRatio(self, gateRatioInDb, unitCode=0):
        """Set the gating ratio for the specified XAP800.

        The ratio is limited to 0-50 values outside the boundary
        will be anchored to the boundaries.

        unitCode - the unit code of the target XAP800
        gateRatioInDb - the gating ratio in dB (0-50)
        """
        # Ensure compliance with level boundary conditions
        if gateRatioInDb < 0:
            gateRatioInDb = 0
        elif gateRatioInDb > 50:
            gateRatioInDb = 50
        self.send(XAP800_CMD + unitCode + " GRATIO " + " " +
                  gateRatioInDb + EOM)
        return float(self.readResponse())

    def requestGateRatio(self, unitCode=0):
        """Request the gating ratio for the specified XAP800.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " GRATIO" + EOM)
        return float(self.readResponse())

    def setHoldTime(self, holdTimeInMs, unitCode=0):
        """Set the hold time for the specified XAP800.

        The value is limited to 100-8000 values outside the boundary
        will be anchored to the boundaries.

        unitCode - the unit code of the target XAP800
        holdTimeInMs - the hold time in milliseconds (100-8000)
        """
        # Ensure compliance with level boundary conditions
        holdTimeInMs  = max(min(holdTimeInMs, 8000), 100)
        self.send(XAP800_CMD + unitCode + " HOLD " + holdTimeInMs + EOM)
        return int(self.readResponse())

    def setFrontPanelLock(self, isLocked=True, unitCode=0):
        """Lock or unlock the front panel of the specifid XAP800

        unitCode - the unit code of the target XAP800
        isLocked - true to lock, false to unlock
        """
        self.send(XAP800_CMD + unitCode + " LFP " +
                  ("1" if isLocked else "0") + EOM)
        return bool(self.readResponse())

    def toggleFrontPanelLock(self, unitCode=0):
        """Toggles the front panel lock of the specified XAP800

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " LFP 2" + EOM)
        return int(self.readResponse())

    def requestFrontPanelLock(self, unitCode):
        """
        Requests the front panel lock status of the specified XAP800

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " LFP" + EOM)
        return int(self.readResponse())

    def setLastMicOnMode(self, mode, unitCode=0):
        """Set the last microphone on mode of the specified XAP800

        unitCode - the unit code of the target XAP800
        mode - the last mic on mode
                                 0 = OFF
                                 1 = Microphone #1
                                 2 = Last Microphone On
        """
        self.send(XAP800_CMD + unitCode + " LMO " + mode + EOM)
        return int(self.readResponse())

    def requestLastMicOnMode(self, unitCode=0):
        """Request the last microphone on mode of the specified XAP800

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " LMO" + EOM)
        return int(self.readResponse())

    def setMasterMode(self, mode, unitCode=0):
        """Set the master mode of the specified XAP800.

        unitCode - the unit code of the target XAP800
        mode - the master mode
                                 1 = Master Single
                                 2 = Dual Mixer
                                 3 = Slave
                                 4 = Master Linked
        """
        self.send(XAP800_CMD + unitCode + " MASTER " + mode + EOM)
        return int(self.readResponse())

    def requestMasterMode(self, unitCode=0):
        """Request the master mode of the specified XAP800.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " MASTER " + EOM)
        return int(self.readResponse())

    def enableModemMode(self, unitCode, isEnabled=True):
        """Enable or disable the modem mode of the specified XAP800

        unitCode - the unit code of the target XAP800
        isEnabled - true to enable, false to disable
        """
        self.send(XAP800_CMD + unitCode + " MDMODE " +
                  ("1" if isEnabled else "0") + EOM)
        return bool(self.readResponse())

    def setMicEqualizerAdjustment(self, unitCode, channel, band, eqValue):
        """Set the microphone equalizer adjustment of the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        band - H=High, M=Medium, L=Low
        eqValue - the eq value (-12 to 12)
        """
        self.send(XAP800_CMD + unitCode + " MEQ " + channel + " " + band +
                  " " + eqValue + EOM)
        return float(self.readResponse())

    def requestMicEqualizerAdjustment(self, channel, band, unitCode=0):
        """Requests the microphone equalizer adjustment of the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        band - H=High, M=Medium, L=Low
        """
        self.send(XAP800_CMD + unitCode + " MEQ " + channel + " " + band + EOM)
        return float(self.readResponse())

    def enableMicHighPassFilter(self, channel, isEnabled=True, unitCode=0):
        """Enable or disables the microphone high pass filter of the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        isEnabled - true to enable, false to disable
        """
        self.send(XAP800_CMD + unitCode + " MHP " + channel + " " +
                  ("1" if isEnabled else "0") + EOM)
        return bool(self.readResponse())

    def requestMicHighPassFilter(self, channel, unitCode=0):
        """Request the microphone high pass filter of the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " MHP " + channel + " " + EOM)
        return bool(self.readResponse())

    def setModemInitString(self, initString, unitCode=0):
        """Set the modem initialization string of the specified XAP800.

        unitCode - the unit code of the target XAP800
        initString - the string to use when initializing the modem
        """
        self.send(XAP800_CMD + unitCode + " MINIT " + initString + EOM)
        return self.readResponse()

    def setMicInputGain(self, unitCode, channel, gain):
        """Set the microphone input gain for the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        gain - the gain value to use
                                 1 = 55dB
                                 2 = 25dB
                                 3 = 0dB (line level)
        """
        self.send(XAP800_CMD + unitCode + " MLINE " + channel +
                  " " + gain + EOM)
        return float(self.readResponse())

    def requestMicInputGain(self, channel, unitCode=0):
        """Request the microphone input gain for the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " MLINE " + channel + EOM)
        return float(self.readResponse())

    def setMaxActiveMics(self, maxMics, unitCode=0):
        """Set the maxmimum number of active microphones.

        unitCode - the unit code of the target XAP800
        maxMics - the maximum number of mics that will be active
              at the same time (1-8, or 0 for no limit)

        """
        if maxMics < 0:
            maxMics = 0
        elif maxMics > 8:
            maxMics = 8
        self.send(XAP800_CMD + unitCode + " MMAX " + maxMics + EOM)
        return int(self.readResponse())

    def requestMaxActiveMics(self, unitCode=0):
        """Request the maxmimum number of active microphones

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " MMAX" + EOM)
        return int(self.readResponse())

    def setModemModePassword(self, modemPassword, unitCode=0):
        """Set the modem password for the specified XAP800.

        unitCode - the unit code of the target XAP800
        modemPassword - the modem password
        """
        self.send(XAP800_CMD + unitCode + " MPASS " + modemPassword + EOM)
        return self.readResponse()

    def setMicEchoCancellerReference(self, channel, ecRef, unitCode=0):
        """Set the microphone echo canceller reference channel

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        ecRef - the reference channel
                1 = EC Ref 1
                2 = EC Ref 2
        """
        self.send(XAP800_CMD + unitCode + " MREF " + channel +
                  " " + ecRef + EOM)
        return int(self.readResponse())

    def requestMicEchoCancellerReference(self, channel, unitCode=0):
        """Request the microphone echo canceller reference channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " MREF " + channel + EOM)
        return int(self.readResponse())

    def setNonlinearProcessingMode(self, channel, nlpMode, unitCode=0):
        """Set the nonlinear processing (NLP) mode of the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        nlpMode - the NLP mode to use
            0 = OFF
            1 = Soft
            2 = Medium
            3 = Aggressive
        """
        self.send(XAP800_CMD + unitCode + " NLP " + channel + " " +
                  nlpMode + EOM)
        return int(self.readResponse())

    def requestNonlinearProcessingMode(self, channel, unitCode=0):
        """Request the nonlinear processing (NLP) mode of the channel-unit.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " NLP " + channel + EOM)
        return int(self.readResponse())

    def enableNumberOpenMicsAttenuation(self, channel, isEnabled=True,
                                        unitCode=0):
        """Enable or disable NOM attenuation for the target channel-unit.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        isEnabled - true to enable NOM, false to disable
        """
        self.send(XAP800_CMD + unitCode + " NOM " + channel + " " +
                  ("1" if isEnabled else "0") + EOM)
        return bool(self.readResponse())

    def requestNumberOpenMicsAttenuation(self, channel, unitCode=0):
        """Request the NOM attenuation for the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " NOM " + channel + EOM)
        return float(self.readResponse())

    def setOffAttenuation(self, attenuation, unitCode=0):
        """Set the off attenuation for the specified XAP800.

        The value is limited to 0-50 values outside the boundary
        will be anchored to the boundaries.

        unitCode - the unit code of the target XAP800
        attenuation - the attenuation in dB (0-50)
        """
        if attenuation < 0:
            attenuation = 0
        elif attenuation > 50:
            attenuation = 50
        self.send(XAP800_CMD + unitCode + " OFFA " + attenuation + EOM)
        return int(self.readResponse())

    def requestOffAttenuation(self, unitCode=0):
        """Request the off attenuation for the specified XAP800.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " OFFA" + EOM)
        return int(self.readResponse())

    def enablePaAdaptiveMode(self, isEnabled=True, unitCode=0):
        """Enable or disable PA adaptive mode.

        unitCode - the unit code of the target XAP800
        isEnabled - true to enable, false to disable
        """
        self.send(XAP800_CMD + unitCode + " PAA " +
                  ("1" if isEnabled else "0") + EOM)
        return bool(self.readResponse())

    def requestPaAdaptiveMode(self, unitCode=0):
        """Request the PA adaptive mode.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " PAA" + EOM)
        return self.readResponse()

    def setControlPinCommand(self, pinLocation, command, unitCode=0):
        """Specifies the command to be executed when the GPIO pin/control occurs.

        unitCode - the unit code of the target XAP800
        pinLocation - the pin location (see pg 67 of the
                  XAP800 manual for specifications)
        command - the command to execute (any of LFP,
                                    PRESET, MUTE, GAIN, AGC, EQ, GMODE,
                                          or CHAIRO)
        """
        self.send(XAP800_CMD + unitCode + " PCMD " + pinLocation +
                  " " + command + EOM)
        return self.readResponse()

    def clearControlPinCommand(self, pinLocation, unitCode=0):
        """Clear any commands set for the the GPIO pin/control specified.

        unitCode - the unit code of the target XAP800
        pinLocation - the pin location (see pg 67 of the
                  XAP800 manual for specifications)
        """
        self.setControlPinCommand(unitCode, pinLocation, "CLEAR")
        return int(self.readResponse())

    def requestControlPinCommand(self, pinLocation, unitCode=0):
        """Request the command to be executed when the GPIO pin/control occurs.

        unitCode - the unit code of the target XAP800
        pinLocation - the pin location (see pg 67 of the
                  XAP800 manual for specifications)
        """
        self.send(XAP800_CMD + unitCode + " PCMD " + pinLocation + EOM)
        return self.readResponse()

    def setStatusPinCommand(self, pinLocation, command, unitCode=0):
        """Specifie the command to be executed when the GPIO pin/status occurs.

        unitCode - the unit code of the target XAP800
        pinLocation - the pin location (see pg 67 of the
                  XAP800 manual for specifications)
        command - the command to execute (any of LFP,
                                    PRESET, MUTE, GAIN, AGC, EQ, GMODE,
                                          or CHAIRO)
        """
        self.send(XAP800_CMD + unitCode + " PEVNT " + pinLocation + " " +
                  command + EOM)
        return self.readResponse()

    def clearStatusPinCommand(self, pinLocation, unitCode=0):
        """Clear any commands set for the GPIO pin/status specified.

        unitCode - the unit code of the target XAP800
        pinLocation - the pin location (see pg 67 of the
                  XAP800 manual for specifications)
        """
        self.setStatusPinCommand(unitCode, pinLocation, "CLEAR")
        return int(self.readResponse())

    def requestStatusPinCommand(self, pinLocation, unitCode=0):
        """Request the command to be executed when the GPIO pin/status occurs.

        unitCode - the unit code of the target XAP800
        pinLocation - the pin location (see pg 67 of the
                  XAP800 manual for specifications)
        """
        self.send(XAP800_CMD + unitCode + " PEVNT " + pinLocation + EOM)
        return self.readResponse()

    def enablePhantomPower(self, channel, isEnabled=True, unitCode=0):
        """Enable or disable phantom power for the target channel.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        isEnabled - true to enable, false to disable
        """
        self.send(XAP800_CMD + unitCode + " PP " + channel +
                  ("1" if isEnabled else "0") + EOM)
        return bool(self.readResponse())

    def requestPhantomPower(self, channel, unitCode=0):
        """Request the enable status of phantom power.

        unitCode - the unit code of the target XAP800
        channel - the target channel (1-8, or * for all)
        """
        self.send(XAP800_CMD + unitCode + " PP " + channel + EOM)
        return bool(self.readResponse())

    def setMicEchoCancellerReferenceOutput(self, ecRef, output, unitCode=0):
        """Set the microphone echo canceller reference output

        unitCode - the unit code of the target XAP800
        ecRef - the desired reference channel
                                  1 = EC Ref 1
                                  2 = EC Ref 2
                                  3 = G-Link EC Ref bus
        output - the output channel to reference
        (1-8, A-D, E to select G-Link Ref Bus, or F
              to select NONE)
        """
        self.send(XAP800_CMD + unitCode + " REFSEL " + ecRef + " " +
                  output + EOM)
        return self.readResponse()

    def requestMicEchoCancellerReferenceOutput(self, ecRef, unitCode=0):
        """Request the microphone echo canceller reference output.

        unitCode - the unit code of the target XAP800
        ecRef - the desired reference channel
                                  1 = EC Ref 1
                                  2 = EC Ref 2
                                  3 = G-Link EC Ref bus
        """
        self.send(XAP800_CMD + unitCode + " REFSEL " + ecRef + EOM)
        return int(self.readResponse())

    def setScreenTimeout(self, timeInMinutes, unitCode=0):
        """Sets the screen timeout in minutes.

        The value is limited to 0-50 values outside the boundary
        will be anchored to the boundaries.

        unitCode - the unit code of the target XAP800
        timeInMinutes - the timeout value in minutes (1-15, or 0 to disable)
        """
        if timeInMinutes < 0:
            timeInMinutes = 0
        elif timeInMinutes > 15:
            timeInMinutes = 15
        self.send(XAP800_CMD + unitCode + " TOUT " + timeInMinutes + EOM)
        return int(self.readResponse())

    def requestScreenTimeout(self, unitCode=0):
        """Request the screen timeout in minutes.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " TOUT" + EOM)
        return int(self.readResponse())

    def requestVersion(self, unitCode=0):
        """Request the firmware version of the target XAP800.

        unitCode - the unit code of the target XAP800
        """
        self.send(XAP800_CMD + unitCode + " VER" + EOM)
        return self.readResponse()

    errorDefs = {"ERROR 1": "Out of Memory",
                 "ERROR 2": "Could not extract a command from\
                 the string received",
                 "ERROR 3": "Unknown Command",
                 "ERROR 4": "N/A - reserved for later use",
                 "ERROR 5": "Invalid parameter",
                 "ERROR 6": "Unrecognized command",
                 "default": "Unknown error - no description found"
                 }

    def getHumanErrorDescription(self, errorMsg):
        """Translates ERROR replies from the XAP800 into a human-readable description of the problem."""
        return self.errorDefs.get(errorMsg, "Unknown Error")
