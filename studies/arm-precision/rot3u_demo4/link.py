"""Serial link to servo_bridge.ino (115200 baud, text lines).

    link = BridgeLink(SerialTransport("COM3"), log_path="logs/session.csv")
    link.connect()                 # opening the port resets the Mega: waits for its HELLO line
    link.cmd("ON 0 1500")          # tagged command, waits for DONE, returns Result(ok, lines)
    link.targets([1520, None, None, 1010, None, None])   # fire and forget (used by the tracker)
    link.state                     # newest ST line (STREAM ms makes the sketch send them)
    link.stop()                    # X: stop and hold

Close the Arduino Serial Monitor first: only one program can hold the port.
Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import atexit, collections, os, threading, time
from dataclasses import dataclass, field

DEFAULT_PORT = "COM3"
NUM_CH = 6


@dataclass
class State:
    t_ms: int
    pos: list            # commanded pulse now, per channel (us)
    tgt: list            # target pulse, per channel (us)
    active: int          # bit c = 1: channel c is holding a pulse
    moving: bool
    t_host: float = 0.0  # host clock when the line arrived

    def is_on(self, c: int) -> bool:
        return bool(self.active >> c & 1)


@dataclass
class Result:
    ok: bool
    lines: list = field(default_factory=list)
    timeout: bool = False


def parse_state(line: str, t_host: float = 0.0):
    f = line.strip().split(",")
    if len(f) != 16 or f[0] != "ST":
        return None
    try:
        v = [int(x) for x in f[1:]]
    except ValueError:
        return None
    return State(v[0], v[1:7], v[7:13], v[13], bool(v[14]), t_host)


_OPEN_PORTS = {}           # "COM3" -> the SerialTransport that holds it, in this Python process


def open_ports():
    """{port: SerialTransport} for every serial port this Python process has open now."""
    return {k: t for k, t in list(_OPEN_PORTS.items()) if t.is_open()}


def release_all(say=print):
    """Close every serial port this Python process opened (any cell, any object). The arm keeps holding."""
    for k, t in list(_OPEN_PORTS.items()):
        t.close()
        say(f"closed {k}")
    _OPEN_PORTS.clear()


atexit.register(release_all, say=lambda s: None)


def _port_list():
    try:
        import serial.tools.list_ports
        return [f"{p.device} ({p.description})" for p in serial.tools.list_ports.comports()]
    except Exception:                                   # noqa: BLE001
        return []


class WriteStalled(ConnectionError):
    """The port is open but the board is not taking data."""


class SerialTransport:
    """A USB serial port (pyserial). Opening it resets the Mega (DTR); the arm keeps holding.

    The port's timeout is set once, when it opens. Changing it later makes pyserial rewrite the port
    settings, which on Windows can pulse DTR and keep resetting the board (same code as rot3u_host)."""

    def __init__(self, port: str = DEFAULT_PORT, baud: int = 115200):
        import serial                                   # pyserial
        self.port, self.ser = str(port), None
        key = self.port.upper()
        old = _OPEN_PORTS.get(key)
        if old is not None:                             # an earlier cell's link still holds it: release it first
            print(f"closing {port}, still open from an earlier cell")
            old.close()
        try:
            self.ser = serial.Serial(port, baud, timeout=0.05, write_timeout=2)
        except serial.SerialException as e:
            text = str(e)
            if "denied" in text.lower() or "PermissionError" in text or "busy" in text.lower():
                why = (f"another program has {port} open (the Arduino IDE's Serial Monitor or upload, another notebook "
                       "kernel, the servo tester). This Python kernel does not hold it. Close that program and run the cell again")
            elif "FileNotFound" in text or "cannot find" in text.lower() or "No such file" in text:
                why = (f"there is no {port} now. Ports now: {_port_list() or 'none'}. Check the USB cable (try a port "
                       "on the laptop, not the hub), set PORT in 0.1, run 0.1 and 0.2")
            else:
                why = f"ports now: {_port_list() or 'none'}"
            raise ConnectionError(f"could not open {port}: {why}. ({text})") from None
        _OPEN_PORTS[key] = self
        self._buf = b""

    def is_open(self):
        return self.ser is not None and self.ser.is_open

    def write_line(self, s: str):
        import serial
        try:
            self.ser.write((s + "\n").encode("ascii", "replace"))
        except serial.SerialTimeoutException:
            raise WriteStalled(f"{self.port} did not take '{s}' within 2 s: the board's USB side is not accepting data "
                               "(it answers nothing while that lasts). Run S.reset() and connect again; if it stays, "
                               "replug the board in a port on the computer itself") from None

    def wait_writable(self, timeout: float = 20.0, pause: float = 0.3):
        """Wait until the board takes data. On some computers the board's USB side refuses data for a few seconds
        after the port opens (seen on Tico's laptop 2026-12-07: lines written 2.5 s after opening timed out, at
        5.5 s they went through). An empty line is tried until one is taken; to the sketch an empty line means
        "stop", which changes nothing at connect. Returns (seconds waited, refused tries)."""
        import serial
        t0, n = time.monotonic(), 0
        while True:
            try:
                self.ser.write(b"\n")
                return time.monotonic() - t0, n
            except serial.SerialTimeoutException:
                n += 1
                try:
                    self.ser.reset_output_buffer()
                except Exception:                           # noqa: BLE001
                    pass
                if time.monotonic() - t0 > timeout:
                    raise WriteStalled(f"{self.port} opened and the board's messages arrive, but it took no data for "
                                       f"{timeout:.0f} s. Not the sketch (the board's USB chip passes data on whatever the "
                                       "sketch does): replug the board in a port on the computer itself (not a hub), try "
                                       "another cable, restart Windows") from None
                time.sleep(pause)

    def read_line(self, timeout: float = 0.05):
        """One complete line, or None if none arrived within the timeout."""
        end = time.monotonic() + timeout
        while True:
            if b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                line = line.decode("ascii", "replace").strip()
                if line:
                    return line
                continue
            chunk = self.ser.read(self.ser.in_waiting or 1)
            if chunk:
                self._buf += chunk
            elif time.monotonic() >= end:
                return None

    def close(self):
        """Release the port. Safe to call again."""
        try:
            if self.ser is not None:
                self.ser.close()
        except Exception:                               # noqa: BLE001
            pass
        if _OPEN_PORTS.get(self.port.upper()) is self:
            del _OPEN_PORTS[self.port.upper()]


class BridgeLink:
    """threaded=True (normal use): a background thread reads the port. threaded=False (simulated time,
    tests): nothing runs in the background; cmd() and poll() read what the transport has ready."""

    def __init__(self, transport, log_path=None, clock=time.perf_counter, threaded=True):
        self.tr = transport
        self.clock = clock
        self.threaded = threaded
        self.hello = None
        self.state = None
        self.errors = []
        self.text = collections.deque(maxlen=400)       # human "# ..." lines, newest last
        self.connected = False
        self._id = 0
        self._wlock = threading.Lock()
        self._pending = {}                              # id -> [event, ok, lines]
        self._collect = None
        self._stop = False
        self._thread = None
        self._log = None
        if log_path:
            os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
            self._log = open(log_path, "w", buffering=1)
            self._log.write("t_host_s,dir,line\n")
        self._t0 = self.clock()

    # ---- plumbing
    def _logline(self, d, s):
        if self._log:
            self._log.write(f"{self.clock() - self._t0:.4f},{d},{s}\n")

    def _write(self, s: str):
        with self._wlock:
            self.tr.write_line(s)
            self._logline("TX", s)

    def _handle(self, line: str):
        self._logline("RX", line)
        if line.startswith("ST,"):
            st = parse_state(line, self.clock())
            if st:
                self.state = st
            return
        if line.startswith("HELLO,"):
            self.hello = line.split(",")
            return
        if line.startswith("ACK,"):
            return
        if line.startswith("DONE,"):
            f = line.split(",")
            p = self._pending.get(int(f[1])) if len(f) >= 3 and f[1].isdigit() else None
            if p:
                p[1] = (f[2] == "OK")
                p[0].set()
            return
        if line.startswith("ERR,"):
            self.errors.append(line)
        self.text.append(line)
        for p in list(self._pending.values()):          # text between ACK and DONE belongs to the command
            p[2].append(line)

    def poll(self, timeout: float = 0.0) -> int:
        """Read and handle every line that is ready. Returns the number of lines."""
        n = 0
        while True:
            line = self.tr.read_line(timeout if n == 0 else 0.0)
            if line is None:
                return n
            self._handle(line)
            n += 1

    def _reader(self):
        while not self._stop:
            try:
                line = self.tr.read_line(0.05)
            except Exception as e:                      # cable pulled, port closed
                self.connected = False
                self.errors.append(f"link lost: {e}")
                return
            if line is not None:
                try:
                    self._handle(line)
                except Exception as e:                  # a damaged line must not end the reader
                    self.errors.append(f"bad line {line!r}: {e}")

    # ---- public
    def connect(self, timeout: float = 14.0, quiet: float = 6.0):
        """Wait for the sketch's HELLO (the Mega resets when the port opens; its bootloader takes ~2 s), then until
        the board takes data. Nothing is written for the first `quiet` seconds: bytes that arrive while the
        bootloader runs keep the Mega in it (2026-12-07: a board written to from the start took 13 s to boot)."""
        if self.threaded and self._thread is None:
            self._thread = threading.Thread(target=self._reader, daemon=True)
            self._thread.start()
        t_end = self.clock() + timeout
        asked = self.clock() + quiet
        while self.hello is None:
            if not self.threaded:
                if self.poll(0.05) == 0 and self.clock() > t_end:
                    break
            else:
                time.sleep(0.05)
            if self.hello is None and self.clock() > asked:   # no reset happened: ask
                try:
                    self._write("HELLO")
                except WriteStalled:
                    pass
                asked = self.clock() + 1.5
            if self.clock() > t_end:
                break
        if self.hello is None:
            raise ConnectionError("no HELLO from the sketch. Is servo_bridge uploaded, the port right, and the "
                                  "Serial Monitor closed? Last lines: " + " | ".join(list(self.text)[-5:]))
        if self.hello[1] != "servo_bridge":
            raise ConnectionError(f"the board runs '{self.hello[1]}', not servo_bridge: upload servo_bridge.ino")
        self.write_wait_s = 0.0
        if hasattr(self.tr, "wait_writable"):
            self.write_wait_s, _ = self.tr.wait_writable()
        self.connected = True
        return self.hello

    def cmd(self, text: str, timeout: float = 2.0) -> Result:
        """Send a tagged command and wait for its DONE."""
        self._id = self._id % 60000 + 1
        i = self._id
        p = [threading.Event(), False, []]
        self._pending[i] = p
        self._write(f"@{i} {text}")
        if self.threaded:
            got = p[0].wait(timeout)
        else:
            t_end = self.clock() + timeout
            got = False
            while True:
                self.poll(0.0)
                if p[0].is_set():
                    got = True
                    break
                if self.clock() > t_end:
                    break
                self.poll(0.02)
        self._pending.pop(i, None)
        return Result(p[1] if got else False, p[2], timeout=not got)

    def send(self, text: str):
        """Send without waiting for the reply (the tracker's targets)."""
        self._id = self._id % 60000 + 1
        self._write(f"@{self._id} {text}")

    @staticmethod
    def targets_text(us) -> str:
        return "T " + " ".join("-" if u is None else f"{u:.1f}" for u in us)

    def targets(self, us):
        self.send(self.targets_text(us))

    def stop(self):
        self._write("X")

    def get_state(self, timeout: float = 1.0) -> State:
        """Ask for a fresh state line."""
        r = self.cmd("ST", timeout)
        if self.state is None or r.timeout:
            raise TimeoutError("no state line from the sketch")
        return self.state

    def alive(self):
        """True while the port is open and (threaded) the reader runs: False after a cable pull or close()."""
        if self._stop:
            return False
        if self.threaded and self._thread is not None and not self._thread.is_alive():
            return False
        is_open = getattr(self.tr, "is_open", None)
        return is_open() if callable(is_open) else True

    def close(self):
        """Stop the reader and release the port. Safe to call again; the arm keeps holding."""
        self._stop = True
        try:
            if self._thread and self._thread is not threading.current_thread():
                self._thread.join(0.5)
        finally:
            self.tr.close()
            self.connected = False
            if self._log:
                self._log.close()
                self._log = None
