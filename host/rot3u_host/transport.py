"""Byte transports: the real serial port, the PC simulation of a sketch, or a canned script."""
import os
import queue
import subprocess
import threading
import time
from pathlib import Path


class Transport:
    """open(); close(); write_line(str); read_line(timeout) -> str or None (None = nothing yet).
    read_line raises EOFError when the other end is gone."""
    name = "transport"

    def open(self): ...
    def close(self): ...
    def write_line(self, line: str): ...
    def read_line(self, timeout: float): ...


class SerialTransport(Transport):
    """A USB serial port (pyserial). Opening it resets an Arduino Mega (DTR); the arm keeps holding."""

    def __init__(self, port: str = "COM3", baud: int = 115200):   # COM3 = rot3u_host.DEFAULT_PORT (HL-12)
        self.port, self.baud, self.name = port, baud, port
        self._ser = None
        self._buf = b""

    def open(self):
        import serial                       # pyserial
        self._ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=2)

    def close(self):
        if self._ser:
            self._ser.close()
            self._ser = None

    def write_line(self, line: str):
        self._ser.write((line + "\n").encode("ascii"))
        self._ser.flush()

    def read_line(self, timeout: float):
        end = time.monotonic() + timeout
        while True:
            if b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                return line.decode("ascii", "replace").rstrip("\r")
            try:
                chunk = self._ser.read(self._ser.in_waiting or 1)
            except Exception as e:          # cable pulled, port gone
                raise EOFError(str(e))
            if chunk:
                self._buf += chunk
            elif time.monotonic() >= end:
                return None


class SimTransport(Transport):
    """Runs the PC simulation of a sketch (the real sketch code, compiled for the PC, with an emulated
    PCA9685) as a subprocess. speed = simulated ms per real ms (1 = real time).
    exe: path to the simulator; default: build it from the repository with g++ (tests/host_build.py)."""

    def __init__(self, exe=None, speed: float = 1.0, state_file=None, log_file=None):
        self.exe, self.speed, self.state_file, self.log_file = exe, speed, state_file, log_file
        self.name = "SIM"
        self._p = None
        self._q = queue.Queue()

    @staticmethod
    def build_default():
        import sys
        root = Path(__file__).resolve().parents[2]
        sys.path.insert(0, str(root / "tests"))
        import host_build
        return host_build.build("firmware/ik_demo", name="sim")

    def open(self):
        exe = self.exe or self.build_default()
        args = [str(exe), str(self.log_file or os.devnull)] + ([str(self.state_file)] if self.state_file else [])
        env = dict(os.environ, HOST_INTERACTIVE="1", HOST_SPEED=str(self.speed))
        self._p = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE, env=env, bufsize=0)
        self._q = queue.Queue()
        threading.Thread(target=self._pump, daemon=True).start()

    def _pump(self):
        buf = b""
        while True:
            try:
                chunk = os.read(self._p.stdout.fileno(), 4096)
            except OSError:
                chunk = b""
            if not chunk:
                self._q.put(EOFError)
                return
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._q.put(line.decode("ascii", "replace").rstrip("\r"))

    def close(self):
        if self._p:
            try:
                self._p.stdin.close()
                self._p.wait(timeout=10)
            except Exception:
                self._p.kill()
            self._p = None

    def write_line(self, line: str):
        self._p.stdin.write((line + "\n").encode("ascii"))
        self._p.stdin.flush()

    def read_line(self, timeout: float):
        try:
            item = self._q.get(timeout=timeout)
        except queue.Empty:
            return None
        if item is EOFError:
            self._q.put(EOFError)
            raise EOFError("simulator ended")
        return item


class ScriptTransport(Transport):
    """For unit tests: respond(line) -> list of reply lines (or a callable producing them later)."""

    def __init__(self, respond, hello="HELLO,fake,0.0,1"):
        self.respond, self.hello, self.name = respond, hello, "SCRIPT"
        self._q = queue.Queue()
        self.sent = []

    def open(self):
        self._q.put(self.hello)

    def write_line(self, line: str):
        self.sent.append(line)
        for r in self.respond(line) or []:
            self._q.put(r)

    def push(self, line):
        self._q.put(line)

    def read_line(self, timeout: float):
        try:
            return self._q.get(timeout=timeout)
        except queue.Empty:
            return None
