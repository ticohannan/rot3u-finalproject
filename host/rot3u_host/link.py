"""RobotLink: one connection to a sketch speaking protocol 1 or 2 (DD-HOST section 3)."""
import itertools
import threading
import time
from concurrent.futures import Future
from dataclasses import dataclass, field
from typing import Callable, List, Optional

from .log import SessionLog
from .protocol import Event, State, parse, tag


class LinkError(RuntimeError):
    pass


class Busy(LinkError):
    """A command is already running. Protocol 2: STATE may still be sent, and preempt=True replaces it.
    Protocol 1: only stop() may be sent now."""


def is_query(cmd: str) -> bool:
    """A command the sketch answers during motion without stopping it (protocol 2, HL-11)."""
    return cmd.strip().upper() == "STATE"


@dataclass
class Result:
    ok: bool
    id: int
    command: str
    lines: List[str] = field(default_factory=list)   # everything between ACK and DONE
    seconds: float = 0.0
    timeout: bool = False
    stopped: bool = False


class RobotLink:
    def __init__(self, transport, log_dir=None, name=None):
        self.t = transport
        self.log = SessionLog(log_dir, name or getattr(transport, "name", "link")) if log_dir else None
        self.hello: Optional[Event] = None
        self.last_state: Optional[State] = None
        self.connected = False
        self._ids = itertools.count(1)
        self._subs: List[Callable[[Event], None]] = []
        self._lock = threading.Lock()
        self._pending = {}              # id -> dict(id, cmd, query, done Event, result, acked)
        self._order = []                # ids of acked, unfinished commands, oldest first
        self._hello_evt = threading.Event()
        self._reader = None
        self._stop_reader = False
        self.recent: List[str] = []     # last 500 lines received

    # ------------------------------------------------------------ connection
    def connect(self, timeout: float = 10.0):
        """Open the port and wait for the sketch's HELLO (HL-6: opening resets a Mega)."""
        self.t.open()
        self._stop_reader = False
        self._hello_evt.clear()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()
        if not self._hello_evt.wait(timeout):
            last = "\n".join(self.recent[-10:])
            self.close()
            raise LinkError(f"no HELLO within {timeout} s - wrong port, Serial Monitor still open, or old sketch?\n{last}")
        self.connected = True
        return self.hello

    def close(self):
        self._stop_reader = True
        try:
            self.t.close()
        finally:
            self.connected = False
            if self.log:
                self.log.write("NOTE", "closed")

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, *a):
        self.close()

    # ---------------------------------------------------------------- events
    def subscribe(self, fn: Callable[[Event], None]):
        """fn(event) is called in the reader thread for every line received."""
        self._subs.append(fn)
        return fn

    def _read_loop(self):
        while not self._stop_reader:
            try:
                line = self.t.read_line(0.1)
            except EOFError:
                self.connected = False
                if self.log:
                    self.log.write("NOTE", "port closed by the other end")
                self._fail_pending("link lost")
                return
            if line is None:
                continue
            ev = parse(line, time.monotonic())
            if self.log:
                self.log.write("RX", line)
            self.recent.append(line)
            del self.recent[:-500]
            self._handle(ev)
            for fn in list(self._subs):
                try:
                    fn(ev)
                except Exception:       # a UI callback must never kill the reader
                    pass

    def _handle(self, ev: Event):
        if ev.kind == "hello":
            self.hello = ev
            self._hello_evt.set()
            self._fail_pending("the sketch restarted")
        elif ev.kind == "state":
            self.last_state = ev.state
        with self._lock:
            if ev.kind in ("ack", "done"):
                p = self._pending.get(ev.id)
                if p and ev.kind == "ack" and not p["acked"]:
                    p["acked"] = True
                    self._order.append(p["id"])
            else:
                # other lines belong to the newest acked motion command (a query only adds its ST line)
                motion = [self._pending[i] for i in self._order if not self._pending[i]["query"]]
                queries = [self._pending[i] for i in self._order if self._pending[i]["query"]]
                targets = motion[-1:] + (queries if ev.kind == "state" else [])
                if not motion and ev.kind != "state":
                    targets = queries[-1:]
        if ev.kind == "done":
            if p:
                p["result"].ok = ev.ok
                self._finish(p)
        elif ev.kind != "ack":
            for p in targets:
                p["result"].lines.append(ev.line)
                if "STOPPED by keypress" in ev.line:
                    p["result"].stopped = True

    def _fail_pending(self, why):
        with self._lock:
            ps = list(self._pending.values())
        for p in ps:
            if not p["done"].is_set():
                p["result"].ok = False
                p["result"].lines.append(f"# host: {why}")
                self._finish(p)

    def _finish(self, p):
        # HL-10: the link is no longer busy BEFORE anyone (subscribers, the waiting command) hears of the DONE
        with self._lock:
            if self._pending.get(p["id"]) is p:
                del self._pending[p["id"]]
            if p["id"] in self._order:
                self._order.remove(p["id"])
        p["done"].set()

    # -------------------------------------------------------------- commands
    @property
    def busy(self) -> bool:
        """True while a command other than a query (STATE) is running."""
        with self._lock:
            return any(not p["query"] for p in self._pending.values())

    @property
    def protocol(self) -> int:
        try:
            return int(self.hello.fields[3])
        except Exception:
            return 1

    @property
    def running(self) -> Optional[str]:
        """The command now running (the newest one, after a preempt), or None."""
        with self._lock:
            ms = [p for p in self._pending.values() if not p["query"]]
        return ms[-1]["cmd"] if ms else None

    def _send(self, line):
        if self.log:
            self.log.write("TX", line)
        self.t.write_line(line)

    def _check_free(self, cmd, preempt):
        """Raise Busy unless cmd may be sent now (call with the lock held)."""
        q = is_query(cmd)
        motion = [p for p in self._pending.values() if not p["query"]]
        if self.protocol >= 2:
            if q and any(p["query"] for p in self._pending.values()):
                raise Busy("a STATE query is still waiting")
            if motion and not q and not preempt:
                raise Busy(f"'{motion[-1]['cmd']}' is still running (preempt=True stops it and runs this)")
        elif self._pending:
            running = next(iter(self._pending.values()))["cmd"]
            raise Busy(f"'{running}' is still running (this sketch speaks protocol 1: only stop() now)")

    def command(self, cmd: str, timeout: float = 120.0, preempt: bool = False) -> Result:
        """Run one command and wait for its DONE. On timeout the motion is stopped (X).

        While another command runs (protocol 2, HL-11): STATE is answered alongside it; any other command
        raises Busy unless preempt=True, which stops the running one (it ends FAIL, stopped) and runs this."""
        if not self.connected:
            raise LinkError("not connected")
        cid = next(self._ids) % 65535 or next(self._ids)
        line = tag(cid, cmd)                       # raises ValueError if too long (HL-9)
        res = Result(False, cid, cmd)
        p = dict(id=cid, cmd=cmd, query=is_query(cmd), done=threading.Event(), result=res, acked=False)
        with self._lock:
            self._check_free(cmd, preempt)
            self._pending[cid] = p
        t0 = time.monotonic()
        try:
            self._send(line)
            if not p["done"].wait(timeout):
                res.timeout = True
                self.stop()
                p["done"].wait(3.0)
                res.ok = False
        finally:
            res.seconds = time.monotonic() - t0
            with self._lock:
                if self._pending.get(cid) is p:
                    del self._pending[cid]
                if cid in self._order:
                    self._order.remove(cid)
        return res

    def send_async(self, cmd: str, timeout: float = 120.0, callback=None, preempt: bool = False) -> Future:
        """Run command() in a worker thread; returns a Future. Raises Busy at once if command() would."""
        with self._lock:
            self._check_free(cmd, preempt)
        fut: Future = Future()

        def run():
            try:
                r = self.command(cmd, timeout, preempt)
                fut.set_result(r)
            except Exception as e:
                fut.set_exception(e)
            if callback:
                callback(fut)
        threading.Thread(target=run, daemon=True).start()
        return fut

    def stop(self):
        """Stop any motion now (HL-3). Safe to call at any time, busy or not; the arm holds."""
        self._send("X")

    def raw(self, line: str):
        """Send an untagged line (for example an empty line to answer a WAIT prompt)."""
        self._send(line)

    def state(self, timeout: float = 5.0) -> Optional[State]:
        r = self.command("STATE", timeout)
        return self.last_state if r.ok else None

    def stream(self, ms: int):
        return self.command(f"STREAM {int(ms)}")
