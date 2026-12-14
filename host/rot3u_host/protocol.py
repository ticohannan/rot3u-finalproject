"""Protocol 1 line parsing (DD-HOST section 2)."""
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

MAX_LINE = 63          # the sketch's line buffer, without the newline (HL-9)


@dataclass
class State:
    """One ST line: pulses of slots 0-5, which slots hold, modes, joint angles, grasp point (paper)."""
    ms: int
    us: List[int]
    active_bits: int
    dry: bool
    air_mm: float
    lash: bool
    dest_count: int
    th: List[float]
    xyz: Tuple[float, float, float]
    extra: List[str] = field(default_factory=list)   # fields appended by later protocol versions

    def active(self, slot: int) -> bool:
        return bool(self.active_bits >> slot & 1)


@dataclass
class Event:
    kind: str                    # hello | ack | done | state | pos | err | text
    line: str
    t: float                     # host time.monotonic() when received
    id: Optional[int] = None     # ack / done
    ok: Optional[bool] = None    # done
    state: Optional[State] = None
    fields: List[str] = field(default_factory=list)


def parse_state(f: List[str]) -> State:
    v = f[1:]
    return State(ms=int(v[0]), us=[int(x) for x in v[1:7]], active_bits=int(v[7]), dry=v[8] == "1",
                 air_mm=float(v[9]), lash=v[10] == "1", dest_count=int(v[11]),
                 th=[float(x) for x in v[12:17]], xyz=(float(v[17]), float(v[18]), float(v[19])), extra=v[20:])


def parse(line: str, t: float = 0.0) -> Event:
    line = line.rstrip("\r\n")
    f = line.split(",")
    head = f[0]
    try:
        if head == "HELLO" and len(f) >= 4:
            return Event("hello", line, t, fields=f)
        if head == "ACK" and len(f) == 2:
            return Event("ack", line, t, id=int(f[1]))
        if head == "DONE" and len(f) == 3:
            return Event("done", line, t, id=int(f[1]), ok=f[2] == "OK")
        if head == "ST" and len(f) >= 21:
            return Event("state", line, t, state=parse_state(f), fields=f)
        if head == "POS":
            return Event("pos", line, t, fields=f)
        if head == "ERR":
            return Event("err", line, t, fields=f)
    except ValueError:
        pass
    return Event("text", line, t)


def tag(cmd_id: int, cmd: str) -> str:
    line = f"@{cmd_id} {cmd}"
    if "\n" in cmd or "\r" in cmd:
        raise ValueError("one command per line")
    if len(line) > MAX_LINE:
        raise ValueError(f"command too long for the sketch ({len(line)} > {MAX_LINE} characters with its tag)")
    return line
