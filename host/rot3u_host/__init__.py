"""rot3u_host - talk to the rot3u-robots sketches over USB serial (docs/design/host-link.md, DD-HOST v0.2.1).

    from rot3u_host import RobotLink, SerialTransport
    link = RobotLink(SerialTransport("COM3"), log_dir="logs")   # COM3 = DEFAULT_PORT
    link.connect()
    r = link.command("HOME")          # waits for DONE; r.ok, r.lines
    link.close()

Author: Tico Hannan. BSD-3-Clause.
"""
__version__ = "0.2.2"
DEFAULT_PORT = "COM3"     # HL-12: where the Mega appears on the author's laptop
from .protocol import Event, State, parse, MAX_LINE  # noqa: F401
from .transport import Transport, SerialTransport, SimTransport, ScriptTransport  # noqa: F401
from .link import RobotLink, Result, LinkError, Busy, is_query  # noqa: F401
from .log import SessionLog  # noqa: F401
