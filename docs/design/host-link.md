# Design: Host Link — Python/Jupyter ↔ Arduino over USB serial (DD-HOST)

**Version:** 0.2.2 (proposal)
**Status:** PROPOSED — implemented and tested on the PC simulator only; not yet run with hardware
**Updated:** 2026-10-25
**Applies to:** `ik_demo` v1.2 (protocol 2; v1.1 = protocol 1), `host/rot3u_host` v0.2.2, `notebooks/robot_console.ipynb`

A program on the PC (Python in a Jupyter notebook, WinPython 3.12 on Windows) drives the robot through
the same USB serial port the Arduino IDE's Serial Monitor uses. Only one program can hold the port at a
time, so the Serial Monitor must be closed while Python is connected.

The design keeps the sketch usable by a person typing: every existing command works unchanged, and the
machine protocol is a thin layer around it.

## 1. Requirements

| ID | Requirement |
| --- | --- |
| HL-1 | A person typing in the Serial Monitor sees exactly the v1.0 behaviour. Machine features are opt-in, per line |
| HL-2 | The host can tell when a command started, when it finished, and whether it succeeded, without parsing human text |
| HL-3 | The host can stop any motion at any time, and the arm then holds (never releases) |
| HL-11 | (protocol 2) A command can be sent while another is running. `STATE` (tagged or not) is answered at once and the motion continues. Any other line stops the running motion (the running command ends `DONE,…,FAIL`) and is then executed. `X` or an empty line only stops. Found necessary on hardware, 2026-10-25 |
| HL-12 | The default serial port is `COM3` (`rot3u_host.DEFAULT_PORT`), where the Mega appears on the author's laptop |
| HL-13 | `P` answers quickly on the Mega: the sketch prints `# solving ...` at once, and planning avoids repeated work. v1.1 took about 1.45 s (226–249 IK solves, measured 2026-10-25: `ACK` after 14 ms, the rest computation); v1.2 needs 121–150 solves, expected about 0.8 s (to be measured on the arm) |
| HL-4 | The host can read the robot's state (pulses, joint angles, grasp point, modes) as one machine line, on request or periodically |
| HL-5 | Every byte in both directions can be logged with a host timestamp, to a file that can be replayed or analysed. The timestamp uses a high-resolution clock (`time.perf_counter`; Windows' `time.monotonic` steps in about 15.6 ms, seen in the 2026-10-25 log) |
| HL-6 | Opening the port resets the Mega (DTR). The link waits for the sketch's banner, and the arm keeps holding through the reset (adoption, DD-DRV) |
| HL-7 | Everything above is testable without hardware: the Python side runs against the PC simulation of the real sketch |
| HL-8 | The notebook offers push buttons for common commands, a free-text command box, a live state readout, and a log view. The log view has an **Auto-scroll** checkbox (default on): on, it always shows the newest line; off, the view holds still so earlier lines can be read, new lines are kept and counted, and they appear when it is turned back on (v0.2.1, asked for after the 2026-10-25 hardware run; v0.2.2 fixes it in Jupyter, where the text block shrank to the box and the box never scrolled) |
| HL-10 | When a command's `DONE` arrives, the link stops being busy **before** any subscriber or waiting caller is told, so a user interface that refreshes on `DONE` can never be left showing "busy" (v0.1.1: found on hardware, 2026-10-25) |
| HL-9 | Line length: a line longer than the sketch's buffer (63 characters) is refused with an error, never truncated and executed |

## 2. Protocol 1 (sketch side)

All lines are ASCII, ending in `\n` (the sketch also accepts `\r` and `\r\n`). 115200 baud, 8N1.

### 2.1 Host → Arduino

| Line | Meaning |
| --- | --- |
| `<command>` | Untagged: behaves as if typed by a person (HL-1) |
| `@<id> <command>` | Tagged: `id` is 1–65535, chosen by the host. The command runs exactly as untagged, framed by `ACK` and `DONE` |
| `X` (any byte while a command runs) | Stop. A byte arriving during motion stops it and holds (existing v1.0 behaviour). `X` itself is then a no-op command |

**Protocol 1** (`ik_demo` v1.1): the host sends one tagged command at a time and waits for its `DONE`; while
a command runs, any byte stops it (and is discarded).

**Protocol 2** (`ik_demo` v1.2, HL-11): while a command runs, the sketch reads the whole incoming line
(waiting up to 25 ms for its end) and then:

| Line received during motion | Effect |
| --- | --- |
| `STATE` or `@id STATE` | Answered at once (`ACK,id`, `ST,...`, `DONE,id,OK`); the motion carries on |
| `X`, or an empty line | Stop and hold. The running command ends `DONE,<its id>,FAIL` |
| Anything else (tagged or not) | Stop and hold, print `# next: <line>`; the running command ends `DONE,…,FAIL`; then the line is executed as if just received |
| Bytes with no line end within 25 ms (a stray key, Serial Monitor set to "No line ending") | Stop and hold only; nothing is executed |

A person typing in the Serial Monitor gets the same: Enter alone stops; typing a new command stops the
current one and runs the new one.

### 2.2 Arduino → host

Existing lines are unchanged: `# ...` for people, CSV data such as `POS,...`. New machine lines:

| Line | When |
| --- | --- |
| `HELLO,<sketch>,<version>,<protocol>` | Last line of the boot output: the sketch is ready for commands. Example `HELLO,ik_demo,1.1,1` |
| `ACK,<id>` | A tagged command was received and is starting |
| `DONE,<id>,OK` / `DONE,<id>,FAIL` | It finished. FAIL = refused, impossible, unknown, or stopped by a key |
| `ST,<ms>,<us0>,...,<us5>,<active bits>,<dry>,<air mm>,<lash>,<dest count>,<th1>,...,<th5>,<X cm>,<Y cm>,<Z mm>` | Reply to `STATE`, and every `STREAM` period |
| `ERR,<ms>,LINE_TOO_LONG` | HL-9 |

`<active bits>`: bit k = 1 if slot k (joints 0–4, gripper 5) is holding a pulse. Angles in degrees,
grasp point in paper coordinates. Fields are fixed; new fields are only ever appended (protocol 1 stays
readable by older hosts).

### 2.3 New commands

| Command | Action |
| --- | --- |
| `STATE` | Print one `ST` line |
| `STREAM ms` | Print an `ST` line every `ms` (100–5000) while idle **and** during motion; `STREAM 0` stops |
| `X` | Stop / no-op: prints `# X - nothing running` when idle |

### 2.4 Timing and the reset

- Opening the port resets the Mega; its bootloader runs for about 1.5–2 s, then `setup()` prints the
  banner and `HELLO`. The PCA9685 keeps its outputs, so a holding arm stays up (adoption).
- A tagged command's `DONE` arrives when the whole command is complete, including motion (`GO` can take
  30 s or more).

## 3. Python side

Package `host/rot3u_host/` (pure Python; needs `pyserial`; `ipywidgets` for the panel):

| Module | Contents |
| --- | --- |
| `protocol.py` | `parse(line) -> Event` (kinds: hello, ack, done, state, pos, err, text); `State` dataclass for an `ST` line; `tag(id, cmd)` |
| `transport.py` | `Transport` interface (`open`, `close`, `write_line`, `read_line(timeout)`). `SerialTransport` (pyserial), `SimTransport` (runs the PC-simulation of the sketch as a subprocess), `ScriptTransport` (canned replies, for unit tests) |
| `link.py` | `RobotLink`: background reader thread; `connect()` waits for `HELLO`; `command(cmd, timeout, preempt=False) -> Result(ok, id, lines, seconds)`: while busy, `STATE` runs alongside (protocol 2), `preempt=True` stops the running command and runs this one, otherwise `Busy`; `send_async`; `stop()`; `state()`; subscriptions; a session log |
| `log.py` | `SessionLog`: CSV `t_host_s,dir,line` (dir = TX/RX), one file per connection under `logs/` |
| `ui.py` | `RobotPanel(link)`: ipywidgets buttons (configurable list), command box, STOP button, state readout, scrolling log with an Auto-scroll checkbox (`panel.autoscroll`) |
| `ports.py` | `list_ports()` with descriptions, to find the Mega's COM port |

Threads: one reader thread per link. UI callbacks run in that thread and only assign widget values.
`command()` blocks the caller (use it in scripts and tests); buttons use `send_async` so the notebook
stays responsive, and STOP always works.

Failure handling:

| Situation | Behaviour |
| --- | --- |
| No `HELLO` within the connect timeout | `connect()` raises, with the last lines received |
| No `DONE` within the command timeout | `command()` sends `X`, waits briefly, returns `ok=False, timeout=True` |
| Port lost (cable pulled) | Reader ends; pending commands fail; `link.connected` becomes False; the panel shows it |
| A second command while one runs | Protocol 2: `STATE` runs alongside; other commands need `preempt=True` (the panel always preempts: a button or Send while busy stops the motion and runs the new command). Protocol 1: refused (`Busy`), except `stop()` |

## 4. Notebook

`notebooks/robot_console.ipynb`:

1. Settings cell: `PORT = DEFAULT_PORT` (`"COM3"`, HL-12; or `"SIM"` for the simulator), log folder.
2. Connect cell.
3. Panel cell: buttons HOME, CAL, W, STATE, DRY 1/0, AIR 40/0, LASH ON/OFF, a STOP button, a command box,
   live state.
4. Script cell examples: `link.command("P 10 3 0")`, loops over positions, reading `link.last_state`.
5. Disconnect cell (frees the port for the Serial Monitor).

## 5. Synthetic testing (HL-7)

- The PC simulation (`tests/host/host_main.cpp`) gains an **interactive mode**: a thread reads stdin
  while the sketch runs, so bytes arrive mid-motion like real serial, and the output is flushed per line.
  `HOST_SPEED` sets simulated ms per real ms (1 = real time, for notebook demos; 0 = as fast as possible,
  for tests). Because simulated time can outrun real time, the simulator hands the sketch whole lines
  (a stray partial line after 20 ms), as real serial would at 87 µs per character.
- `SimTransport` starts that program; `tests/test_host_link.py` checks HL-2 to HL-9 end to end.
- A Windows build of the simulator (`sim_ik_demo.exe`, cross-compiled with MinGW) lets the notebook run
  on the laptop with no Arduino attached (`PORT = "SIM"`). Not yet run on Windows.

## 6. Out of scope for v0.1, planned

| Version | Item |
| --- | --- |
| 0.2 | Protocol 1 framing in `servo_tester` (its moves are non-blocking, so `DONE` must wait for the move to end) |
| done in 0.2 | Sending while busy (HL-11): `command(..., preempt=True)` and queries |
| 0.3 | Command queue in `RobotLink` (several commands, run in order, stop on first FAIL) |
| 0.3 | Camera and tracking commands for Robot Demo 4 (`docs/design/vision-tracking.md`) |
| later | Checksums or sequence numbers per line, if noise on the cable ever shows up |

## 7. Tests

| Requirement | Test (`tests/test_host_link.py`) |
| --- | --- |
| HL-1 | `test_untagged_unchanged` |
| HL-2 | `test_tagged_ack_done`, `test_tagged_fail` |
| HL-3 | `test_stop_mid_motion` |
| HL-4 | `test_state_line`, `test_stream` |
| HL-5 | `test_session_log` |
| HL-6 | `test_reconnect_adopts` |
| HL-9 | `test_line_too_long` |
| HL-8 | `test_panel_builds`, `test_panel_autoscroll`, `test_notebook_runs` |
| HL-5 (clock) | `test_log_clock_resolution` |
| HL-10 | `test_not_busy_when_done_seen`, `test_panel_not_stuck_busy` |
| HL-11 | `test_state_during_motion`, `test_command_preempts_motion`, `test_panel_send_while_busy` |
| HL-12 | `test_default_port` |
| HL-13 | `tests/test_ik_demo.py::test_solve_effort` |
| Python units | `test_protocol_parse`, `test_link_timeout` (ScriptTransport) |
