# Guide: Driving the robot from Python and Jupyter

**Version:** 0.1
**Status:** PROPOSED (follows DD-HOST v0.1)
**Updated:** 2026-10-21
**Applies to:** `host/rot3u_host` v0.1, `notebooks/robot_console.ipynb`, `ik_demo` v1.1, WinPython 3.12 on Windows

## 1. One-time setup (WinPython)

1. Open the **WinPython Command Prompt**.
2. `pip install pyserial ipywidgets`
3. Optional, so `import rot3u_host` works from any folder: `pip install -e C:\path\to\rot3u-robots\host`
   (the notebook does not need this: it adds the folder itself).

## 2. Without the Arduino: not available

An earlier package included a Windows simulator, `host/sim/sim_ik_demo.exe`, used by `PORT = "SIM"`.
It was removed on 2026-11-12: it was built outside this repository, from a later, interactive version
of `tests/host/host_main.cpp` whose source was never committed, so it could not be rebuilt or checked.
`PORT = "SIM"` therefore does not work until that source is added and the simulator is built from it.
Test against a real PCA9685 board instead (servo power off for the link checks in
`notebooks/serial_link_tests.ipynb`).

## 3. With the real arm

1. Upload `ik_demo` v1.1 (it prints `HELLO,ik_demo,1.1,1` at the end of its boot output).
2. **Close the Arduino IDE Serial Monitor.** Only one program can hold the COM port.
3. In the notebook, run the settings cell to list the ports and set `PORT` (default `"COM3"`; change it to whatever the Mega
   shows as).
4. Connect. Opening the port resets the Mega; the arm keeps holding (adoption) and the notebook waits
   for `HELLO`.
5. Use the panel as with the simulator. Rehearse new sequences with **DRY on** and **AIR 40** first.
6. Run the **Disconnect** cell before opening the Serial Monitor again.

## 3a. Checking the serial link

`notebooks/serial_link_tests.ipynb` runs ten checks (connect, success and failure replies, state,
round-trip time, streaming, over-long lines, stop mid-move, reconnect, log) and prints PASS or FAIL for
each. Run it with the servo power **off**; its last cell releases every channel.

## 4. Scripting

```python
r = link.command("P 10 3 0")       # waits for DONE; r.ok, r.lines, r.seconds
if r.ok:
    link.command("GO", timeout=120)
s = link.state()                     # joint angles s.th, grasp point s.xyz, pulses s.us
link.stop()                          # any time; the arm holds
```

One command runs at a time; a second one raises `Busy` until the first is done. A command that does not
finish within its timeout is stopped (`X`) and returns `timeout=True`.

## 5. If something goes wrong

| Symptom | Fix |
| --- | --- |
| `no HELLO within ... s` | Wrong COM port, the Serial Monitor still open, or the board runs an older sketch (v1.0 has no `HELLO`) |
| `PermissionError` / access denied on the COM port | Another program holds it: close the Serial Monitor or the other notebook (`link.close()`) |
| Buttons greyed out | A command is running (status shows busy); STOP is always available |
