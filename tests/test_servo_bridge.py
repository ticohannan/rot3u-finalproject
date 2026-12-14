"""servo_bridge 0.6 (studies/arm-precision/firmware/servo_bridge): the magnet switch on channel 6,
on the emulated PCA9685. The servo behaviour is tested in studies/arm-precision."""
import tempfile
from pathlib import Path

import host_build as hb

EXE = None
MAG = 6


def exe():
    global EXE
    if EXE is None:
        EXE = hb.build("studies/arm-precision/firmware/servo_bridge")
    return EXE


def run(cmds, state=None):
    if state is None:
        state = Path(tempfile.mkdtemp()) / "state.bin"
    return hb.run(exe(), cmds, state=state)


def mag_writes(log):
    return [off for ch, off in log.writes() if ch == MAG]


def test_hello_is_0_6():
    out, _ = run(["HELLO"])
    assert "HELLO,servo_bridge,0.6,2" in out


def test_cold_board_starts_with_the_magnet_off():
    out, log = run(["MAG"])
    assert mag_writes(log) == [4096], mag_writes(log)          # one write at boot: full off
    assert "MAG,0" in out
    assert all(off == 4096 for ch, off in log.writes() if ch < 6), "a servo pulse went out at boot"


def test_mag_switches_fully_on_and_off():
    out, log = run(["MAG 1", "MAG", "MAG 0", "MAG", "mag on", "mag off"])
    assert mag_writes(log) == [4096, 0, 4096, 0, 4096]          # 0 = full on (no off count), 4096 = full off
    assert out.count("# magnet on") == 2 and out.count("# magnet off") == 2
    assert "MAG,1" in out and "MAG,0" in out


def test_mag_bad_argument_fails_and_changes_nothing():
    out, log = run(["@7 MAG 2"])
    assert "DONE,7,FAIL" in out
    assert mag_writes(log) == [4096]


def test_tagged_mag():
    out, log = run(["@3 MAG 1", "@4 MAG 0"])
    assert "DONE,3,OK" in out and "DONE,4,OK" in out
    assert "# magnet on" not in out                             # tagged replies stay quiet
    assert mag_writes(log) == [4096, 0, 4096]


def test_stop_release_and_unknown_lines_leave_the_magnet_on():
    out, log = run(["ON 0 1500", "MAG 1", "X", "", "FOO", "OFF *", "MAG"])
    assert mag_writes(log) == [4096, 0], mag_writes(log)
    assert "magnet still on" in out and "MAG,1" in out


def test_reset_adopts_a_running_magnet():
    state = Path(tempfile.mkdtemp()) / "state.bin"
    run(["ON 5 1150", "MAG 1"], state=state)
    out, log = run(["MAG"], state=state)                        # port reopened: the Mega resets
    assert "# magnet was on: left on" in out and "MAG,1" in out
    assert mag_writes(log) == [], "the magnet was switched at boot"
    out, log = run(["MAG 0"], state=state)
    out, log = run(["MAG"], state=state)
    assert "MAG,0" in out and "magnet was on" not in out


def test_magnet_switches_off_after_60_s_on():
    """0.6: from cold the magnet stays on for 60 s, then the board switches it off and says so."""
    out, log = run(["MAG 1", "@run 50000", "MAG", "@run 15000", "MAG"])    # (the harness adds a few s between lines)
    assert "ERR," in out and ",MAG_HOT" in out
    lines = [l for l in out.splitlines() if l.startswith("MAG,")]
    assert lines[0].startswith("MAG,1,") and 2.0 < float(lines[0].split(",")[2]) < 10.0, lines
    assert lines[1].startswith("MAG,0,"), lines
    assert mag_writes(log)[-1] == 4096                           # full off


def test_magnet_refused_until_cooled_and_held_to_half_duty():
    """0.6: after the cut-out MAG 1 is refused until 5 s of budget are back (5 s off); in the long run on and off
    times are equal: 30 s on then 30 s off leaves the budget where it started."""
    out, _ = run(["MAG 1", "@run 61000", "MAG 1", "@run 6000", "MAG 1", "MAG"])
    assert "MAG_COOLING" in out
    assert [l for l in out.splitlines() if l.startswith("MAG,")][-1].startswith("MAG,1,")
    out, _ = run(["MAG 1", "@run 30000", "MAG 0", "@run 30000", "MAG"])
    left = float([l for l in out.splitlines() if l.startswith("MAG,")][-1].split(",")[2])
    assert abs(left - 60.0) < 0.2, out
    out, _ = run(["MAG 1", "@run 40000", "MAG 0", "@run 10000", "MAG"])
    left = float([l for l in out.splitlines() if l.startswith("MAG,")][-1].split(",")[2])
    assert abs(left - 30.0) < 0.2, out                           # 40 s used, 10 s given back
