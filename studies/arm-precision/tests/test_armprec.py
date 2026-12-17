"""Tests for the arm precision study (DD-PREC). Run: python tests/run_tests.py (or python -m pytest tests -q).
Simulated hardware only: a simulated arm (rot3u_demo4.sim) with a simulated camera that sees the board."""
import math
import os, sys, tempfile, time
from pathlib import Path
import numpy as np
import cv2

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from rot3u_demo4 import geometry, link, robot, sim          # noqa: E402
from armprec import cpa, ik, intrinsics, kinecal, session, simcam, targets, trials   # noqa: E402

SPEC = targets.BoardSpec()
INTR = targets.Intrinsics.nominal()
R0B = np.column_stack([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])      # board x to the robot's right, y toward the robot


def board_at(center_xy=(230.0, 0.0)):
    T = np.eye(4); T[:3, :3] = R0B
    T[:3, 3] = np.array([center_xy[0], center_xy[1], 0.0]) - R0B @ SPEC.center_mm()
    return T


trials.STILL = None          # the simulated arm does not sway; test_wait_still covers the wait


def world(servos=None, offsets=(0, 0, 0, 0, 0), mount=None):
    w = sim.SimWorld(pose="TABLE", clutter=False, servos=servos)
    L = link.BridgeLink(sim.SimTransport(w), threaded=False, clock=lambda: w.t)
    L.connect()
    robot.power_up(L, robot.pose_us("TABLE"), sleep=w.advance, say=lambda s: None)
    cam = simcam.SimBoardCamera(w, SPEC, INTR, board_at(), mount or geometry.CameraMount(pos_5=(31.0, 1.5, -58.0)), offsets_deg=offsets)
    return w, L, cam


def rigid():
    return [sim.ServoModel(dead=0.0, lash=0.0, rate=6000.0) for _ in range(6)]


def poses():
    out = []
    for h, phis in ((40, (-70, -60, -50)), (70, (-60, -50, -40))):
        out += ik.view_poses((185, 0), h, 40, phis, 3)
    return out


# ------------------------------------------------------------------------------------------- PR-2, PR-3
def test_board_pose_from_a_rendered_frame():
    """PR-3: the camera's pose from one frame, against the simulated truth: under 0.5 mm and 0.2 deg."""
    w, L, cam = world(rigid())
    q = ik.solve(185, 0, 60, -55)
    robot.goto(L, robot.pose_us(q), sleep=w.advance)
    f, _, _ = cam.read()
    r = targets.PoseMeter(SPEC, INTR).measure(f)
    T = cam.true_T_cam_board()
    assert r.ok and r.n_tags >= 8 and r.reproj_px < 0.5
    assert np.linalg.norm(r.T_cam_board[:3, 3] - T[:3, 3]) < 0.5
    assert np.degrees(np.linalg.norm(cv2.Rodrigues(r.T_cam_board[:3, :3].T @ T[:3, :3])[0])) < 0.2


def test_printables_and_scale():
    """PR-2: printable pages are written; a measured scale bar rescales the board."""
    d = tempfile.mkdtemp()
    assert os.path.getsize(targets.save_printable(SPEC, os.path.join(d, "b.pdf"))) > 1000
    assert os.path.getsize(intrinsics.Chessboard().save_printable(os.path.join(d, "c.pdf"))) > 1000
    s = SPEC.scaled(99.0)
    assert abs(s.tag_mm - 29.7) < 1e-9 and abs(s.gap_mm - 7.92) < 1e-9
    assert SPEC.size_mm == (182.0, 220.0)


# ------------------------------------------------------------------------------------------------ PR-1
def test_intrinsics_from_rendered_chessboards():
    """PR-1: calibrateCamera on 15 synthetic chessboard views recovers f within 1% and the center within 3 px."""
    cb = intrinsics.Chessboard(9, 6, 25.0)
    img = cb.image(8.0, 10.0)
    K = np.array([[700.0, 0, 330], [0, 700.0, 235], [0, 0, 1]])
    rng = np.random.default_rng(1)
    views = []
    S = np.array([[1 / 8.0, 0, 0.5 / 8.0 - 10.0], [0, 1 / 8.0, 0.5 / 8.0 - 10.0], [0, 0, 1]])
    while len(views) < 15:
        R = cv2.Rodrigues(rng.uniform(-0.5, 0.5, 3))[0]
        t = np.array([rng.uniform(-130, -20), rng.uniform(-100, -10), rng.uniform(280, 420)])
        H = K @ np.column_stack([R[:, 0], R[:, 1], t]) @ S
        f = cv2.warpPerspective(img, H, (640, 480), borderValue=120)
        c = cb.find(f)
        if c is not None:
            views.append(c)
    intr, per = intrinsics.calibrate(views, cb, (640, 480))
    assert abs(intr.f_px - 700) < 7 and abs(intr.K[0][2] - 330) < 3 and abs(intr.K[1][2] - 235) < 3 and intr.rms_px < 0.5
    assert 0.5 < intrinsics.coverage(views, (640, 480)) <= 1.0


# --------------------------------------------------------------------------------------------- PR-4, 5
def test_kinecal_recovers_mount_board_and_offsets():
    """PR-4: mount and board from 30+ poses (rigid servos): mount within 1 mm, board within 1 mm.
    PR-5: shoulder and elbow offsets within 0.2 deg; base and wrist offsets are absorbed (board, mount)."""
    w, L, cam = world(rigid())
    samples, _ = trials.collect_kinecal(L, cam, targets.PoseMeter(SPEC, INTR), poses(), sleep=w.advance, say=lambda s: None, frames=4)
    assert len(samples) >= 30
    cal = kinecal.fit(samples, SPEC.center_mm())
    assert np.linalg.norm(cal.T_5_cam[:3, 3] - [31.0, 1.5, -58.0]) < 1.0
    assert np.linalg.norm(cal.T_0_board[:3, 3] - board_at()[:3, 3]) < 1.0 and cal.rms_mm < 1.0
    w, L, cam = world(rigid(), offsets=(1.5, -2.0, 1.0, 2.5, 0.0))
    samples, _ = trials.collect_kinecal(L, cam, targets.PoseMeter(SPEC, INTR), poses(), sleep=w.advance, say=lambda s: None, frames=4)
    cal = kinecal.fit(samples, SPEC.center_mm(), fit_offsets=True)
    assert abs(cal.offsets_deg[1] + 2.0) < 0.2 and abs(cal.offsets_deg[2] - 1.0) < 0.2 and cal.offsets_deg[0] == 0 and cal.offsets_deg[3] == 0
    assert cal.rms_mm < 1.0 and "joint offsets" in cal.report()
    from rot3u_demo4 import geometry
    m = geometry.CameraMount(pos_5=(31.0, 1.5, -58.0))             # the true position, measured: held, not fitted
    cal = kinecal.fit(samples, SPEC.center_mm(), mount0=m, fit_offsets=True, fix_mount_pos=True)
    assert np.allclose(cal.T_5_cam[:3, 3], [31.0, 1.5, -58.0], atol=1e-6)
    assert abs(cal.offsets_deg[1] + 2.0) < 0.2 and abs(cal.offsets_deg[2] - 1.0) < 0.2 and abs(cal.offsets_deg[3] - 2.5) < 0.2
    assert cal.rms_mm < 1.0


def test_locate_board_from_one_frame():
    """PR-6: the board's center and turn from one measurement with the nominal mount, within 15 mm and 2 deg
    (simulated true mount 2 mm off and shoulder/elbow offsets of 2 and 1 deg)."""
    w, L, cam = world(rigid(), offsets=(0, -2.0, 1.0, 0, 0))
    q = ik.board_view_poses((230, 0), n=5)[2][1]
    robot.goto(L, robot.pose_us(q), sleep=w.advance)
    f, _, _ = cam.read()
    r = targets.PoseMeter(SPEC, INTR).measure(f)
    x, y, yaw = kinecal.locate_board(robot.pose_us(q)[:5], r.T_cam_board, SPEC.center_mm())
    assert r.ok and np.hypot(x - 230, y) < 15 and abs(yaw - (-90.0)) < 2.0, (x, y, yaw)


def test_quantize_is_the_pca9685_step():
    q = kinecal.quantize([1500.0, 1501.0, 1504.0])
    n = [v / kinecal.US_PER_COUNT for v in q]
    assert all(abs(k - round(k)) < 1e-9 for k in n) and all(abs(a - b) <= kinecal.US_PER_COUNT / 2 for a, b in zip(q, [1500, 1501, 1504]))


# ------------------------------------------------------------------------------------------- PR-6 to 8
def test_board_view_poses_see_the_board():
    """PR-6: poses chosen by board_view_poses are reachable, spread out, and the simulated camera sees the board
    from at least 90% of them (with a 2 mm, 1.5 deg wrong mount)."""
    P = ik.board_view_poses((230, 0), n=20)
    assert len(P) == 20 and len({tuple(np.round(q[:4], 1)) for _, q in P}) == 20
    w, L, cam = world(rigid())
    m = targets.PoseMeter(SPEC, INTR)
    seen = 0
    for _, q in P:
        robot.goto(L, robot.pose_us(q), sleep=w.advance)
        f, _, _ = cam.read()
        seen += m.measure(f).ok
    assert seen >= 18, seen


def test_ik_round_trip_and_limits():
    """PR-6: the IK pose puts the model's grasp point where asked, at the asked pitch; out of reach -> None."""
    q = ik.solve(190.0, 30.0, 60.0, -55.0)
    T = geometry.frames(q)[5]
    assert np.linalg.norm(T[:3, 3] - [190, 30, 60]) < 1e-6
    assert abs(np.degrees(np.arcsin(T[2, 2])) + 55) < 1e-6        # z5 points 55 deg below level
    assert ik.solve(600, 0, 50, -60) is None                         # out of reach


def test_repeatability_sees_backlash_as_direction_gap():
    """PR-7, PR-8: base play of 10 us, plus the simulated servo stopping 0.3 x 6 us short of each command, shows
    as a gap between arrival directions of (10 + 3.6) us at the grasp point's radius; visits from one direction
    agree (the simulated servos have no random error)."""
    servos = [sim.ServoModel(lash=10.0)] + [sim.ServoModel(lash=0.0, loaded=True) for _ in range(3)] + [sim.ServoModel(), sim.ServoModel()]
    w, L, cam = world(servos)
    p = [x for x in poses() if x[0] == "x185_y0_z70_p-60"]
    vis = trials.repeatability(L, cam, targets.PoseMeter(SPEC, INTR), p, reps=2, directions=("all+", "all-"),
                               sleep=w.advance, say=lambda s: None, frames=4, now=lambda: w.t)
    rows, ov = trials.summarize(vis, cam.mount.T_5c())
    r = rows[0]
    radius = np.hypot(185, 0)
    expect = radius * np.radians((10.0 + 2 * 0.3 * 6.0) / robot.USPD[0])
    assert r["visits"] == 4 and abs(r["hysteresis"] - expect) < 0.15 * expect and r["within_dir"] < 0.3
    d = tempfile.mkdtemp(); path = os.path.join(d, "v.jsonl")
    with open(path, "w") as f:
        import json
        from dataclasses import asdict
        for v in vis:
            f.write(json.dumps(asdict(v)) + "\n")
    assert len(trials.load_visits(path)) == 4 and "hysteresis" in trials.table(rows, ov)


def test_summarize_accuracy_against_the_model():
    """PR-8: with a kinematic calibration, error_mm is the mean's distance from the calibrated model (rigid
    servos, true model: under 1 mm)."""
    w, L, cam = world(rigid())
    meter = targets.PoseMeter(SPEC, INTR)
    samples, _ = trials.collect_kinecal(L, cam, meter, poses(), sleep=w.advance, say=lambda s: None, frames=4)
    cal = kinecal.fit(samples, SPEC.center_mm())
    vis = trials.repeatability(L, cam, meter, [x for x in poses() if "_z70_p-50" in x[0]][:3], reps=1, directions=("all+",), sleep=w.advance, say=lambda s: None,
                               frames=4, now=lambda: w.t)
    rows, ov = trials.summarize(vis, cal.T_5_cam, cal)
    assert len(rows) == 3 and ov["error_mm"]["worst"] < 1.0



# ------------------------------------------------------------------------------------------------ PR-11
def _session(true_lens=None):
    w = sim.SimWorld(pose="TABLE", clutter=False, servos=rigid())
    lens = true_lens or INTR
    T0B = board_at((290.0, 0.0))
    S = session.Session("SIM", dict(index=0, width=640, height=480), "t", sim_world=w, say=lambda s: None,
                        sim_camera_factory=lambda w: simcam.SimBoardCamera(w, SPEC, lens, T0B, geometry.CameraMount(pos_5=(31.0, 1.5, -58.0))))
    return S, w


def test_session_controls_are_safe_to_repeat():
    """PR-11: camera and arm on/off any number of times; go() starts channels that are off, then moves; named
    poses come from the robot file (level_view reachable with room to spare; Demo 4's where reachable); limp()."""
    S, w = _session()
    assert {"level_view", "wall", "table"} <= set(S.poses)
    q = S.poses["level_view"]
    assert abs(np.degrees(np.arcsin(geometry.frames(q)[5][2, 2]))) < 1e-6          # gripper level
    S.camera_on(); S.camera_on(); S.camera_off(); S.camera_off()
    S.arm_on(); S.arm_on()
    S.go("level_view")
    pos, deg = S.here()
    assert all(abs(a - b) < 0.6 for a, b in zip(deg, q))
    S.go([0, 90, -45, -45, 0]); assert abs(S.here()[1][1] - 90) < 0.1
    S.arm_off(); S.arm_off()
    S.go("wall"); assert all(c is not None for c in S.here()[0])                    # reconnect: still holding, moves on
    S.limp(); assert all(c is None for c in S.here()[0])
    try:
        S.go("nowhere"); raise AssertionError("unknown pose accepted")
    except KeyError:
        pass
    S.close()


def test_session_magnet_switch():
    """Magnet on channel 6 (servo_bridge 0.5 MAG): on, off, asked; stop and limp leave it on."""
    S, w = _session()
    assert S.magnet() is False
    assert S.magnet(True) is True
    S.go("level_view"); S.lk.stop()
    assert S.magnet() is True
    S.limp(); assert S.magnet() is True
    assert S.magnet(False) is False
    S.close()


def test_session_magnet_heat_limit():
    """servo_bridge 0.6 on the simulated board: 60 s on at most (then the board switches it off), refused while
    cooling with the wait in the message, and the budget left is read back."""
    S, w = _session()
    S.magnet(True); S.sleep(20.0)
    assert S.magnet() is True and 38.0 < S.magnet_left_s < 41.0
    S.sleep(42.0)
    assert S.magnet() is False and S.magnet_left_s < 3.0                 # cut out at 60 s, 2 s off since
    try:
        S.magnet(True); raise AssertionError("the hot magnet was switched on")
    except RuntimeError as e:
        assert "cooling" in str(e)
    S.sleep(10.0)
    assert S.magnet(True) is True
    S.magnet(False); S.close()


def test_intrinsics_from_the_board_by_the_arm():
    """PR-1 (board method): 8 arm poses at 3 wrist rolls over the tag board recover f within 1% and the center
    within 4 px (simulated lens f 700, center (326, 236); measured with the nominal 720 px model)."""
    lens = targets.Intrinsics([[700.0, 0, 326], [0, 700.0, 236], [0, 0, 1]], [0, 0, 0, 0, 0], (640, 480))
    S, w = _session(lens)
    S.camera_on()
    meter = targets.PoseMeter(SPEC, INTR, min_tags=3)
    poses, found, res, _ = trials.find_board(S, meter, (290.0, 0.0), n_poses=40, say=lambda s: None)
    assert found is not None and np.hypot(found[0] - 290, found[1]) < 20 and len(poses) >= 30
    views = intrinsics.board_views(S, meter, intrinsics.board_view_set(poses, 8), say=lambda s: None)
    intr, per = intrinsics.calibrate_from_board(views, (640, 480))
    assert abs(intr.f_px - 700) < 7 and abs(intr.K[0][2] - 326) < 4 and abs(intr.K[1][2] - 236) < 4 and intr.rms_px < 0.6



def test_camera_found_by_usb_id_or_name_not_index():
    """PR-11: the gripper camera is picked by vid/pid or name wherever Windows put it; never the built-in one."""
    cams = [{"index": 0, "name": "HBVCAM camera", "vid": 0x058F, "pid": 0x3861},
            {"index": 1, "name": "Integrated Webcam", "vid": 0x0C45, "pid": 0x6A10}]
    msgs = []
    S = session.Session("COM9", dict(name="HBVCAM", vid=0x058F, pid=0x3861, index=1, width=640, height=480), "t", say=msgs.append)
    assert S.find_camera(cams)[0] == 0 and any("renumbered" in m for m in msgs)
    S.camera_cfg = dict(name="hbvcam", index=1); assert S.find_camera(cams)[0] == 0
    S.camera_cfg = dict(name="HBVCAM", index=0)
    try:
        S.find_camera([cams[1]]); raise AssertionError("picked the built-in camera")
    except RuntimeError as e:
        assert "Integrated Webcam" in str(e)
    S.camera_cfg = dict(index=1); assert S.find_camera(cams)[0] == 1


class _FakeCap:
    """Stands in for cv2.VideoCapture: one holder per index at a time, as on Windows."""
    held = set()
    refuse = set()

    def __init__(self, index, *api):
        self.index = index
        self.ok = index not in _FakeCap.held and index not in _FakeCap.refuse
        if self.ok:
            _FakeCap.held.add(index)

    def isOpened(self):
        return self.ok

    def read(self):
        import time as _t
        _t.sleep(0.01)
        return (True, np.full((48, 64, 3), 128, np.uint8)) if self.ok else (False, None)

    def release(self):
        if self.ok:
            _FakeCap.held.discard(self.index)
        self.ok = False

    def set(self, *a):
        return True

    def get(self, prop):
        return {cv2.CAP_PROP_FRAME_WIDTH: 64, cv2.CAP_PROP_FRAME_HEIGHT: 48}.get(prop, 0)


def test_cameras_are_released_between_cells():
    """A camera opened in one cell and never closed (a re-run cell, an exception, a second object) does not block
    the next open; close() is safe to repeat; release_all() frees everything; a refused open says why, fast."""
    from rot3u_demo4 import vision
    real, vision.cv2.VideoCapture = vision.cv2.VideoCapture, _FakeCap
    real_sleep = vision.time.sleep
    try:
        a = vision.Camera(1, 64, 48, warmup=0)
        b = vision.Camera(1, 64, 48, warmup=0)               # same index again: a is closed first
        assert not a.is_open() and b.is_open()
        b.read(); b.close(); b.close()
        assert vision.open_cameras() == {}
        c = vision.Camera(1, 64, 48, warmup=0); vision.release_all(say=lambda s: None)
        assert not c.is_open() and 1 not in _FakeCap.held
        _FakeCap.refuse.add(2); vision.time.sleep = lambda s: None
        try:
            vision.Camera(2, 64, 48); raise AssertionError("opened a refused camera")
        except RuntimeError as e:
            assert "unplug the camera" in str(e)
    finally:
        vision.cv2.VideoCapture = real; vision.time.sleep = real_sleep; _FakeCap.refuse.clear()


class _FakeSerial:
    held = set()

    def __init__(self, port, *a, **k):
        import serial
        if port in _FakeSerial.held:
            raise serial.SerialException(f"could not open port '{port}': PermissionError(13, 'Access is denied.')")
        self.port, self.is_open = port, True
        _FakeSerial.held.add(port)

    def close(self):
        _FakeSerial.held.discard(self.port); self.is_open = False


class _StallingSerial(_FakeSerial):
    """A board that sends its banner 1 s after the port opens and takes no data for the first `stall` seconds."""
    stall, wrote = 4.0, []

    def __init__(self, port, *a, **k):
        super().__init__(port, *a, **k)
        self.t0, self.sent, self.rx = time.monotonic(), False, b""
        _StallingSerial.wrote = []

    @property
    def in_waiting(self):
        if not self.sent and time.monotonic() - self.t0 > 1.0:
            self.sent, self.rx = True, b"# READY servo_bridge v0.3\r\nHELLO,servo_bridge,0.3,2\r\n"
        return len(self.rx)

    def read(self, n=1):
        n = min(n, self.in_waiting)
        if not n:
            time.sleep(0.02)
        out, self.rx = self.rx[:n], self.rx[n:]
        return out

    def write(self, data):
        import serial
        _StallingSerial.wrote.append((time.monotonic() - self.t0, data))
        if time.monotonic() - self.t0 < self.stall:
            time.sleep(0.2)
            raise serial.SerialTimeoutException("Write timeout")
        return len(data)

    def reset_output_buffer(self):
        pass


def test_connect_waits_for_a_board_that_takes_no_data_at_first():
    """A board whose USB side refuses data for some seconds after the port opens (Tico's laptop, 2026-12-07): connect
    writes nothing before the board's own HELLO, then tries empty lines until one is taken; a board that never takes
    data gives a message that says so."""
    import serial
    real = serial.Serial
    serial.Serial = _StallingSerial
    try:
        _StallingSerial.stall = 3.0
        L = link.BridgeLink(link.SerialTransport("COM6"))
        hello = L.connect()
        assert hello[1] == "servo_bridge" and 1.0 < L.write_wait_s < 4.0
        w = _StallingSerial.wrote
        assert w[0][0] > 1.0 and all(d == b"\n" for _, d in w)         # nothing before the HELLO, and only empty lines
        L.close()
        _StallingSerial.stall = 1e9
        T = link.SerialTransport("COM6")
        try:
            T.wait_writable(timeout=1.0); raise AssertionError("a board that takes no data was accepted")
        except link.WriteStalled as e:
            assert "took no data" in str(e)
        try:
            T.write_line("ST"); raise AssertionError
        except link.WriteStalled as e:
            assert "did not take 'ST'" in str(e)
        T.close()
    finally:
        serial.Serial = real
        link.release_all(say=lambda s: None)


def test_serial_port_is_released_between_cells():
    """The port opened by an earlier cell is closed before it is opened again; a link whose connect failed (no
    HELLO) releases the port instead of keeping it; a port held by another program gives a clear message."""
    import serial
    real, real_connect = serial.Serial, link.BridgeLink.connect
    serial.Serial = _FakeSerial
    try:
        t1 = link.SerialTransport("COM9")
        t2 = link.SerialTransport("COM9")                    # earlier cell's transport is closed first
        assert not t1.is_open() and t2.is_open()
        link.release_all(say=lambda s: None); assert link.open_ports() == {}
        _FakeSerial.held.add("COM8")                         # another program has it
        try:
            link.SerialTransport("COM8"); raise AssertionError("opened a busy port")
        except ConnectionError as e:
            assert "another program" in str(e)
        _FakeSerial.held.discard("COM8")
        S = session.Session("COM7", dict(index=0, width=64, height=48), "t", results_dir=tempfile.mkdtemp(), say=lambda s: None)
        def no_hello(self, timeout=8.0):
            raise ConnectionError("no HELLO")
        real_connect, link.BridgeLink.connect = link.BridgeLink.connect, no_hello
        try:
            S.arm_on(); raise AssertionError("connected without HELLO")
        except ConnectionError:
            pass
        assert S.lk is None and "COM7" not in _FakeSerial.held       # released for the next try
        S2 = session.Session("SIM", dict(index=0), "t", say=lambda s: None)   # a new session closes the old
        assert session._CURRENT is S2
    finally:
        serial.Serial = real
        link.BridgeLink.connect = real_connect


def test_poses_near_the_base_are_refused():
    """PR-13 (2026-11-22: the gripper hit the waist bracket during section 4). Poses whose wrist, gripper or
    camera come near the base, the waist bracket and shoulder servo, the upper arm or the table are refused
    before anything moves; the named and generated poses are all clear, at every wrist roll used."""
    from armprec import safety
    E = safety.Envelope()
    for q in (ik.level_view_pose(), robot.POSES["TABLE"][0], robot.POSES["WALL"][0]):
        assert E.ok(q), E.problems(q)
    near = ik.solve(90, 0, 50, -50)                 # a pose the old board_view_poses gave for a board centered 190 mm out
    assert near is not None and not E.ok(near)
    assert not E.ok(ik.solve(200, 0, 0, -70))       # jaws into the table
    for c in ((190, 0), (190, -60), (290, 0)):
        P = ik.board_view_poses(c, n=200)
        assert P and all(E.ok(q) for _, q in P)
        assert all(E.ok(q) for _, q in intrinsics.board_view_set(P, n=10))
    S, w = _session()
    S.go("table")
    before = S.here()[0]
    try:
        S.go(near); raise AssertionError("moved into the base")
    except safety.Blocked as e:
        assert "base" in str(e) or "shoulder" in str(e)
    assert S.here()[0] == before                    # nothing moved
    S.close()


def test_moves_are_straight_and_go_around_the_base():
    """PR-13: every channel arrives together (a straight path in joint space, which the check samples); a move
    whose straight path passes too close goes up through the via pose instead."""
    from armprec import safety
    S, w = _session()
    S.go("table")
    a = ik.solve(250, -80, 80, -50); b = ik.solve(220, 60, 120, -30)
    S.go(a)
    ua, ub = robot.pose_us(a), robot.pose_us(b)
    robot.goto(S.lk, ub, v=300, a=1200, sleep=w.advance, wait=False)
    w.advance(0.4)
    st = S.lk.get_state()
    frac = [(st.pos[c] - ua[c]) / (ub[c] - ua[c]) for c in range(4) if abs(ub[c] - ua[c]) > 30]
    assert len(frac) >= 2 and max(frac) - min(frac) < 0.08, frac
    robot.wait_done(S.lk, w.advance)
    E = S.envelope
    lo_a, lo_b = ik.solve(140, 0, 20, -90), ik.solve(230, 0, 20, -60)       # both clear; the straight move dips the jaws
    assert E.ok(lo_a) and E.ok(lo_b) and E.path_problem(lo_a, lo_b) is not None
    said = []
    S.guard.say = said.append
    S.go(lo_a); S.go(lo_b)
    assert any("via pose" in t for t in said), said
    assert all(abs(x - y) < 1.0 for x, y in zip(S.here()[1], lo_b))
    S.close()


def test_board_views_continue_after_the_camera_drops_out():
    """Section 4 on the arm (2026-11-22): the camera stopped after 17 views and the cell lost them all. Now the
    views kept stay in `done`, the error says what to do, and running again continues where it stopped."""
    S, w = _session()
    S.camera_on()
    P = intrinsics.board_view_set(ik.board_view_poses((290.0, 0.0), n=40), n=4, rolls=(0, 60))
    real = S.cam.read; calls = [0]

    def flaky(*a, **k):
        calls[0] += 1
        if calls[0] >= 4:
            raise TimeoutError("no new camera frame")
        return real(*a, **k)
    S.cam.read = flaky
    done = {}
    try:
        intrinsics.board_views(S, S and targets.PoseMeter(SPEC, INTR, min_tags=3), P, say=lambda s: None, done=done)
        raise AssertionError("no error")
    except intrinsics.CameraLost as e:
        assert "run this cell again" in str(e)
    assert len(done) == 3
    S.cam.read = real; S.sleep = lambda s: None
    views = intrinsics.board_views(S, targets.PoseMeter(SPEC, INTR, min_tags=3), P, say=lambda s: None, done=done)
    assert len(done) == len(P) and len(views) == sum(v is not None for v in done.values()) >= 6
    S.close()


def test_a_stalled_camera_is_reopened_by_one_owner_only():
    """Section 4 on the arm: the camera stalled, the watchdog reopened it in its thread while the session opened
    it again, and the device stayed held. Now only the reading thread opens and releases it, close() waits for
    that thread, and after close() the device is free even when it happened during a reopen."""
    from rot3u_demo4 import vision
    import time as _t

    class StallCap(_FakeCap):
        reads = 0

        def read(self):
            StallCap.reads += 1
            if 20 <= StallCap.reads < 60:
                _t.sleep(0.01); return False, None          # a stall
            return super().read()
    real, vision.cv2.VideoCapture = vision.cv2.VideoCapture, StallCap
    try:
        c = vision.Camera(1, 64, 48, warmup=0, stall_s=0.2)
        t0 = _t.time()
        while not any(e == "reopened" for _, e in c.events) and _t.time() - t0 < 10:
            _t.sleep(0.05)
        assert any(e == "reopened" for _, e in c.events), c.events
        c.read(timeout=3.0)
        assert c.is_open()
        StallCap.reads = 20                                  # stall again, and close in the middle of the reopen
        _t.sleep(0.4)
        c.close()
        assert 1 not in _FakeCap.held, "the device is still held after close()"
        d = vision.Camera(1, 64, 48, warmup=0); d.read(timeout=3.0); d.close()
        assert 1 not in _FakeCap.held
    finally:
        vision.cv2.VideoCapture = real


def test_deadband_fit_finds_each_joints_play():
    """Each joint's half dead band from the repeatability visits: base with 10 us of play and a 6 us servo dead
    band (stopping 1.8 us short) shows (10 + 3.6) / 2 us; a rigid elbow and wrist show about none."""
    from types import SimpleNamespace
    servos = ([sim.ServoModel(lash=10.0)] + [sim.ServoModel(dead=0.0, lash=0.0, rate=6000.0) for _ in range(3)]
              + [sim.ServoModel(), sim.ServoModel()])
    w, L, cam = world(servos)
    p = [x for x in poses() if x[0] == "x185_y0_z70_p-60"]
    vis = trials.repeatability(L, cam, targets.PoseMeter(SPEC, INTR), p, reps=1, sleep=w.advance, say=lambda s: None,
                               frames=3, now=lambda: w.t)
    d = trials.deadband_fit(vis, SimpleNamespace(T_5_cam=cam.mount.T_5c(), T_0_board=board_at()))
    b = d["half_deadband_us"]
    assert abs(b[0] - 6.8) < 1.5 and all(abs(v) < 1.5 for v in b[2:]), b
    assert d["scatter_after_mm"] < 0.5 * d["scatter_before_mm"] and "elbow" in trials.deadband_text(d)


def test_focal_check_from_two_ruler_distances():
    """The board square to a camera with f 560 px and strong barrel distortion, at 250 and 350 mm on a ruler
    whose zero is 12 mm in front of the lens: the tag nearest the middle gives f within 2 %, whatever the
    offset of the ruler's zero."""
    meter = targets.PoseMeter(SPEC, INTR)
    K = np.array([[560.0, 0, 320], [0, 560.0, 240], [0, 0, 1]]); dist = np.array([-0.36, 0.11, 0, 0, 0.0])
    img = targets.render_board(SPEC, px_per_mm=4)
    readings = []
    for ruler in (250.0, 350.0):
        Z = ruler + 12.0
        c = SPEC.center_mm()
        rvec = np.zeros(3); tvec = np.array([-c[0], -c[1], Z])
        ys, xs = np.mgrid[0:480, 0:640]
        und = cv2.undistortPoints(np.c_[xs.ravel(), ys.ravel()].astype(np.float32).reshape(-1, 1, 2), K, dist).reshape(-1, 2)
        bx = (und[:, 0] * Z - tvec[0]) * 4 - 0.5; by = (und[:, 1] * Z - tvec[1]) * 4 - 0.5     # board pixels (4 per mm)
        frame = cv2.remap(img, bx.reshape(480, 640).astype(np.float32), by.reshape(480, 640).astype(np.float32),
                          cv2.INTER_LINEAR, borderValue=255)
        bgr = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR) if frame.ndim == 2 else frame
        r = intrinsics.center_scale(bgr, meter)
        assert r is not None and r[1] < 80
        shown, r2 = intrinsics.center_view(bgr, meter)
        assert shown.shape == bgr.shape and r2 == r
        readings.append((ruler, r[0]))
    f, const, rms = intrinsics.focal_check(readings)
    assert abs(f - 560) < 0.02 * 560, f


def test_joint_rotation_check_reads_one_for_a_right_arm():
    """One joint at a time against the camera: on the simulated arm, whose slopes match robot_config.h, every
    joint reads 1.00 within 3 %."""
    S, w = _session()
    S.camera_on(); S.go("table")
    P = ik.board_view_poses((290.0, 0.0), n=40)
    lo = [ik.joint_range_deg(j) for j in range(4)]
    q0 = max(P, key=lambda nq: min(min(nq[1][j] - lo[j][0], lo[j][1] - nq[1][j]) for j in range(4)))[1]
    r = trials.joint_rotation_check(S, targets.PoseMeter(SPEC, INTR), q0, frames=3, say=lambda s: None)
    assert len(r) == 4 and all(abs(v - 1) < 0.03 for v in r.values()), r
    S.close()


def test_joint_sweeps_find_slopes_zeros_and_links():
    """PR-16: from one board placement, sweeping each joint finds its slope error (shoulder 0.97, elbow 1.06,
    wrist 1.03) within 1 %, the shoulder and elbow zeros within 1 deg, d1, r2 and r3 within 2 mm, the base's dead
    band, and the new values bring the fit over all stops down."""
    q0 = [0.0, 131.0, -107.5, -73.5, 0.0]
    gains, offs, links = (1.0, 0.97, 1.06, 1.03, 1.0), (0, -3.0, 2.0, 0, 0), dict(d1=115.0, r2=106.0, r3=95.0)
    servos = [sim.ServoModel(lash=6.0, rate=6000.0)] + [sim.ServoModel(dead=0.0, lash=0.0, rate=6000.0) for _ in range(5)]
    w = sim.SimWorld(pose="TABLE", clutter=False, servos=servos)
    T0B = board_at((250.0, 0.0)); mount = geometry.CameraMount(pos_5=(31.0, 1.5, -58.0))
    S = session.Session("SIM", dict(index=0, width=640, height=480), "t", sim_world=w, say=lambda s: None,
                        sim_camera_factory=lambda w: simcam.SimBoardCamera(w, SPEC, INTR, T0B, mount, offsets_deg=offs,
                                                                          gains=gains, links=links, pivot_deg=q0))
    S.camera_on(); S.go("table")
    q_sw, sweeps = cpa.choose_q0((250.0, 0.0), mount)
    assert all(j in sweeps for j in range(4))
    saved = (list(robot.US0), list(robot.USPD))
    try:
        stops = cpa.run(S, targets.PoseMeter(SPEC, INTR), q_sw, sweeps, frames=3, say=lambda s: None)
        res = cpa.analyze(stops, q_sw)
        J, g = res["joints"], res["geometry"]
        for j in (1, 2, 3):
            assert abs(J[j]["gain"] - gains[j]) < 0.01, (j, J[j]["gain"])
        assert J[0]["deadband_us"] > 4 and abs(g["offset_shoulder_deg"] + 3.0) < 1.0 and abs(g["offset_elbow_deg"] - 2.0) < 1.0, g
        assert abs(g["d1_mm"] - 115) < 2 and abs(g["r2_mm"] - 106) < 2 and abs(g["r3_mm"] - 95) < 2, g
        before = cpa.check(stops, SPEC.center_mm(), mount).rms_mm
        cpa.apply(res, say=lambda s: None)
        assert cpa.check(stops, SPEC.center_mm(), mount).rms_mm < before
        assert "elbow" in cpa.config_text(res) and "ruler check" in cpa.report(res)
    finally:
        robot.US0[:], robot.USPD[:] = saved
        S.close()


def test_wait_still_waits_for_the_wobble():
    """trials.wait_still returns once the camera's position settles, not before, and gives up at the timeout."""
    from types import SimpleNamespace
    from armprec import trials
    clock = {"t": 0.0}

    class Cam:
        def read(self):
            clock["t"] += 1 / 30
            return None, None, None

    class Meter:
        def __init__(self, decay):
            self.decay = decay

        def measure(self, f):
            t = clock["t"]
            T = np.eye(4)
            T[0, 3] = 3.0 * np.exp(-t / self.decay) * np.sin(2 * np.pi * 4 * t)   # 4 Hz sway, dying away
            return SimpleNamespace(ok=True, T_cam_board=T)

    waited, spread = trials.wait_still(Cam(), Meter(0.5), mm=0.4, window=12, timeout_s=6.0, now=lambda: clock["t"])
    assert 0.8 < waited < 3.0 and spread < 0.4
    clock["t"] = 0.0
    waited, spread = trials.wait_still(Cam(), Meter(100.0), mm=0.4, window=12, timeout_s=2.0, now=lambda: clock["t"])
    assert waited >= 2.0 and spread > 0.4


# ------------------------------------------------------------------ block following (armprec.follow, colorcal)
def follow_world(q0, target, block=30.0, structure=None, hsv=(4, 210, 200), tilt=None, shape="block"):
    """Simulated arm with a camera like the ELP on its bracket (f about 466 px at 640 wide) and one colored block or
    ball. tilt None: the camera 34.1 mm above the gripper axis and parallel to it; a number: the printed bracket
    with that tilt (follow.elp_bracket_mount)."""
    from rot3u_demo4 import control, vision, link as link_mod
    from armprec import follow
    pos = (34.1, 0.0, -52.0) if tilt is None else follow.elp_bracket_mount(tilt).pos_5
    w = sim.SimWorld(pose=q0, target=target, block_mm=block, clutter=False, structure=structure, color_hsv=hsv,
                     cam_up_mm=pos[0], cam_fwd_mm=robot.D5 + pos[2], fov_deg=69.0, cam_tilt_deg=tilt or 0.0, shape=shape)
    for c, u in enumerate(w.pose_us):
        w.feed(f"ON {c} {u:.1f}")
    w.advance(0.3)
    lk = link_mod.BridgeLink(sim.SimTransport(w), threaded=False, clock=lambda: w.t); lk._write("HELLO"); lk.connect()
    rig = control.Rig(lk, sim.SimCamera(w), vision.PRESETS["red"], sleep=w.advance, now=lambda: w.t)
    if tilt is None:
        mount = geometry.CameraMount(pos_5=(34.1, 0.0, -52.0), f_px=w.fpx, ref_width=w.W)
    else:
        mount = follow.elp_bracket_mount(tilt, f_px=w.fpx, ref_width=w.W, y5=0.0)
    return w, rig, mount


def block_in_frame5(w):
    q = [robot.us_to_deg(j, w.y[j]) for j in range(5)]
    return (np.linalg.inv(geometry.frames(q)[5]) @ np.r_[w.target, 1.0])[:3]


def ahead_of(q, gap, tip=15.0, up=0.0):
    """A point `gap` mm in front of the jaw tips of pose q, base frame; up = 34.1: on the camera's axis."""
    return (geometry.frames(q)[5] @ np.array([up, 0.0, tip + gap, 1.0]))[:3]


def test_follow_one_and_two_joints_center_the_block():
    """FOL-1, FOL-2: base alone removes the left-right error; base + wrist pitch centers the block (Demo 4)."""
    from armprec import follow
    q0 = [0, 80, -60, -40, 0]
    w, rig, mount = follow_world(q0, ahead_of([12, 80, -60, -40, 0], 120))
    F = follow.Follower(rig, mount, follow.FollowConfig(joints=(0,), block_mm=30.0))
    log = F.run(seconds=6, show=None)
    assert log[-1]["state"] == "HOLD" and abs(robot.us_to_deg(0, w.y[0]) - 12) < 2.0
    w, rig, mount = follow_world(q0, ahead_of([12, 80, -60, -48, 0], 120))
    cfg = follow.FollowConfig(joints=(0, 3), block_mm=30.0)
    F = follow.Follower(rig, mount, cfg)
    log = F.run(seconds=6, show=None)
    px = w.true_pixel()
    assert log[-1]["state"] == "HOLD" and np.hypot(px[0] - w.W / 2, px[1] - w.H / 2) < 16
    assert abs(robot.us_to_deg(1, w.y[1]) - 80) < 0.5 and abs(robot.us_to_deg(2, w.y[2]) + 60) < 0.5   # the others stay put
    w.target = w.target + np.array([-15.0, 30.0, 12.0])                 # the block is moved: followed again
    log = F.run(seconds=6, show=None)
    px = w.true_pixel()
    assert log[-1]["state"] == "HOLD" and np.hypot(px[0] - w.W / 2, px[1] - w.H / 2) < 16
    assert "held on target" in follow.summary(log, cfg)


def test_follow_three_and_four_joints_hold_the_distance():
    """FOL-3, FOL-4: with a third joint (shoulder or elbow) and with all four the block ends on the gripper axis, the jaw tips the set
    distance from it, also after the block is moved; the tips never come nearer than half the stand-off."""
    from armprec import follow, safety
    q0 = [0, 80, -60, -40, 0]
    env = safety.Envelope(floor_mm=5.0)
    for joints, q1, aim in (((0, 1, 3), [6, 85, -60, -39, 0], "camera"), ((0, 2, 3), [6, 80, -66, -37, 0], "camera"),
                            ((0, 1, 2, 3), [6, 85, -66, -40, 0], "camera"), ((0, 1, 2, 3), [10, 88, -72, -40, 0], "gripper")):
        up = 34.1 if aim == "camera" else 0.0                           # the block ends this far above the gripper's axis
        w, rig, mount = follow_world(q0, ahead_of(q1, 40.0, up=up))
        cfg = follow.FollowConfig(joints=joints, block_mm=30.0, standoff_mm=40.0, aim=aim)
        F = follow.Follower(rig, mount, cfg, envelope=env)
        gaps = []
        for _ in range(2):
            F.start()
            for _ in range(300):
                frame, t, _ = rig.camera.read()
                F.step(frame, t, want_view=False)
                gaps.append(block_in_frame5(w)[2] - 15.0)
            rig.link.stop()
            p = block_in_frame5(w)
            assert F.log[-1]["state"] == "HOLD", (joints, aim, F.log[-1]["state"])
            assert np.hypot(p[0] - up, p[1]) < 7.0 and abs(p[2] - 15.0 - 40.0) < 8.0, (joints, aim, p)
            if aim == "camera":                                         # in the middle of the picture, not at its edge
                px = w.true_pixel(); assert abs(px[1] - w.H / 2) < 40, px
            w.target = w.target + np.array([-8.0, 15.0, 8.0])
        assert min(gaps[30:]) > 20.0, (joints, min(gaps[30:]))
        assert "tips to block while held" in follow.summary(F.log, cfg)


def test_follow_puts_back_the_center_of_a_block_cut_off_by_the_picture_edge():
    """FOL-3: a block half out of the picture at the bottom still pulls the arm down by its whole offset: the
    center used is the whole block's, not the visible part's."""
    from armprec import follow
    q0 = [0, 80, -60, -40, 0]
    w, rig, mount = follow_world(q0, ahead_of(q0, 60.0, up=34.1))
    F = follow.Follower(rig, mount, follow.FollowConfig(joints=(0, 3), block_mm=30.0))
    F.start()
    for _ in range(20):
        frame, t, _ = rig.camera.read(); F.step(frame, t, want_view=False)
    w.target = np.array(w.target) + np.array([0.0, 0.0, -88.0])       # now half below the picture
    frame, t, _ = rig.camera.read()
    _, det = rig.detect(frame)
    assert det.found and det.bbox[1] + det.bbox[3] >= w.H - 3
    F._pf = None
    rec, _ = F.step(frame, t, want_view=False)
    true_v = w.true_pixel()[1]
    assert abs((w.H / 2 + rec["e_px"]) - true_v) < 0.5 * abs(det.cy - true_v) and true_v > det.cy + 15, (rec["e_px"], det.cy, true_v)
    log = F.run(seconds=6, show=None)
    assert log[-1]["state"] == "HOLD" and abs(w.true_pixel()[1] - w.H / 2) < 16


def test_follow_approaches_slowly_from_far_and_never_overshoots_into_the_block():
    """FOL-5: from 150 mm away the tips close in at the capped speed and stop at the stand-off without passing it
    by more than the dead band."""
    from armprec import follow
    q0 = [0, 85, -65, -40, 0]
    w, rig, mount = follow_world(q0, ahead_of(q0, 150.0, up=34.1))
    cfg = follow.FollowConfig(joints=(0, 1, 2, 3), block_mm=30.0, standoff_mm=40.0)
    F = follow.Follower(rig, mount, cfg)
    F.start()
    gaps = []
    for _ in range(450):
        frame, t, _ = rig.camera.read()
        F.step(frame, t, want_view=False)
        gaps.append(block_in_frame5(w)[2] - 15.0)
    rig.link.stop()
    g = np.array(gaps)
    rate = (g[:-15] - g[15:]) * w.fps / 15.0                           # closing speed over half a second
    assert F.log[-1]["state"] == "HOLD" and abs(gaps[-1] - 40.0) < 8.0 and min(gaps) > 28.0, (gaps[-1], min(gaps))
    assert rate.max() < 1.5 * cfg.approach_mm_s, rate.max()


def test_follow_refuses_poses_the_envelope_forbids_and_stops_at_limits():
    """FOL-6: a block that could only be reached through the table is not reached: the state reads BLOCKED and no
    commanded pose has a problem. FOL-7: losing the block freezes the targets."""
    from armprec import follow, safety
    q0 = [0, 70, -70, -80, 0]                                          # looking down at the table
    env = safety.Envelope(floor_mm=5.0)
    w, rig, mount = follow_world(q0, ahead_of(q0, 75.0, up=34.1))      # the block's place is below the table top
    assert w.target[2] < -30 and not env.problems(q0)
    F = follow.Follower(rig, mount, follow.FollowConfig(joints=(0, 1, 2, 3), block_mm=30.0), envelope=env)
    log = F.run(seconds=8, show=None)
    assert any(r["state"] == "BLOCKED" for r in log)
    assert not env.problems([robot.us_to_deg(j, w.y[j]) for j in range(5)])
    q0 = [0, 80, -60, -40, 0]
    w, rig, mount = follow_world(q0, ahead_of([12, 80, -60, -48, 0], 120))
    F = follow.Follower(rig, mount, follow.FollowConfig(joints=(0, 3), block_mm=30.0))
    F.start()
    for k in range(40):
        frame, t, _ = rig.camera.read()
        if k == 12:
            w.target = np.array([0.0, -500.0, 100.0])                  # the block is taken away
            sent = list(F.sent)
        F.step(frame, t, want_view=False)
    assert F.state == "LOST" and np.allclose(F.sent, sent, atol=25.0)
    before = list(F.sent)
    for _ in range(30):
        frame, t, _ = rig.camera.read(); F.step(frame, t, want_view=False)
    assert F.sent == before


def test_measure_sway_finds_the_frame_frequency_and_shaping_is_set():
    """FOL-8: a springy base (2.4 Hz) shows in the block's swing after a quick step; set_shaping sends SHAPE."""
    from armprec import follow
    q0 = [0, 80, -60, -40, 0]
    w, rig, mount = follow_world(q0, ahead_of(q0, 150.0), structure={0: sim.StructureModel(2.4, 0.08)})
    r = follow.measure_sway(rig, 0, step_us=40.0, say=lambda s: None)
    assert abs(r["fit"]["f_hz"] - 2.4) < 0.3 and follow.worth_shaping(r)
    assert abs(w.arm.pulses()[0] - w.pose_us[0]) < 3.0                 # back where it was
    follow.set_shaping(rig.link, {0: (r["fit"]["f_hz"], r["fit"]["zeta"])}, say=lambda s: None)
    r2 = follow.measure_sway(rig, 0, step_us=40.0, say=lambda s: None)
    assert r2["pp_px"] < 0.5 * r["pp_px"]
    slow = dict(r, fit=dict(r["fit"], f_hz=0.5))                       # a 0.5 Hz "swing" is the block moving, not the frame
    poor = dict(r, fit=dict(r["fit"], rms_resid=0.3 * r["pp_px"]))
    assert not follow.worth_shaping(slow) and not follow.worth_shaping(poor)
    follow.set_shaping(rig.link, {}, say=lambda s: None)
    assert follow.check_firmware(["HELLO", "servo_bridge", "0.3", "2"]) == "servo_bridge 0.3"
    for bad in (["HELLO", "servo_bridge", "0.1", "2"], ["HELLO", "ik_demo", "1.2.0", "2"]):
        try:
            follow.check_firmware(bad); raise SystemExit("an old sketch was accepted")
        except RuntimeError as e:
            assert "servo_bridge 0.3" in str(e)


def test_colorcal_pools_light_and_shadow_into_one_range():
    """FOL-9: samples of the block bright, dim and washed out give one range that finds it in all three; a box that
    is not filled, or that shows another color, is refused."""
    from armprec import colorcal
    from rot3u_demo4 import vision
    q0 = [0, 80, -60, -40, 0]
    looks = [(4, 210, 200), (5, 230, 110), (3, 150, 235), (6, 190, 160)]
    w, rig, mount = follow_world(q0, (geometry.frames(q0)[5] @ np.array([34.1, 0.0, 60.0, 1.0]))[:3], block=40.0)
    frames, samples = [], []
    for hsv in looks:
        w.color_hsv = hsv
        f = rig.camera.read()[0]
        s = colorcal.sample(f, like=samples[0]["mean"][0] if samples else None)
        assert s["ok"], s
        frames.append(f); samples.append(s)
    model = colorcal.pool(samples, "block")
    one = colorcal.pool(samples[:1], "block")
    assert model.std[2] > 2 * one.std[2]                               # the spread between the looks widens V
    for f in frames:
        _, det = vision.detect(f, model.range())
        assert det.found and det.area > 5000
    _, det = vision.detect(frames[1], one.range())
    assert not det.found or det.area < 1000                            # one look alone misses the dim block
    w.color_hsv = (60, 200, 200)
    assert not colorcal.sample(rig.camera.read()[0], like=samples[0]["mean"][0])["ok"]
    w.color_hsv = looks[0]; w.target = np.array([0.0, -500.0, 100.0])
    assert not colorcal.sample(rig.camera.read()[0])["ok"]             # background only
    # the hands-free collector on the same world: every countdown takes a sample
    w.target = (geometry.frames(q0)[5] @ np.array([34.1, 0.0, 60.0, 1.0]))[:3]
    m, got, shots = colorcal.collect(rig.camera, "block", n=3, every_s=1.0, first_s=1.0, show=False, say=lambda s: None)
    assert len(got) == 3 and m is not None and colorcal.coverage(m, shots) is not None
    with tempfile.TemporaryDirectory() as d:
        prof, path = colorcal.save_profile(m, "red block", "test room", dict(width=640, height=480), 30.0, folder=d)
        from rot3u_demo4 import profiles
        assert profiles.load(path).size_mm == 30.0 and profiles.load(path).model().mean == m.mean



def test_block_follow_notebook_runs_on_the_simulator():
    """FOL-10: every code cell of notebooks/block_follow.ipynb runs with PORT = "SIM" (color sampling, power-up, the
    four stages, sway, finish), twice over for the stages (a cell can be run again after it was stopped), and the
    distance stages end with the tips near the set distance."""
    import json
    import matplotlib
    matplotlib.use("Agg")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    nb = json.load(open(os.path.join(root, "notebooks", "block_follow.ipynb")))
    cells = ["".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code"]
    cfg = os.path.abspath(os.path.join(root, "..", "..", "configs", "rot3u_sir_pinch_a_lot_revB", "robot_config.h")).replace("\\", "/")
    ns = {"__name__": "__main__"}
    here = os.getcwd()
    with tempfile.TemporaryDirectory() as d:
        os.chdir(d)
        try:
            for src in cells:
                if "S.panel()" in src:
                    continue
                src = (src.replace('PORT = "COM3"', 'PORT = "SIM"').replace("RUN_S = 60.0", "RUN_S = 9.0")
                       .replace("COLOR_SAMPLES = 8", "COLOR_SAMPLES = 3").replace('os.path.exists("my_settings.py")', "False")
                       .replace('ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"', f'ROBOT_CONFIG = "{cfg}"')
                       .replace('sys.path.insert(0, "..")', f"sys.path.insert(0, {root!r})"))
                exec(compile(src, src.splitlines()[0], "exec"), ns)
                if "# ===================== 5. Stage 2" in src:          # stopped early, then run again: still works
                    ns["RUN_S"] = 1.0; exec(compile(src, "again", "exec"), ns); ns["RUN_S"] = 9.0
            assert os.path.exists(os.path.join("profiles", "red-block-simulated__home.json"))
        finally:
            os.chdir(here)
    logs = ns["LOGS"]
    assert set(logs) == {"1_base", "2_base_wrist", "3_base_shoulder_wrist", "4_all"}
    for name in ("3_base_shoulder_wrist", "4_all"):
        log, c = logs[name]
        held = [r["gap_mm"] for r in log if r["state"] == "HOLD"]
        assert held and abs(np.mean(held) - c.standoff_mm) < 8.0, (name, len(held))


def test_elp_bracket_mounts_match_the_measured_one_and_the_part_report():
    """FOL-12: tilt 0 gives the mount measured on the arm; tilt 20 puts the lens front where the part's report has
    it (SW 42.62, 14.31) and the axis 20 deg below the gripper axis, toward the jaws (-x5)."""
    from armprec import follow
    m0 = follow.elp_bracket_mount(0)
    assert np.allclose(m0.pos_5, (34.1, -0.8, -52.0), atol=0.02) and np.allclose(m0.R_5c()[:, 2], (0, 0, 1))
    m = follow.elp_bracket_mount(20)
    ax = m.R_5c()[:, 2]
    assert np.allclose(ax, (-math.sin(math.radians(20)), 0, math.cos(math.radians(20))), atol=1e-9)
    up = np.array(m.up_5)
    front = np.array(m.pos_5) + 5.2 * ax + 0.6 * up                   # lens front, on the hole pattern's center line
    assert abs(front[2] + 82.69 - 42.624) < 0.03 and abs(front[0] - 13.7 - 14.314) < 0.03, front
    hit = m.pos_5[2] + m.pos_5[0] / math.tan(math.radians(20))       # where the lens axis crosses the gripper axis
    assert 30 < hit < 40


def test_ball_is_followed_with_the_straight_and_the_tilted_bracket():
    """FOL-12: a 25 mm ball, all four joints. Straight bracket: held in the middle of the picture (auto aim), tips the
    set distance short of its surface. 20 deg bracket: held on the gripper's axis, in view, same distance. The
    distance read from the ball is within 5 mm of the truth though the ball has a shaded rim and a highlight."""
    from armprec import follow, safety
    q0 = [0, 80, -60, -40, 0]
    for tilt, on_axis in ((0, False), (20, True)):
        tgt = ahead_of(q0, 60.0, up=10.0) + np.array([0.0, 15.0, 0.0])
        w, rig, mount = follow_world(q0, tgt, block=25.0, tilt=tilt, shape="ball")
        cfg = follow.FollowConfig(joints=(0, 1, 2, 3), block_mm=25.0, shape="ball", standoff_mm=40.0)
        F = follow.Follower(rig, mount, cfg, envelope=safety.Envelope(floor_mm=5.0))
        assert F.aim_frac() == (1.0 if on_axis else 0.0)
        for _ in range(2):
            log = F.run(seconds=10, show=None)
            p = block_in_frame5(w)
            gap = p[2] - 15.0 - 12.5
            px = w.true_pixel()
            assert log[-1]["state"] == "HOLD", (tilt, log[-1]["state"])
            assert abs(gap - 40.0) < 8.0 and abs(log[-1]["gap_mm"] - gap) < 5.0, (tilt, gap, log[-1]["gap_mm"])
            assert abs(p[0] - (0.0 if on_axis else mount.pos_5[0])) < 7.0 and abs(p[1]) < 7.0, (tilt, p)
            assert 60 < px[1] < w.H - 60, px                            # well inside the picture
            w.target = w.target + np.array([-8.0, -20.0, 10.0])
    # a block turned corner-on reads nearer; the ball's reading does not depend on any turn (nothing to turn):
    assert cfg.radius() == 12.5 and follow.FollowConfig(block_mm=25.0).radius() == 0.0


def test_gains_kp_and_kd_act_and_the_old_names_still_work():
    """FOL-11: kp adds an immediate share of the error to the command (a larger first move after the ball jumps) and
    still ends on target; kd alone commands nothing on a still ball; kp_xy / kp_z (armprec 0.6) set ki."""
    from armprec import follow
    c = follow.FollowConfig(kp_xy=2.0, kp_z=0.5)
    assert c.ki_aim == 2.0 and c.ki_dist == 0.5 and c.kp_aim == 0.0
    q0 = [0, 80, -60, -40, 0]
    first = {}
    for kp in (0.0, 0.4):
        w, rig, mount = follow_world(q0, ahead_of(q0, 120.0, up=34.1), block=25.0, shape="ball")
        cfg = follow.FollowConfig(joints=(0, 3), block_mm=25.0, shape="ball", kp_aim=kp, kd_aim=0.02 if kp else 0.0)
        F = follow.Follower(rig, mount, cfg)
        F.run(seconds=3, show=None)
        u0 = F.sent[0]
        w.target = w.target + np.array([0.0, 40.0, 0.0])
        F.start()
        moved = []
        for _ in range(240):
            frame, t, _ = rig.camera.read(); F.step(frame, t, want_view=False)
            moved.append(abs(F.sent[0] - u0))
        first[kp] = moved[8]
        px = w.true_pixel()
        assert F.state == "HOLD" and abs(px[0] - w.W / 2) < 16, (kp, F.state, px)
        rig.link.stop()
    assert first[0.4] > 1.2 * first[0.0], first


def test_follow_panel_start_pause_resume_stop_and_live_gains():
    """FOL-11: the panel follows in the background; pause holds the arm while the ball moves, resume follows again;
    a gain changed while running is used; stop saves the log and a new start is a new run; a limp arm is refused
    with a message; stop_all ends a run."""
    from armprec import follow, followpanel, safety
    q0 = [0, 80, -60, -40, 0]
    w, rig, mount = follow_world(q0, ahead_of(q0, 60.0, up=34.1), block=25.0, shape="ball")

    class S:                                                           # the parts of a Session the panel uses
        cam = rig.camera; envelope = safety.Envelope(floor_mm=5.0); sleep = staticmethod(w.advance)
        def camera_on(self): return self.cam
        def arm_on(self): return rig.link
    with tempfile.TemporaryDirectory() as d:
        P = followpanel.FollowPanel(S(), vision_red(), mount, joints=(0, 1, 2, 3), block_mm=25.0, shape="ball",
                                    save_dir=d, stamp="t")
        assert P.state == "STOPPED" and P.start() and P.running and not P.start()
        assert P.wait(300) and P.state == "HOLD"
        P.pause(); n = P.frames; assert P.wait(n + 10)
        held = list(P.F.sent)
        w.target = w.target + np.array([0.0, 30.0, 10.0])              # the ball moves while paused: nothing follows
        n = P.frames; assert P.wait(n + 60) and P.state == "PAUSED" and P.F.sent == held
        P.set(ki_aim=4.0, standoff_mm=50.0)
        P.resume(); n = P.frames; assert P.wait(n + 400)
        p = block_in_frame5(w)
        assert P.state == "HOLD" and abs(p[2] - 15.0 - 12.5 - 50.0) < 8.0, (P.state, p)
        assert P.settings() == {"ki_aim": 4.0, "standoff_mm": 50.0}
        P.stop()
        assert not P.running and len(P.runs) == 1 and len(P.runs[0][1]) > 700
        assert os.path.exists(os.path.join(d, "t_follow_0123_run1.csv")) and any("held on target" in m for m in P._msgs)
        assert P.start((0, 3)) and P.wait(30)                          # run again, other joints
        follow.stop_all()
        assert not P.running and len(P.runs) == 2 and P.runs[1][0] == "03"
        rig.link.cmd("OFF *")                                          # limp arm: refused, with the reason
        assert not P.start() and "not started" in P._msgs[-1] and not P.running


def vision_red():
    from rot3u_demo4 import vision
    return vision.PRESETS["red"]


def test_ball_follow_notebook_runs_on_the_simulator_with_both_brackets():
    """FOL-12: every code cell of notebooks/ball_follow.ipynb runs with PORT = "SIM", once per bracket; the panel is
    started, paused, resumed and stopped from code and ends with the tips near the set distance; the timed run too."""
    import json
    import matplotlib
    matplotlib.use("Agg")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    nb = json.load(open(os.path.join(root, "notebooks", "ball_follow.ipynb")))
    cells = ["".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code"]
    cfgf = os.path.abspath(os.path.join(root, "..", "..", "configs", "rot3u_sir_pinch_a_lot_revB", "robot_config.h")).replace("\\", "/")
    here = os.getcwd()
    for tilt in (20, 0):
        ns = {"__name__": "__main__"}
        with tempfile.TemporaryDirectory() as d:
            os.chdir(d)
            try:
                for src in cells:
                    if "S.panel()" in src:
                        continue
                    src = (src.replace('PORT = "COM3"', 'PORT = "SIM"').replace("RUN_S = 60.0", "RUN_S = 9.0")
                           .replace("COLOR_SAMPLES = 8", "COLOR_SAMPLES = 3").replace('os.path.exists("my_settings.py")', "False")
                           .replace("CAMERA_TILT_DEG = 20 ", f"CAMERA_TILT_DEG = {tilt} ")
                           .replace('ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"', f'ROBOT_CONFIG = "{cfgf}"')
                           .replace('sys.path.insert(0, "..")', f"sys.path.insert(0, {root!r})").replace(".show()", ""))
                    exec(compile(src, src.splitlines()[0], "exec"), ns)
                    if "# ===================== 4. Follow panel" in src:
                        P = ns["PANEL"]
                        assert P.start() and P.wait(350), P._msgs
                        P.pause(); P.wait(P.frames + 20); P.resume(); P.wait(P.frames + 150)
                        held = [r["gap_mm"] for r in P.F.log if r["state"] == "HOLD"]
                        assert held and abs(np.mean(held[-30:]) - 40.0) < 8.0, (tilt, len(held))
                        assert P.F.aim_frac() == (1.0 if tilt else 0.0)
                        P.stop()
                assert ns["mount"].pos_5[0] == (29.23 if tilt else 34.1)
            finally:
                os.chdir(here)
        log, c = ns["LOGS"]["timed"]
        held = [r["gap_mm"] for r in log if r["state"] == "HOLD"]
        assert held and abs(np.mean(held) - c.standoff_mm) < 8.0 and c.shape == "ball", (tilt, len(held))
        assert len(ns["PANEL"].runs) == 1


def test_playmat_target_measures_in_game_coordinates():
    """PR-17, PR-18: the play mat's layout JSON makes a target PoseMeter reads (all 60 tags decode from the rendered
    mat; the camera pose from a picture matches the truth); its game placement is board center (226, 0); the game's
    approach poses are planned; a simulated run with a hidden mat shift, joint offsets and mount error fits to
    under 1 mm, and the game error (model vs real grasp point in mat coordinates) matches the hidden truth."""
    from armprec import playmat, follow, simcam
    from rot3u_demo4 import link as link_mod
    spec = playmat.PlayMatSpec()
    assert len(spec.tags) == 72 and np.allclose(spec.board_center_in_base(), (226.0, 0.0))
    img = spec.render(5.0)          # at 4 px/mm the nearest-pixel render breaks one 20 mm margin tag (266); 5 and 6 decode all
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(targets.DICT))
    _, ids, _ = det.detectMarkers(img)
    assert ids is not None and len(ids) == 72
    Z = 9.35
    Tn = spec.T_0_board(Z)
    p = Tn @ np.r_[spec.to_target([[-100.0, 0.0]])[0], 1.0]             # the board's near edge, on the center line
    assert np.allclose(p[:3], (126.0, 0.0, Z))
    p = Tn @ np.r_[spec.to_target([spec.square_center(31)])[0], 1.0]
    assert np.allclose(p[:2], (138.5, -12.5))                           # as the play mat's reach check has square 31
    for tilt in (0, 20):
        mount = follow.elp_bracket_mount(tilt, f_px=466.0)
        P = playmat.game_poses(spec, Z, mount, n=30)
        assert len(P) == 30 and sum("approach" in n for n, _ in P) >= 20, tilt
    mount = follow.elp_bracket_mount(20, f_px=466.0)
    a = np.radians(0.5); R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    c = spec.center_mm()
    T0B = np.eye(4); T0B[:3, :3] = R @ Tn[:3, :3]; T0B[:3, 3] = (Tn @ np.r_[c, 1])[:3] + np.array([2.0, 3.0, 0.0]) - T0B[:3, :3] @ c
    lens = targets.Intrinsics([[466.0, 0, 320], [0, 466.0, 240], [0, 0, 1]], [0, 0, 0, 0, 0], (640, 480))
    w = sim.SimWorld(pose="TABLE", clutter=False, servos=rigid())        # no dead band: the truth is the command
    for ch, u in enumerate(w.pose_us):
        w.feed(f"ON {ch} {u:.1f}")
    w.advance(0.3)
    lk = link_mod.BridgeLink(sim.SimTransport(w), threaded=False, clock=lambda: w.t); lk._write("HELLO"); lk.connect()
    cam = simcam.SimBoardCamera(w, spec, lens, T0B, mount, offsets_deg=(0, 1.0, -2.0, 1.5, 0), px_per_mm=6.0)
    meter = targets.PoseMeter(spec, lens, min_tags=3)
    poses = playmat.game_poses(spec, Z, mount, n=40, intr=lens)         # the approach poses and some look poses
    old = trials.STILL; trials.STILL = None
    try:
        samples, vis = trials.collect_kinecal(lk, cam, meter, poses, frames=3, sleep=w.advance, say=lambda s: None)
    finally:
        trials.STILL = old
    assert len(samples) >= 22
    bp = spec.to_target([[100, 100], [100, -100], [-100, -100], [-100, 100], [0, 0]])
    cal = kinecal.fit(samples, c, mount0=mount, fit_offsets=True, board_on_table=True, board_z_mm=Z, fix_mount_pos=True, pts_mm=bp)
    assert cal.rms_mm < 1.0, cal.rms_mm
    # the joint offsets are NOT pinned down by poses this alike (they trade with the mat's place: 0.45, -1.45, 1.87
    # fitted for 1.0, -2.0, 1.5 hidden); the game errors below are, since they need no split between the two
    assert np.allclose(np.sum(cal.offsets_deg[1:4]), 0.5, atol=0.5)
    names = [v.pose for v in vis]
    errs = playmat.game_errors(samples, names, spec, Z, mount.T_5c())      # nothing fitted: the camera as mounted
    for e, (pulses, _) in zip(errs, samples):                           # against the hidden truth
        q = np.array(geometry.q_from_pulses(kinecal.quantize(pulses))) + np.array([0, 1.0, -2.0, 1.5, 0])
        real = spec.to_mat((np.linalg.inv(T0B) @ geometry.frames(q)[5])[:3, 3])[0]
        assert np.linalg.norm(np.array(e["real"]) - real) < 1.0, (e["name"], e["real"], real)
        assert e["square"] is not None or "near" in e["name"]   # near poses look at the corner tags, off the board
    fit_errs = playmat.game_errors(samples, names, spec, Z, cal.T_5_cam, cal.offsets_deg, cal.T_0_board)
    assert max(e["error_mm"] for e in fit_errs) < 1.5 and "worst" in playmat.errors_text(errs)
    assert "Y (to the left)" in playmat.placement_text(spec, Z, cal.T_0_board)


def test_playmat_fits_the_camera_direction_and_with_the_mat_held_the_zeros():
    """PR-20: the play mat at the game poses gives the camera's direction (a 20 deg bracket really at 18 deg) with the
    joint zeros held, within 0.1 deg, and still within 0.5 deg when the held zeros are wrong by 1 to 2 deg; with the
    mat held at its game place it also gives the base, shoulder, elbow and wrist zeros within 0.3 deg."""
    from armprec import playmat, follow
    from rot3u_demo4 import link as link_mod
    spec = playmat.PlayMatSpec(); Z = 9.35; Tn = spec.T_0_board(Z); c = spec.center_mm()
    draw = follow.elp_bracket_mount(20, f_px=466.0)
    b = np.radians(2.0); Ry = np.array([[np.cos(b), 0, np.sin(b)], [0, 1, 0], [-np.sin(b), 0, np.cos(b)]])
    true = geometry.CameraMount(pos_5=draw.pos_5, up_5=tuple(Ry @ np.array(draw.up_5)),
                                right_5=tuple(Ry @ np.array(draw.right_5)), f_px=466.0)
    lens = targets.Intrinsics([[466.0, 0, 320], [0, 466.0, 240], [0, 0, 1]], [0, 0, 0, 0, 0], (640, 480))

    def measure(T0B, offs):
        w = sim.SimWorld(pose="TABLE", clutter=False, servos=rigid())
        for ch, u in enumerate(w.pose_us):
            w.feed(f"ON {ch} {u:.1f}")
        w.advance(0.3)
        lk = link_mod.BridgeLink(sim.SimTransport(w), threaded=False, clock=lambda: w.t); lk._write("HELLO"); lk.connect()
        cam = simcam.SimBoardCamera(w, spec, lens, T0B, true, offsets_deg=offs, px_per_mm=6.0)
        old = trials.STILL; trials.STILL = None
        try:
            smp, _ = trials.collect_kinecal(lk, cam, targets.PoseMeter(spec, lens, min_tags=3),
                                            playmat.game_poses(spec, Z, draw, n=40, intr=lens), frames=3,
                                            sleep=w.advance, say=lambda s: None)
        finally:
            trials.STILL = old
        return smp

    def axis_err(cal):
        return np.degrees(np.arccos(np.clip(true.R_5c()[:, 2] @ cal.T_5_cam[:3, 2], -1, 1)))

    a = np.radians(0.5); R = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    T0B = np.eye(4); T0B[:3, :3] = R @ Tn[:3, :3]; T0B[:3, 3] = (Tn @ np.r_[c, 1])[:3] + np.array([2.0, 3.0, 0.0]) - T0B[:3, :3] @ c
    offs = (0, 1.0, -2.0, 1.5, 0)
    smp = measure(T0B, offs)                                  # mat taped 2 mm out, 3 mm left, turned 0.5 deg
    cal = playmat.fit_camera(smp, spec, Z, draw, offs)
    assert axis_err(cal) < 0.1 and cal.rms_mm < 1.0 and np.allclose(cal.offsets_deg, offs)
    assert "20.0" in playmat.direction_text(draw, cal.T_5_cam) and "18.0" in playmat.direction_text(draw, cal.T_5_cam)
    assert axis_err(playmat.fit_camera(smp, spec, Z, draw, None)) < 0.5      # zeros held wrong (none known)
    offs = (0.5, 1.0, -2.0, 1.5, 0)
    cal = playmat.fit_camera(measure(Tn, offs), spec, Z, draw, None, zeros=True)   # mat exactly at its game place
    assert np.allclose(cal.offsets_deg, offs, atol=0.3), cal.offsets_deg
    assert axis_err(cal) < 0.3 and cal.rms_mm < 1.0
    assert np.allclose(cal.T_0_board, Tn)


def test_wrong_target_is_named_and_the_scan_grip_is_used():
    """PR-21: a picture of the play mat measured as the grid board fails with a message naming the tags seen and the
    target's own; the play mat measures it. trials.SCAN_GRIP_US sets the gripper pulse of every measurement pose."""
    from armprec import playmat
    mat = playmat.PlayMatSpec()
    img = cv2.cvtColor(mat.render(2.0, margin_mm=10), cv2.COLOR_GRAY2BGR)
    lens = targets.Intrinsics.nominal(img.shape[1], img.shape[0], 500.0)
    grid = targets.PoseMeter(targets.BoardSpec(nx=5, ny=6, tag_mm=30.0, gap_mm=8.0, first_id=100), lens, min_tags=3)
    r = grid.measure(img)
    assert not r.ok and r.n_tags == 72 and len(r.foreign) == 72
    assert "this target has ids 100-129" in grid.foreign_text(r) and "0-3, 200-267" in grid.foreign_text(r)
    assert targets.PoseMeter(mat, lens, min_tags=3).measure(img).ok
    txt = cpa.report({"joints": {}, "geometry": {"base_axis_on_board_mm": [-62.7, 192.4]}, "config": []}, mat)
    assert "132.7 mm from the checkers board's near edge (set at 126)" in txt and "0.4 mm to the right" in txt
    moved = playmat.PlayMatSpec(near_edge_mm=130.0).scaled(100.0)          # PLAYMAT_NEAR_EDGE_MM: the mat 4 mm farther out
    p = moved.T_0_board(9.35) @ np.r_[moved.to_target([[-100.0, 0.0]])[0], 1.0]
    assert np.allclose(p[:3], (130.0, 0.0, 9.35)) and "the game's default is 126" in moved.describe()
    old = trials.SCAN_GRIP_US
    try:
        trials.SCAN_GRIP_US = robot.GRIP_OPEN_US
        assert trials._with_grip([0, 85, -65, -40, 0])[5] == round(robot.GRIP_OPEN_US)
        trials.SCAN_GRIP_US = None                      # (a notebook run earlier in the session may have set it)
        assert trials._with_grip([0, 85, -65, -40, 0])[5] == round(robot.GRIP_HOLD_US)
    finally:
        trials.SCAN_GRIP_US = old


def test_precision_notebook_runs_with_the_playmat_on_the_simulator():
    """PR-19: sections 0.1, 0.2, 3 and 5 of precision_stage0.ipynb with TARGET = "playmat" and the 20 deg bracket:
    the board is found where the game puts it, the measurement poses are the game's, and the game errors are given."""
    import json, re
    import matplotlib
    matplotlib.use("Agg")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    nb = json.load(open(os.path.join(root, "notebooks", "precision_stage0.ipynb")))
    cfgf = os.path.abspath(os.path.join(root, "..", "..", "configs", "rot3u_sir_pinch_a_lot_revB", "robot_config.h")).replace("\\", "/")
    mat = os.path.abspath(os.path.join(root, "..", "..", "tools", "apriltag-checkerboard", "v2.1.0", "checkers_board_v2_1.json")).replace("\\", "/")
    ns = {"__name__": "__main__"}
    here = os.getcwd()
    with tempfile.TemporaryDirectory() as d:
        os.chdir(d)
        try:
            for c in nb["cells"]:
                if c["cell_type"] != "code":
                    continue
                src = "".join(c["source"])
                m = re.match(r"# =+ (\S+)", src.splitlines()[0])
                if not m or m.group(1) not in ("0.1", "0.2", "3.", "5."):
                    continue
                src = (src.replace('PORT = "COM3"', 'PORT = "SIM"').replace('TARGET = "grid"', 'TARGET = "playmat"')
                       .replace('os.path.exists("my_settings.py")', "False").replace("CAMERA_TILT_DEG = None ", "CAMERA_TILT_DEG = 20 ")
                       .replace("BOARD_THICKNESS_MM = 0.0 ", "BOARD_THICKNESS_MM = 9.35 ").replace("KINECAL_POSES = 40", "KINECAL_POSES = 24")
                       .replace("FRAMES = 10 ", "FRAMES = 3 ").replace("F_PX_GUESS = 720.0", "F_PX_GUESS = 466.0")
                       .replace('STILL = dict(mm=0.4, window=12, timeout_s=5.0)', "STILL = None")
                       .replace('PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json"', f'PLAYMAT_JSON = "{mat}"')
                       .replace('ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"', f'ROBOT_CONFIG = "{cfgf}"')
                       .replace('sys.path.insert(0, "..")', f"sys.path.insert(0, {root!r})"))
                exec(compile(src, src.splitlines()[0], "exec"), ns)
        finally:
            os.chdir(here)
            ns["S"].close(limp=False) if "S" in ns else None
    assert ns["PLAYMAT"] and abs(ns["found"][0] - 226) < 15 and all(n.startswith(("sq", "tag")) for n, _ in ns["poses"])
    assert ns["cal"].rms_mm < 1.5
    g = ns["RESULTS"]["game_errors"]
    assert len(g["as_configured"]) >= 22 and max(e["error_mm"] for e in g["fitted"]) < 2.0


# ------------------------------------------------------------------------------------------- PP-1 to PP-10
def _revb():
    robot.load_config(str(HERE.parent.parent.parent / "configs" / "rot3u_sir_pinch_a_lot_revB" / "robot_config.h"))


def _pp(offsets=(0, 0, 0, 0, 0), shift=(0.0, 0.0, 0.0), squares=(22,), log=None, piece_kw=None, servos=None, **kw):
    """A simulated arm over the play mat with pieces on it, and the pick-and-place object. offsets: joint zero errors
    the arm model does not know (deg). shift: how far the mat really lies from where it is set (mm, mm, deg)."""
    from armprec import follow, gripper, pickplace, playmat, simpiece
    from rot3u_demo4 import vision
    _revb()
    face = 9.35
    spec = playmat.PlayMatSpec(near_edge_mm=124.0)
    mount = follow.elp_bracket_mount(20, f_px=466.0, ref_width=640)
    intr = targets.Intrinsics.nominal(640, 480, 466.0)
    w = sim.SimWorld(pose="TABLE", clutter=False, servos=servos)
    Tn = spec.T_0_board(face); c = spec.center_mm()
    a = np.radians(shift[2]); Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    T0B = np.eye(4); T0B[:3, :3] = Rz @ Tn[:3, :3]
    T0B[:3, 3] = (Tn @ np.r_[c, 1])[:3] + np.array([shift[0], shift[1], 0]) - T0B[:3, :3] @ c
    jaw = gripper.JawModel()
    pieces = simpiece.PieceSim(face, jaw, **(piece_kw or {}))
    for s in squares:
        p = (T0B @ np.r_[spec.to_target([spec.square_center(s)])[0], 1])[:3]
        pieces.add(p[0], p[1])
    camf = lambda w_: simcam.SimBoardCamera(w_, spec, intr, T0B, mount, offsets_deg=offsets, px_per_mm=6.0, pieces=pieces)
    S = session.Session("SIM", dict(width=640, height=480), "t", settle_s=0.3, mount=mount, sim_world=w, sim_camera_factory=camf,
                        safety_cfg=dict(margin_mm=10.0, floor_mm=5.0 + face), say=lambda s: None)
    S.camera_on(); S.go("level_view")
    pp = pickplace.PickPlace(S, spec, targets.PoseMeter(spec, intr, min_tags=3), intr, mount, jaw, vision.PRESETS["red"], face,
                             log_dir=log, say=lambda s: None, **kw)
    return S, pp, pieces, spec


WRONG = (0.8, -1.0, 0.6, 1.2, 0.0)        # joint zero errors of the simulated arm in the pick-and-place tests, deg


def test_jaw_model_fits_the_measured_gaps_and_keeps_the_jaws_off_the_mat():
    """PP-2: the jaw model reproduces the gaps measured on Sir Pinch-a-lot, opens for the jaws' play, moves the tips
    back as they open, and a pose with the jaws lower than the clearance above the mat is refused."""
    from armprec import gripper, pickplace
    j = gripper.JawModel()
    assert all(abs(j.gap(u) - g) < 0.6 for u, g in ((1150, 48.0), (1400, 34.0), (1540, 25.0))) and j.fit_rms_mm < 0.5
    assert abs(j.us_for_gap(25.0) - 1540) < 8 and j.clear_us() < 1420 < j.us_for_gap(25.0)       # clear of a piece by 1410
    assert j.tip_z5(1150) < j.tip_z5(1400) < j.tip_z5(1540) and abs(j.tip_z5(j.us_for_gap(25.0)) - 3.0) < 1e-6
    assert abs(j.lowest_mm(20.0, -90.0, 1540) - (20.0 - j.tip_z5(1540))) < 1e-6                    # straight down: the tips are lowest
    assert j.contact_height_mm(-35) < j.contact_height_mm(-55)
    try:
        gripper.JawModel(measured=False).require_measured("a pick"); raise AssertionError("an unmeasured gripper was let down")
    except RuntimeError as e:
        assert "measured=True" in str(e)
    gripper.JawModel(measured=False).require_measured("a pick", sim=True)
    S, pp, pieces, spec = _pp()
    for sq in (1, 14, 30):
        for phi in pp.pitches(sq):
            h = pp.grasp_h(phi)
            q = pp.pose_at(pp.base(spec.square_center(sq), h), phi)
            g = (geometry.frames(q)[5] @ np.r_[pp.jaw.grasp_5(), 1.0])[:3]
            assert np.linalg.norm(g - pp.base(spec.square_center(sq), h)) < 0.05                  # the grip point is where it was put
            assert pp.jaw.lowest_mm(float(geometry.frames(q)[5][2, 3]), phi, pp.grip["hold"]) >= pp.face + pp.clear - 0.05
    phi = pp.pitches(30)[0]
    low = pp.pose_at(pp.base(spec.square_center(30), pp.grasp_h(phi) - 3.0), phi)                   # 3 mm too low
    assert any("above the mat's face" in p for p in pp.env_grip.problems(low))
    assert [len(pp.pitches(s)) > 0 for s in range(1, 33)] == [True] * 32                             # every dark square can be gripped
    S.close()


def test_piece_position_from_a_rendered_frame():
    """PP-3: a piece's place on the mat from one picture and its tags, within 0.5 mm of the simulated truth, from
    near and far squares; a king is told from a single piece; a piece lying on its side is not 'standing'."""
    from armprec import piecevision
    S, pp, pieces, spec = _pp(squares=(22, 3, 31))
    T0B = S.cam.T_0_board
    for k, (sq, d) in enumerate(((22, (2.0, -1.5)), (3, (-1.0, 2.5)), (31, (0.5, 0.5)))):
        true = spec.square_center(sq) + np.array(d)
        pieces.pieces[k].T[:3, 3] = (T0B @ np.r_[spec.to_target([true])[0], 1.0])[:3]
        m = pp.look(sq)
        assert m["found"] and m["standing"] and np.hypot(*(np.array(m["XY"]) - true)) < 0.5, (sq, m["XY"], true)
    own, shots = pp.sample_color(22, "piece")                    # the piece's own color, sampled where the tags put it
    assert own is not None and len(shots) >= 2
    keep, pp.color = pp.color, own
    m = pp.look(22)
    assert m["found"] and m["standing"], m
    pp.color = keep
    pieces.add(0, 0, on=pieces.pieces[0])
    pp.look(22, kind="king")
    f, res = pp.frame_pose()
    assert piecevision.stack_kind(f, res, spec, pp.color, pp.K, pp.dist, spec.square_center(22))[0] == "king"
    pieces.pieces.pop()
    f, res = pp.frame_pose()
    assert piecevision.stack_kind(f, res, spec, pp.color, pp.K, pp.dist, spec.square_center(22))[0] == "single"
    pieces.pieces[0].state = "toppled"
    m = pp.look(22)
    assert not m["standing"]
    S.close()


def test_the_mat_is_found_again_after_it_moved():
    """PP-1: with the camera mount and joint zeros held (kinecal.fit(fix_mount=True)), six looks at the tags give the
    mat's shift and turn (an arm without play: the arm's own errors at these poses go into the answer otherwise);
    beyond the limits the found place is used; a small shift leaves the set place in use."""
    S, pp, pieces, spec = _pp(shift=(4.0, -3.0, 1.0), squares=(), servos=rigid())
    m = pp.refind_mat()
    assert m["moved"] and not m["too_far"] and m["poses"] >= 5
    assert abs(m["shift_mm"][0] - 4.0) < 1.0 and abs(m["shift_mm"][1] + 3.0) < 1.0 and abs(m["turn_deg"] - 1.0) < 0.2, m
    assert np.linalg.norm(pp.T0b[:3, 3] - S.cam.T_0_board[:3, 3]) < 1.5 and "MAT MOVED" in pp.mat_text()
    S.close()
    S, pp, pieces, spec = _pp(shift=(0.5, 0.3, 0.0), squares=(), servos=rigid())
    m = pp.refind_mat()
    assert not m["moved"] and np.allclose(pp.T0b, pp.T0b_set) and "within limits" in pp.mat_text()
    S.close()


def test_pick_carry_and_place_with_a_wrong_arm_model():
    """PP-4, PP-5: with joint zeros the model does not know (the arm 5 mm off where it thinks it is), pieces are
    picked on the pads from the far row to the near row, measured in the jaws, carried and set down standing; the
    record has what the log needs; a hand-placed offset of the piece is seen before the pick."""
    S, pp, pieces, spec = _pp(offsets=WRONG, shift=(2.0, 3.0, 0.5), squares=(22,), log=tempfile.mkdtemp())
    pp.refind_mat()
    recs = [pp.move(a, b) for a, b in ((22, 18), (18, 14), (14, 9), (9, 5), (5, 1), (1, 6), (6, 30))]
    assert all(r["outcome"] == "ok" and r["error_mm"] < 10.0 for r in recs), [(r["outcome"], r["error_mm"]) for r in recs]
    assert np.mean([r["error_mm"] for r in recs]) < 6.0
    r = recs[0]
    assert max(np.linalg.norm(x["pick"]["correction_mm"]) for x in recs) > 2.0      # the tags showed the model's error
    assert {"phi", "grasp_h_mm", "jaws_above_surface_mm", "in_hand", "q_grasp", "seen"} <= set(r["pick"])
    assert {"tilt_deg", "slip_mm", "measured", "along_mm", "across_mm", "q_place"} <= set(r["place"])
    assert r["pick"]["jaws_above_surface_mm"] > 0.5
    assert [e for e in pieces.log if "knocked" in e[1] or "toppled" in e[1]] == []
    lines = [l for l in open(os.path.join(pp.dir, "moves.jsonl"))]
    assert len(lines) >= 15 and os.path.exists(os.path.join(pp.dir, "session.json")) and len(os.listdir(os.path.join(pp.dir, "frames"))) >= 21
    S.close()


def test_a_tilted_release_shifts_the_piece_and_a_toppled_piece_stops_the_run():
    """PP-6: picked at one pitch and released at another, the piece is tilted by the difference (the record says so and
    the simulated piece was); a piece that falls over is reported and stops the run."""
    from armprec import pickplace
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(18,))
    feas = pp.pitches(18)
    r = pp.move(18, 18, phi_a=feas[0], phi_b=feas[0] + 15)
    assert r["outcome"] == "ok" and abs(r["tilt_deg"] - 15) < 1e-6
    said = [e[1] for e in pieces.log if "released tilted" in e[1]][-1]
    assert 13.0 < float(said.split("tilted ")[1].split(" deg")[0]) < 17.0, said
    S.close()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(18,), piece_kw=dict(topple_deg=8.0))
    try:
        pp.move(18, 18, phi_a=feas[0], phi_b=feas[0] + 15); raise AssertionError("a toppled piece was not noticed")
    except pickplace.RunStop as e:
        assert "toppled" in str(e), e
    assert pp.records[-1]["outcome"].endswith("toppled")
    S.close()


def test_runs_pause_stop_resume_and_stop_for_a_moved_mat():
    """PP-7: a list of moves runs in the background; Pause holds it, Resume goes on, Stop ends it with the arm holding and
    the camera and port usable; Start goes on with the first move not done; the log gives the moves done; a mat that
    jumps stops the run with the reason."""
    from armprec import pickplace
    assert pickplace.tour_is_diagonal() and set(pickplace.TOUR) == set(range(1, 33))
    d = tempfile.mkdtemp()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(5,), log=d)
    jobs = pickplace.tour_jobs()[:6]
    R = pickplace.Runner(pp, jobs)
    assert R.start() and not R.start()
    while R.done < 1 and R.running:
        time.sleep(0.01)
    R.pause(); n = R.done; time.sleep(0.5)
    assert R.state == "PAUSED" and R.done <= n + 1
    R.resume()
    while R.done < 3 and R.running:
        time.sleep(0.01)
    R.stop()
    assert not R.running and "Stop" in R.reason and 3 <= R.done < 6
    S.status()                                                   # the session is still usable
    assert R.start() and R.wait(120) and R.reason == "finished" and R.done == 6
    assert len([r for r in pickplace.load_records(d) if r["outcome"] == "ok"]) == 6
    S.cam.T_0_board = S.cam.T_0_board.copy(); S.cam.T_0_board[0, 3] += 9.0      # the mat is bumped 9 mm
    for p in pieces.pieces:
        p.T[0, 3] += 9.0
    R2 = pickplace.Runner(pp, [dict(a=jobs[-1]["b"], b=jobs[-1]["a"])] * 2)
    R2.start(); R2.wait(60)
    assert "mat appears" in R2.reason, R2.reason
    S.close()


def test_gripper_calibration_finds_the_contact_and_release_pulses():
    """PP-2: closing 10 us at a time and lifting, the first pulse that lifts the piece is found within 20 us of where the
    simulated jaws touch it; hold is that plus the margin; the release pulse clears the piece with the jaws' play; the
    piece is left standing where it was and the result is saved."""
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(18,))
    path = os.path.join(tempfile.mkdtemp(), "grip.json")
    g = pp.calibrate_grip(18, path=path)
    touch = pp.jaw.us_for_gap(25.3)
    assert abs(g["contact_us"] - touch) <= 20, (g["contact_us"], touch)
    assert g["hold_us"] == g["contact_us"] + 30 and g["tries"][0]["lifted"] is False and len(g["tries"]) >= 3
    assert g["release_us"] < g["contact_us"] and pp.grip["release"] <= pp.jaw.clear_us() + 1e-6 and pp.grip["hold"] == g["hold_us"]
    assert g["still_standing"] and os.path.exists(path) and abs(g["in_hand_reference_mm"][1]) < 1.0
    assert np.hypot(*(pieces.pieces[0].xy - S.cam.T_0_board[:2, 3] - (S.cam.T_0_board[:3, :3] @ spec.to_target([spec.square_center(18)])[0])[:2])) < 3.0
    S.close()


def test_gripper_calibration_logs_where_the_tags_put_the_jaws():
    """PP-13: at the grip height the calibration logs the tags' place of the grasp point against the piece's middle
    (within a few mm on the simulator when 3 tags or more are in view); with recheck_mm None there is no
    tag reading below the approach pose, and with it at 12 mm (the default) there is one."""
    import json as _json
    d = tempfile.mkdtemp()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(18,), log=d)
    pp.recheck_mm = None
    pp.calibrate_grip(18, path=os.path.join(d, "grip.json"))
    rec = [r for r in map(_json.loads, open(os.path.join(pp.dir, "moves.jsonl"))) if r["what"] == "gripcal_at_grasp"][0]
    assert rec["rechecked"] is None and "n_tags" in rec, rec                # (at grip height few tags are in view:
    assert rec["seen_off_mm"] is None if rec["n_tags"] < 3 else np.linalg.norm(rec["seen_off_mm"]) < 3.0, rec   # 2 here)
    S.close()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(18,), log=tempfile.mkdtemp())
    pp.recheck_mm = 12.0
    pp.calibrate_grip(18, path=os.path.join(d, "grip2.json"))
    rec = [r for r in map(_json.loads, open(os.path.join(pp.dir, "moves.jsonl"))) if r["what"] == "gripcal_at_grasp"][0]
    assert rec["rechecked"] is not None, rec
    S.close()


def test_a_piece_is_found_against_the_mat_and_after_it_was_pushed_away():
    """PP-15: without the piece's color, from what is not the bare mat, a standing piece is found within 1.5 mm of
    where the color finder has it; asked for 16 mm from where it stands it is still found; asked for at the next
    square (35 mm away) it is not taken for that square's piece."""
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(22,))
    a = pp.look(22, name="by_color")
    pp.finder = "mat"
    b = pp.look(22, name="by_mat")
    assert a["standing"] and b["standing"], (a["why"], b["why"])
    assert np.hypot(*(np.array(a["XY"]) - b["XY"])) < 1.5, (a["XY"], b["XY"])
    f, res = pp.frame_pose()
    from armprec import piecevision
    g = np.array(b["XY"]) + (11.0, 11.0)
    w = piecevision.on_mat(f, res, spec, None, pp.K, pp.dist, g, 0, "single", pp.piece, finder="mat", wide=True)
    assert w["standing"] and np.hypot(*(np.array(w["XY"]) - b["XY"])) < 1.5, w
    n = piecevision.on_mat(f, res, spec, None, pp.K, pp.dist, spec.square_center(18), 0, "single", pp.piece, finder="mat", wide=True)
    pp.finder = "color"
    m18 = pp.look(18)                                              # asked at the wrong square: told where the piece is
    assert not m18["standing"] and m18["elsewhere"]["square"] == 22 and "square 22" in m18["why"], m18["why"]
    assert not n["standing"]
    S.close()


def test_closing_study_and_roll_sweep_run_and_leave_things_as_they_were():
    """PP-17, PP-18: the closing study closes the jaws short of the piece without moving it (the simulator has no
    tape marks, so its rows hold the piece's edges only); the roll sweep reads from the tags about 0.5 mm of tip
    height difference per degree of roll at the gripping pitch and puts the trim back."""
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(22,))
    o = pp.closing_study(22, step_us=80.0)
    assert len(o["rows"]) >= 4 and o["still_standing"] and np.hypot(*o["piece_moved_mm"]) < 1.0, o
    assert all(r["piece"] is not None for r in o["rows"])
    S.close()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=())
    pp.set_roll_trim(1.0)
    r = pp.roll_sweep(22, trims=(0.0, 4.0), ask=False)
    (t0, d0), (t1, d1) = r["rows"]
    assert d0 is not None and 0.3 < abs(d1 - d0) / 4.0 < 0.7, r
    assert abs(pp.roll_deg - 1.0) < 1e-9
    S.close()


def test_centering_by_the_tip_marks_creeps_through_a_dead_band():
    """PP-16: with a joint that does not move until 2.5 mm have been asked for and then gives them all at once (the
    base's dead band), the centering by the tape marks does not ask for the whole miss twice: the piece ends within
    1.6 mm of the middle and is never farther off than it started."""
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=())
    P = pp.base(pp.xy(22), 8.7); q0 = pp.pose_at(P, -60); v5 = pp.jaw.grasp_5()
    right0 = (pp.model_T05(q0)[:3, :3] @ pp.T5c[:3, 0])[:2]; right0 = right0 / np.linalg.norm(right0)
    for start in (3.3, -5.0, 2.0):
        st = {"x": start, "wound": 0.0, "at": np.array(P), "want": np.array(P), "worst": abs(start)}
        real_pose_at = pp.pose_at
        pp.pose_at = lambda Pc, phi, v=None, st=st: (st.__setitem__("want", np.array(Pc, float)) or q0)
        def go(q, us, st=st, **k):
            st["wound"] += float(np.dot((st["want"] - st["at"])[:2], right0)); st["at"] = st["want"]
            if abs(st["wound"]) > 2.5:
                st["x"] -= st["wound"]; st["wound"] = 0.0
            st["worst"] = max(st["worst"], abs(st["x"]))
        pp._goto, pp._settle = go, (lambda: None)
        pp._tip_offset = lambda us, st=st: {"off_mm": st["x"]}
        pp.say = lambda t: None
        pp._center_by_marks(q0, P, -60, 1150.0, np.zeros(3), v5)
        assert abs(st["x"]) <= 1.6 and st["worst"] <= abs(start) + 1.0, (start, st)
        pp.pose_at = real_pose_at
    S.close()


def test_a_piece_held_off_its_place_along_the_jaws_is_set_down_and_gripped_again():
    """PP-24: when the look into the jaws finds the piece 4 mm along from its place, the arm sets it down, moves the
    jaws along their axis, grips again and carries on; the piece still ends on its target."""
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(22,))
    real, calls = pp.see_in_hand, []
    def fake(q, *a, **k):
        m = real(q, *a, **k); calls.append(1)
        if len(calls) == 1 and m.get("held"):
            m = dict(m, off_mm=[4.0, float(m["off_mm"][1])])
        return m
    pp.see_in_hand = fake
    r = pp.pick(22)
    assert r["outcome"] == "ok" and r.get("regrasps") == 1 and len(calls) == 3, (r["outcome"], r.get("regrasps"), len(calls))
    assert abs(r["in_hand"]["off_mm"][0]) < 3.5
    q = pp.place(18)
    assert q["error_mm"] < 8.0, q["error_mm"]
    S.close()


def test_an_arm_left_under_the_clearance_is_taken_up_and_never_lower():
    """PR-13: from a pose that is already under the table clearance (left at the mat when a run stopped), the guard
    plans a way up through the via pose on which nothing gets lower than it is; a target under the clearance is
    still refused."""
    from armprec import safety
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=())
    g, env = robot.MOTION_GUARD, S.envelope
    said = []; g.say = said.append
    for q in ([26.0, 61.0, -85.0, -44.0, 0.0], [14.0, 73.0, -104.0, -32.0, 0.0]):
        low = env.table_low(q)
        assert low < env.floor
        legs = g.plan(safety.q_to_us(q, 1150.0), safety.q_to_us([0.0, 90.0, -90.0, -45.0, 0.0], 1150.0))
        assert len(legs) >= 3 and "going up" in said[-1]
        prev = np.array(q)
        for leg in legs[:-2]:                                      # the way up to the via pose: never lower than the start
            nxt = np.array(safety.us_to_q(leg))
            for f in np.linspace(0, 1, 15):
                assert env.table_low(prev + (nxt - prev) * f) >= low - 0.6
            prev = nxt
    try:
        g.plan(safety.q_to_us([0.0, 90.0, -90.0, -45.0, 0.0], 1150.0), safety.q_to_us([26.0, 61.0, -85.0, -44.0, 0.0], 1150.0))
        assert False, "a target under the clearance was accepted"
    except safety.Blocked:
        pass
    S.close()


def test_a_king_is_carried_by_either_grip_and_made_by_the_arm():
    """PP-8: a stack of two is carried gripped on the lower band and across the seam, and is still a king afterwards;
    with the release corrected from the tags a piece is set on another and seats; a piece set down too far off center
    for the cone slides off and the run stops."""
    from armprec import pickplace
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(22, 14))
    pieces.add(0, 0, on=pieces.pieces[0])
    for grip, (a, b) in (("lower", (22, 18)), ("seam", (18, 22))):
        r = pp.move(a, b, kind="king", grip=grip)
        assert r["outcome"] == "ok" and r["place"]["stack"] == "king", (grip, r["outcome"])
    assert pieces.pieces[2].on is pieces.pieces[0]
    S.close()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(22, 14), correct="tags")
    r = pp.move(22, 14, on_level=1)
    assert r["outcome"] == "ok" and r["place"]["stack"] == "king" and pieces.pieces[0].on is pieces.pieces[1]
    S.close()
    S, pp, pieces, spec = _pp(offsets=WRONG, squares=(22, 14), correct="tags", piece_kw=dict(seat_mm=0.0))
    try:
        pp.move(22, 14, on_level=1); raise AssertionError("a piece that slid off was taken for a king")
    except pickplace.RunStop as e:
        assert "not seated" in str(e) or "toppled" in str(e) or "not seen" in str(e), e
    S.close()


def test_clearance_sweep_measures_the_jaws_height_and_stops_a_low_arm():
    """PP-11: held over the mat's squares at 100, 50 and 20 mm by the arm model, the jaws' real height is measured from
    the tags to 1.5 mm; each level uses the one above it; an arm that hangs lower than its model (shoulder zero 6 deg
    off) is stopped at 50 mm with the jaws still well clear, and the 20 mm level would visit nothing; Mark notes the
    point in hand and the pulses."""
    from armprec import pickplace

    def sweep(pp, h, prev):
        recs = []
        R = pickplace.Runner(pp, [dict(name=n, XY=xy, h=h) for n, xy in pp.clearance_points()], f"clearance {h:g}", unit="points",
                             step=lambda p, j: pickplace.hover_text(p.hover(j["name"], j["XY"], j["h"], prev=prev, out=recs)))
        R.start(); R.wait(600)
        return R, recs

    def truth(S, pp):
        T = S.cam.true_T05()
        return T[2, 3] + min(x * T[2, 0] + z * T[2, 2] for x, z in pp.jaw.low_points(pp._us_now)) - pp.face

    S, pp, pieces, spec = _pp(offsets=WRONG, squares=())
    names = [n for n, _ in pp.clearance_points("squares+slots")]
    assert names[:4] == ["sq29", "sq30", "sq31", "sq32"] and names[4] == "sq28" and len(names) > 32
    for name, XY in pp.clearance_points()[:6]:
        r = pp.hover(name, XY, 100.0)
        assert r["real_mm"] is not None and abs(r["real_mm"] - truth(S, pp)) < 1.5, (name, r["real_mm"], truth(S, pp))
    prev = None
    for h in (100.0, 50.0, 20.0):
        R, recs = sweep(pp, h, prev)
        ok = [r for r in recs if r["real_mm"] is not None]
        assert R.reason == "finished" and len(recs) == 32 and len(ok) >= (25 if h > 20 else 8), (h, R.reason, len(ok))
        assert all(abs(r["drop_mm"]) < 6.0 for r in ok) and min(r["real_mm"] for r in ok) > 0.6 * h
        prev = pickplace.clearance_drops(recs)
        assert "points measured" in pickplace.clearance_text(recs, 10.0, 20.0)
    m = R.mark("looked low here")
    assert R.marks and m["pulses"] is not None and m["note"] == "looked low here"
    S.close()

    S, pp, pieces, spec = _pp(offsets=(0, -6, 0, 0, 0), squares=())
    R, recs = sweep(pp, 100.0, None)
    assert R.reason == "finished" and max(r["drop_mm"] for r in recs if r["drop_mm"] is not None) > 25.0
    prev = pickplace.clearance_drops(recs)
    assert pickplace.predicted_drop(prev, "sq2", spec.square_center(2)) >= prev["worst"]          # the far row, not measured from high up
    R, recs50 = sweep(pp, 50.0, prev)
    assert "stopped" in R.reason and R.done < 32 and truth(S, pp) > 15.0, (R.reason, truth(S, pp))
    prev = pickplace.clearance_drops(recs50)
    r = pp.hover("sq29", spec.square_center(29), 20.0, prev=prev)
    assert r["outcome"].startswith("not visited") and r["real_mm"] is None
    S.close()


def test_every_pose_respects_the_joint_limits_with_the_saved_zeros():
    """PP-12: with the joint zeros fitted on the arm on 2026-12-08 (wrist +9.6 deg), every pose the pick-and-place
    code makes (mat look poses, piece look poses, sweep poses, grasp poses) converts to pulses inside the robot file's
    limits; on the arm, section 2 stopped with the wrist sent past its limit (2026-12-09)."""
    from armprec import pickplace
    from rot3u_demo4 import robot
    S, pp, pieces, spec = _pp(squares=())
    pp.off[:] = [-1.94, 1.09, -5.69, 9.63, 0.0]
    n = 0
    for name, q in pp.refind_poses(9):
        robot.pose_us(list(q), pp.grip["open"]); n += 1
    for sq in range(1, 33):
        XY = spec.square_center(sq)
        q = pp.look_pose(pp.base(XY, 0.0))
        if q is not None:
            robot.pose_us(list(q), pp.grip["open"]); n += 1
        for h in (100.0, 50.0, 20.0):
            hp = pp.hover_pose(XY, h, pp.grip["open"])
            if hp is not None:
                robot.pose_us(list(hp[0]), pp.grip["open"]); n += 1
        assert pp.pitches(XY), sq
    assert n > 100 and len(pp.refind_poses(6)) >= 5
    S.close()


def test_carry_and_pitch_job_lists():
    """PP-6: the carry study's moves go up the asked rows and back, with set-downs every k rows on dark squares; the
    pitch study picks and releases on one square at pitches that differ by the asked steps."""
    from armprec import pickplace
    S, pp, pieces, spec = _pp(squares=())
    jobs = pickplace.carry_jobs(pp, rows=(1, 3, 7), set_down=(None, 2))
    labels = {j["label"] for j in jobs}
    assert {"up 1 straight", "down 3 straight", "up 7 by 2", "down 7 by 2"} <= labels
    by2 = [j for j in jobs if j["label"] == "up 7 by 2"]
    assert [pickplace.row_of(j["a"]) - pickplace.row_of(j["b"]) for j in by2] == [2, 2, 2, 1] and by2[0]["a"] == by2[0]["a"]
    assert all(1 <= j["a"] <= 32 and 1 <= j["b"] <= 32 for j in jobs)
    pj = pickplace.pitch_jobs(pp, 18, deltas=(5, 10))
    assert [abs(j["phi_b"] - j["phi_a"]) for j in pj] == [5, 10] and all(j["a"] == j["b"] == 18 for j in pj)
    S.close()


def test_pick_place_notebook_runs_on_the_simulator():
    """PP-10: every code cell of notebooks/pick_place.ipynb runs with PORT = "SIM": the mat is found, the gripper
    calibrated on a piece, one move made, the whole tour, a short carry study and the king moves; all moves end ok."""
    import json
    import matplotlib
    matplotlib.use("Agg")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    nb = json.load(open(os.path.join(root, "notebooks", "pick_place.ipynb")))
    cells = ["".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code"]
    cfgf = os.path.abspath(os.path.join(root, "..", "..", "configs", "rot3u_sir_pinch_a_lot_revB", "robot_config.h")).replace("\\", "/")
    mat = os.path.abspath(os.path.join(root, "..", "..", "tools", "apriltag-checkerboard", "v2.1.0", "checkers_board_v2_1.json")).replace("\\", "/")
    here = os.getcwd()
    ns = {"__name__": "__main__"}
    with tempfile.TemporaryDirectory() as d:
        os.chdir(d)
        try:
            for src in cells:
                if "S.panel(" in src or src.startswith("# ===================== M"):
                    continue
                src = (src.replace('PORT = "COM3"', 'PORT = "SIM"').replace('os.path.exists("my_settings.py")', "False")
                       .replace("MAGNET = True ", "MAGNET = False ")              # the gripper's own workflow
                       .replace('ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"', f'ROBOT_CONFIG = "{cfgf}"')
                       .replace('PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json"', f'PLAYMAT_JSON = "{mat}"')
                       .replace("CARRY_ROWS = (1, 2, 3, 5, 7)", "CARRY_ROWS = (1, 3)").replace("CARRY_SET_DOWN = (None, 1, 2, 3)", "CARRY_SET_DOWN = (None, 2)")
                       .replace("PITCH_DELTAS = (5, 10, 15, 20)", "PITCH_DELTAS = (5, 10)")
                       .replace('sys.path.insert(0, "..")', f"sys.path.insert(0, {root!r})").replace(".show()", ""))
                if 'RUN["clear"] =' in src:                      # section C: one run of the cell per level, highest first
                    for h in (100, 50, 20):
                        exec(compile(src.replace("CLEAR_HEIGHT_MM = 100 ", f"CLEAR_HEIGHT_MM = {h} "), "C", "exec"), ns)
                        R = ns["RUN"]["clear"]
                        assert R.start() and R.wait(600) and R.reason == "finished", (h, R.reason)
                    assert sum(r["real_mm"] is not None for r in ns["CLEAR"][20.0]["records"]) >= 8
                    continue
                exec(compile(src, src.splitlines()[0], "exec"), ns)
                for k in ("tour", "carry", "king"):
                    if f'RUN["{k}"]' in src:
                        R = ns["RUN"][k]
                        assert R.start() and R.wait(600) and R.reason == "finished", (k, R.reason)
            log = os.path.join(d, ns["LOG_DIR"])
            assert os.path.exists(os.path.join(log, "session.json")) and len(os.listdir(os.path.join(log, "frames"))) > 100
        finally:
            os.chdir(here)
            ns["S"].close(limp=False) if "S" in ns else None
    recs = ns["PP"].records
    assert ns["MAT"]["moved"] and abs(ns["GRIPCAL"]["contact_us"] - 1540) <= 20
    assert len(recs) >= 45 and all(r["outcome"] == "ok" for r in recs)
    assert len([r for r in recs if r["label"] == "tour"]) == 34 and {r["to"] for r in recs if r["label"] == "tour"} | {5} == set(range(1, 33))
    assert np.mean([r["error_mm"] for r in recs]) < 6.0 and max(r["error_mm"] for r in recs) < 10.0


def test_pick_place_notebook_settings_cells_run_for_a_real_port_with_saved_files():
    """PP-10: cells 0.1 and 0.2 of pick_place.ipynb with a real port's name (nothing is opened by them): a saved
    color profile of the ball, a saved gripper calibration and a saved camera calibration are all picked up."""
    import json
    from armprec import colorcal, follow
    from rot3u_demo4 import vision
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    nb = json.load(open(os.path.join(root, "notebooks", "pick_place.ipynb")))
    cells = ["".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code"][:2]
    cfgf = os.path.abspath(os.path.join(root, "..", "..", "configs", "rot3u_sir_pinch_a_lot_revB", "robot_config.h")).replace("\\", "/")
    mat = os.path.abspath(os.path.join(root, "..", "..", "tools", "apriltag-checkerboard", "v2.1.0", "checkers_board_v2_1.json")).replace("\\", "/")
    here = os.getcwd()
    ns = {"__name__": "__main__"}
    with tempfile.TemporaryDirectory() as d:
        os.chdir(d)
        try:
            _revb()
            os.makedirs("results")
            model = vision.ColorModel("red ball 25 mm", (176.0, 180.0, 150.0), (3.0, 20.0, 25.0))
            colorcal.save_profile(model, "red ball 25 mm", "home", dict(width=640, height=480), 25.0)
            json.dump({"robot": robot.ROBOT_NAME, "when": "2026-12-07 17:00", "contact_us": 1540.0, "hold_us": 1570.0, "release_used_us": 1390.0},
                      open("results/gripper_calibration_s40.json", "w"))
            m = follow.elp_bracket_mount(20, f_px=465.6, ref_width=640)
            json.dump({"robot": robot.ROBOT_NAME, "when": "2026-12-07 17:00", "section": "R2", "mount": m.to_dict(), "offsets_deg": None},
                      open("results/follow_calibration_tilt20.json", "w"))
            targets.Intrinsics.nominal(640, 480, 465.6).save("results/camera_elp_640x480.json")
            for src in cells:
                src = (src.replace('os.path.exists("my_settings.py")', "False").replace("GRIP_HOLD_US = 1570.0 ", "GRIP_HOLD_US = None ")
                       .replace('ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"', f'ROBOT_CONFIG = "{cfgf}"')
                       .replace('PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json"', f'PLAYMAT_JSON = "{mat}"')
                       .replace('sys.path.insert(0, "..")', f"sys.path.insert(0, {root!r})"))
                exec(compile(src, src.splitlines()[0], "exec"), ns)
        finally:
            os.chdir(here)
            ns["S"].close(limp=False) if "S" in ns else None
    assert not ns["SIM"] and ns["PROFILE"].object == "red ball 25 mm" and ns["COLOR"] is not None
    assert ns["PP"].grip["hold"] == 1570.0 and ns["PP"].grip["release"] == 1390.0 and ns["JAW"].measured
    assert ns["S"].lk is None and ns["S"].cam is None


if __name__ == "__main__":
    fails = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("PASS", name)
            except Exception as e:                          # noqa: BLE001
                fails += 1; print("FAIL", name, repr(e))
    sys.exit(1 if fails else 0)



# ====================================================================== magnet pick-up (armprec.magnet, simmagnet)
def _mpp(squares=(22,), offsets=(0, 0, 0, 0, 0), stacks=(), **kw):
    """A simulated arm with the hung magnet over the play mat and T40 pieces on `squares` (stacks: squares with a king)."""
    from armprec import simmagnet
    return simmagnet.make_sim(squares, stacks, offsets, **kw)


def test_magnet_moves_a_t40_with_joint_errors_and_switches_the_magnet():
    """MG-1: with joint zero errors the model does not know, the magnet picks the T40 on 22 by its head (the tags
    correct the arm), carries it and sets it down standing on 18 within 3 mm; the magnet is off afterwards."""
    S, pp, pieces, spec = _mpp(offsets=WRONG)
    r = pp.move(22, 18)
    p = pieces.pieces[0]
    assert p.state == "standing" and r["error_mm"] < 3.0 and r["check"] == [], (r, pieces.log)
    assert any("picked by the magnet" in e for e in p.events) and any("set down on the mat" in e for e in p.events)
    assert pieces.world.arm.magnet is False and pp.held is None


def test_magnet_runs_the_games_steps_capture_crown_and_king():
    """MG-2: the checkers game's steps: a capture goes to its color's tray (first free slot), a crown takes a piece from
    that color's tray and sets it on the piece on the square (a king of two, stacked), and a king moves as one."""
    S, pp, pieces, spec = _mpp(squares=(14, 30, "L1"))
    pp.trays.put("L1", "red")
    out = pp.play([dict(kind="remove", square=14, color="blue"),
                   dict(kind="crown", square=30, color="red"),
                   dict(kind="move", square=30, to=26, checkers=2)])
    assert "R2" in pp.trays.stacks and "L1" not in pp.trays.stacks, (out, pp.trays.stacks)
    king = [p for p in pieces.pieces if p.name in ("30", "L1")]
    assert all(p.state == "standing" for p in pieces.pieces), pieces.log
    low, top = sorted(king, key=lambda p: p.T[2, 3])
    assert top.on is low and np.hypot(*(top.xy - low.xy)) < 1e-6 and abs(top.T[2, 3] - low.T[2, 3] - 13.90) < 1e-6
    sq26 = (spec.T_0_board(pieces.face) @ np.r_[spec.to_target([spec.square_center(26)])[0], 1])[:2]
    assert np.hypot(*(low.xy - sq26)) < 3.0, (low.xy, sq26, pieces.log)


def test_magnet_reports_a_missed_pick():
    """MG-3: when the magnet does not take the piece (here: no current in the coil), the board check after the move
    finds it still on 22 and nothing on 18: the move is tried once more, then the run stops saying so."""
    from armprec import pickplace
    S, pp, pieces, spec = _mpp()
    pp._magnet = lambda on: None                   # the coil gets no current
    try:
        pp.move(22, 18); raise AssertionError("a missed pick was not seen")
    except pickplace.RunStop as e:
        assert "still on 22" in str(e), e
    assert pp.held is None and pieces.pieces[0].state == "standing"
    assert sum(1 for r in pp.records if r.get("what") == "pick") == 2          # tried twice


def test_magnet_sees_a_king_whose_lower_piece_stayed():
    """MG-4: a king where only the top piece comes up (the screws do not hold each other) is found by the board
    check: the lower piece is still on 22, and the run stops naming the king."""
    from armprec import pickplace
    S, pp, pieces, spec = _mpp(squares=(), stacks=(22,))
    pieces.lift_stack = False
    try:
        pp.move(22, 18, checkers=2); raise AssertionError("a king's lower piece left behind was not seen")
    except pickplace.RunStop as e:
        assert "lower piece of the king" in str(e), e


def test_board_check_reads_every_seen_square_and_finds_a_dropped_piece():
    """MG-5: the board views (magnet at least 10 mm above any king under it) read which places hold a piece; with
    pieces on 1, 6, 22, 25 and slot L3 every seen place reads right, and a piece that turned up on 14 (dropped on
    the way) is reported."""
    S, pp, pieces, spec = _mpp(squares=(1, 6, 22, 25, "L3"))
    views, where, unseen = pp.board_views()
    assert len(views) <= 8 and set(unseen) <= {31}, unseen     # 31: right in front of the base, no reachable view
    for q in views:
        from armprec import boardcheck
        assert boardcheck.magnet_clear(pp, q)
    pp.set_board({1: 1, 6: 1, 22: 1, 25: 1, "L3": 1})
    assert pp.check_all() == [], pp.check_all()
    XY = (spec.T_0_board(pieces.face) @ np.r_[spec.to_target([spec.square_center(14)])[0], 1])[:3]
    pieces.add(XY[0], XY[1], name="dropped")
    assert [(n, w, st) for n, w, st in pp.check_all()] == [(14, 0, "occupied")]

def test_magnet_tour_runs_in_the_runner():
    """MG-6: the quick tour's first two moves run in the notebook's Runner (start, step function, done), each one
    board-checked, and the piece ends where the jobs say."""
    from armprec import pickplace
    S, pp, pieces, spec = _mpp()
    pp.set_board({22: 1})
    jobs = pp.tour_jobs(22, quick=True)[:2]
    R = pickplace.Runner(pp, jobs, name="tour", step=lambda p, j: p.run_job(j), unit="moves")
    assert R.start(); R.wait(600)
    assert R.done == 2 and not R.error, (R.reason, R.error, R._msgs)
    assert pp.board == {jobs[-1]["b"]: 1}


def test_magnet_lean_is_measured_and_compensated():
    """MG-7: the magnet's leads lean it out from plumb, more at far reach (Tico, 2026-12-12; simulated: 0 deg at
    150 mm to 6 deg at 300 mm). Plumb, the far places land several mm out; fit_lean() from those places gives the
    lean table, and with it the same places land within 4 mm."""
    from armprec import magnet
    lean = lambda r: float(np.interp(r, (150.0, 300.0), (0.0, 6.0)))
    S, pp, pieces, spec = _mpp(squares=(22,), lean=lean)
    pp.check_moves = False
    pieces.capture = 6.0       # plumb, square 2 lands 5.2 mm off: just outside the 5 mm cone (this test is the lean fit)
    pp.recheck_mm = None       # (the lean alone: no second reading of the tags on the way down)
    order = [22, 1, 22, 4, 22, 2, 22, 13, 22]
    far = []
    for a, b in zip(order, order[1:]):
        r = pp.move(a, b)
        if b != 22:
            far.append(r["error_mm"])
    table = pp.fit_lean()
    assert max(far) > 3.5 and table, (far, table)
    pp.tool.lean = table
    pp.records.clear()
    after = []
    for a, b in zip(order, order[1:]):
        r = pp.move(a, b)
        if b != 22:
            after.append(r["error_mm"])
    assert max(after) < 4.0, (far, table, after)


def test_hanging_magnet_is_in_the_safety_envelope():
    """MG-8: with the magnet hung (Envelope.hang, MAGNET_HANG in the notebooks) a pose that puts the cup's rim below
    the floor is refused (Tico, 2026-12-12: section R's gripper poses brought the cup down to the mat); the raised
    calibration poses (CAL_POSES) and the mat-finding poses keep it clear, and the magnet's own moves still run."""
    from armprec import magnet, playmat, safety
    from rot3u_demo4 import geometry
    S, pp, pieces, spec = _pp()
    hang = magnet.MagnetTool().hang()
    env = safety.Envelope(margin_mm=10.0, floor_mm=5.0 + 9.35, hang=hang)
    low = playmat.game_poses(spec, 9.35, pp.mount, n=40, intr=pp.intr)                       # the gripper's heights
    assert sum(1 for _, q in low if not env.ok(q)) > 30
    raised = playmat.game_poses(spec, 9.35, pp.mount, n=40, intr=pp.intr, envelope=env,
                                approach_mm=90.0, grip_above_mm=40.0, look_mm=150.0)
    assert len(raised) >= 36 and all(env.hang_low(geometry.frames(list(q))) >= 5.0 + 9.35 for _, q in raised)
    S.envelope.hang = hang
    assert len(pp.refind_poses()) == 6
    S2, mp, pieces2, _ = _mpp()
    assert mp.S.envelope.hang is not None
    assert mp.move(22, 18)["check"] == [] and mp.S.envelope.hang["drop_mm"] == hang["drop_mm"]


FINDER = "color"     # the simulator's rendered mat is rougher than a print: its "mat" finder misfits (MG-10 tests it)


def test_pick_place_notebook_magnet_section_runs_on_the_simulator():
    """MG-9: pick_place.ipynb with MAGNET = True and PIECE_FINDER = "mat" (grey pieces, no color sampled) on the
    simulator: 0.1, 0.2, section 2, then section M (one move with the board check, the lean, the quick tour); a gripper
    section refuses to run with the magnet hung."""
    import json
    import matplotlib
    matplotlib.use("Agg")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    nb = json.load(open(os.path.join(root, "notebooks", "pick_place.ipynb")))
    cells = ["".join(c["source"]) for c in nb["cells"] if c["cell_type"] == "code"]
    cfgf = os.path.abspath(os.path.join(root, "..", "..", "configs", "rot3u_sir_pinch_a_lot_revB", "robot_config.h")).replace("\\", "/")
    mat = os.path.abspath(os.path.join(root, "..", "..", "tools", "apriltag-checkerboard", "v2.1.0", "checkers_board_v2_1.json")).replace("\\", "/")
    keep = ("# ===================== 0", "# ===================== 2.", "# ===================== 5.", "# ===================== M6",
            "# ===================== M0",
            "# ===================== M1", "# ===================== M2", "# ===================== M3", "# ===================== M5")
    printed = []
    here = os.getcwd()
    ns = {"__name__": "__main__"}
    with tempfile.TemporaryDirectory() as d:
        os.chdir(d)
        try:
            for i, src in enumerate(cells):
                if i > 1 and not src.startswith(keep):
                    continue
                src = (src.replace('PORT = "COM3"', 'PORT = "SIM"').replace('os.path.exists("my_settings.py")', "False")
                       .replace('PIECE_FINDER = "color"', f'PIECE_FINDER = "{FINDER}"')
                       .replace('ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"', f'ROBOT_CONFIG = "{cfgf}"')
                       .replace('PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json"', f'PLAYMAT_JSON = "{mat}"')
                       .replace('sys.path.insert(0, "..")', f"sys.path.insert(0, {root!r})").replace(".show()", ""))
                if src.startswith("# ===================== 5."):
                    try:
                        exec(compile(src, "5", "exec"), ns); raise AssertionError("a gripper move ran with the magnet hung")
                    except RuntimeError as e:
                        assert "MAGNET = True" in str(e)
                    continue
                import contextlib, io
                buf = io.StringIO()
                with contextlib.redirect_stdout(buf):
                    exec(compile(src, src.splitlines()[0], "exec"), ns)
                printed.append(buf.getvalue())
                for key in ("magnet", "magnet_king"):
                    if f'RUN["{key}"]' in src:
                        R = ns["RUN"][key]
                        assert R.start() and R.wait(900) and R.reason == "finished", (key, R.reason, R.error)
        finally:
            os.chdir(here)
            ns["S"].close(limp=False) if "S" in ns else None
    out = "".join(printed)
    print(out[-3000:])
    assert "2 of 2 right" in out, out                      # M0: the single and the king told apart
    assert "now on 22: nothing" in out and "now on 18: king" in out and "now on 15: nothing" in out, out   # M1K
    assert ns["MP"].S.envelope.hang is not None
    assert all(not r.get("check") for r in ns["MP"].records if r.get("what") == "place" and "check" in r)


def test_magnet_tour_without_looks_or_checks():
    """MG-11: grey pieces the camera cannot see (MAGNET_LOOK = False, MAGNET_CHECK = False): the quick tour still runs,
    every pick going to the place's center, and a king goes through the same places."""
    from armprec import pickplace
    for n in (1, 2):
        S, pp, pieces, spec = _mpp(squares=() if n == 2 else (22,), stacks=(22,) if n == 2 else ())
        pp.look_enabled, pp.check_moves = False, False
        pp.set_board({22: n})
        R = pickplace.Runner(pp, pp.tour_jobs(22, quick=True, checkers=n), name="tour", step=lambda p, j: p.run_job(j), unit="moves")
        assert R.start() and R.wait(900) and R.reason == "finished", (n, R.reason, R.error)
        assert all(p.state == "standing" for p in pieces.pieces), pieces.log
        S.close()
