import nbformat as nbf, sys
nb = nbf.v4.new_notebook()
md, code = nbf.v4.new_markdown_cell, nbf.v4.new_code_cell
C = []


def sec(title, what, run, expect=None, fails=None, extra=None):
    t = f"## {title}\n\n**What it does:** {what}\n\n**Run:** {run}"
    if expect:
        t += f"\n\n**You should see:** {expect}"
    if fails:
        t += f"\n\n**If it fails:** {fails}"
    if extra:
        t += "\n\n" + extra
    C.append(md(t))


C.append(md("""# Arm precision, Stage 0 and a first repeatability run

Copyright (c) 2026 Tico Hannan. BSD-3-Clause. Design: `docs/design.md` (DD-PREC).

The gripper camera looks at a printed AprilTag board on the table and measures its own pose from it. That
turns the camera into the ruler: how far the grasp point really lands from where it should, how much that
changes from visit to visit, and whether it depends on the direction the arm arrived from.

| Section | Result | Time |
| --- | --- | --- |
| 0 | settings, imports, robot file, a session that owns the camera and the arm | 1 min |
| 1 | printed AprilTag board (and a chessboard, if used) | ONCE, 10 min |
| 2 | control panel: camera on/off, arm connect/disconnect, poses, limp | any time |
| 3 | arm powered, board found, measurement poses chosen for where it lies | 2 min |
| 4 | camera intrinsics (from the board, by the arm; or from a hand-held chessboard) | ONCE per camera, 3–5 min |
| 5 | camera mount, board position, shoulder and elbow offsets, from 30–40 poses | 3 min |
| 6 | repeatability and direction effect at a few poses (Stage 1) | 7–15 min |
| 7 | results saved; arm parked | |

**Any ROT3U-type arm and camera.** Everything specific to one build is in cell 0.1: the robot's
`robot_config.h` (joint mapping, limits, link lengths: map a new arm with `servo_tester`, see
`rot3u-finalproject/docs/GETTING-STARTED.md` part 4), the camera (index, size, rotate/flip as set in the color
picker), and a rough camera mount (the fit in section 5 measures the real one). Poses are computed from the
robot file, so they suit that arm.

**Before you start:** `firmware/servo_bridge/servo_bridge.ino` (v0.3) on the Mega, the Arduino Serial Monitor
closed, the board printed (section 1) and taped flat on the table in front of the robot, its center about
25–30 cm from the base axis (section 3 finds it wherever it is and says if it is too close). `PORT = "SIM"` runs
everything on the simulator.

**Running cells in any order.** After 0.1 and 0.2, every section opens the camera and the serial port itself if
they are not open, and reopens them if they stopped (cable pulled, a cell interrupted, a failed open). Running
0.2 again closes what the earlier session held. If something still seems stuck, run `S.reset()` (or press
**release all** in the panel): it closes every camera and serial port this kernel holds, whichever cell opened
them. No kernel or computer restart is needed. If the camera still will not open after that, another program
has it (the error lists other Python kernels and color pickers running) or its driver is stuck: unplug the
camera, wait 5 s and plug it back in.

**Safety.** Every move is checked before it starts: the wrist, gripper and camera must stay at least
`SAFETY["margin_mm"]` from the base, the waist bracket and shoulder servo, and the upper arm, and every part at
least `SAFETY["floor_mm"]` above the table, all along the way (the shapes come from the arm's CAD; the jaws are
taken fully open). A move that would pass too close goes up through a high pose instead; one that cannot be
made safe is refused before anything moves, with the reason. `S.check(pose)` tells you without moving. The
notebook's **stop** button (■) during a move stops the arm where it is."""))

sec("0.1 Settings", "Everything that differs between arms, cameras and set-ups. Keep your own values in "
    "`my_settings.py` next to this notebook (only the lines you change): updates to the notebook never overwrite it.",
    "**REQUIRED**, first. Run it; it says which values came from `my_settings.py`.")
C.append(code('''# ===================== 0.1 Settings (REQUIRED) =====================
PORT = "COM3"                     # or "SIM"
ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"   # YOUR arm's file
# the gripper camera: found by its USB id (vid, pid) or a part of its name, so a laptop's built-in camera is never
# picked by mistake when Windows renumbers the cameras (A.5a of Demo 4, or S.list_cameras(), shows them).
# index is only a tie-breaker. width, height and orientation as set in the color picker.
CAMERA = dict(name="ELP", index=1, width=640, height=480, fmt="YUY2", orientation=(180, False, False))   # the HBVCAM before 2026-11-22: dict(name="HBVCAM", vid=0x058F, pid=0x3861, ...)
# ELP-USBFHD01M (elp_camera_bracket): name="ELP" (or its vid/pid from S.list_cameras()), fmt="YUY2": the lens file was made in YUY2
# (MJPG asked for was not given until 2026-12-09; MJPG frames 640 x 480 differently, 12.7 % larger), orientation=(180, False, False); CAMERA_FILE "results/camera_elp_640x480.json"; F_PX_GUESS about 310;
# MOUNT pos_5 about (35.0, 0.0, -55.0) (lens 5.5 mm higher than the HBVCAM bracket's)
CAMERA_FILE = "results/camera_elp_640x480.json"   # intrinsics (section 4 writes it; one file per camera, size, orientation)
F_PX_GUESS = 720.0                # focal length guess in pixels at CAMERA width until section 4 measures it
# rough camera mount in DH frame 5 (mm): lens 29.5 mm above the gripper axis, 55 mm behind the grasp point,
# looking along the gripper, picture upright. Section 5 measures the real one; this only needs to be close.
MOUNT = dict(pos_5=(29.5, 0.0, -55.0), up_5=(1.0, 0.0, 0.0), right_5=(0.0, 1.0, 0.0))
# True: section 5 keeps the camera at MOUNT's pos_5 (measured on the arm) and fits only where it points. Use it once
# pos_5 is measured: a free position trades against the joint offsets. ELP on Sir Pinch-a-lot, measured 2026-11-28:
# pos_5=(34.1, -0.8, -52.0)
MOUNT_FIXED = False
CAMERA_TILT_DEG = 20              # the bracket on the arm (default 20 since 0.8.2). None: MOUNT above. 0, 15, 20, 25: the ELP on elp_camera_bracket (0) or elp_camera_bracket_20,
                                  # mount from the bracket's drawing (armprec.follow.elp_bracket_mount), held (MOUNT_FIXED)

# ---- what the camera measures against: "grid" (the AprilTag board of section 1) or "playmat" (the checkers play mat,
# tools/apriltag-checkerboard/v2.0.0, taped where the game expects it: centered on the base x axis, near edge 126 mm
# from the base axis, or PLAYMAT_NEAR_EDGE_MM, on the plexiglass). With "playmat" the measurement poses are the game's own approach and look
# poses over the dark squares, and section 5 also reports the error in the game's board coordinates.
TARGET = "playmat"
PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json"
PLAYMAT_SCALE_BAR_MM = 100.0      # the mat's 100 mm bar (in front of the board) as measured on the print
PLAYMAT_NEAR_EDGE_MM = 124.0      # where the mat lies: the checkers board's near edge from the waist axis, by ruler (None: the game's 126)
                                  # (None: 126 mm, where the checkers game puts it; the game needs the same number)
PLAYMAT_TAGS = ("big", "small", "margin")   # which tags count: the corner tags (ids 0-3), the small ones (200-255), or both

# the printed AprilTag board (section 1) and how its 100 mm scale bar measured on paper
BOARD = dict(nx=5, ny=6, tag_mm=30.0, gap_mm=8.0, first_id=100)   # ids 100-129: clear of the checkers board's tags 0-3
SCALE_BAR_MM = 100.0
BOARD_CENTER_XY = (290.0, 0.0)    # rough board center, mm from the servo 0 axis (x along theta1 = 0, y to the left)
BOARD_THICKNESS_MM = 9.35         # what the board's printed face sits on above the table (paper on the plexiglass: 9.35; paper on the table: 0)

REDO_LENS = False                 # True: calibrate the lens again even if CAMERA_FILE exists (the old file is kept as .old)
INTRINSICS = "board"              # "board": the arm looks at the tag board from 10 poses x 3 wrist rolls; "chessboard": you hold one
INTRINSICS_ROLLS = (0, 60, 120)   # wrist roll angles for the board method (deg): watch that the camera cable has slack
CHESS = dict(cols=9, rows=6, square_mm=25.0)
SAFETY = dict(margin_mm=10.0, floor_mm=5.0)   # clearance from the arm's own parts / above the table (mm)
MAGNET = True                     # the magnet hanger is on the gripper (False: taken off; the gripper's own poses again)
MAGNET_TRAVEL_MM = 46.0           # the magnet's cup this far over the mat whenever the arm moves (a king 36.8 + 9): it
                                  # must not sweep across pieces. Lower it (e.g. 5) for section R on an empty mat
MAGNET_HANG = dict(point_5=(-8.72, -17.17, 33.07), drop_mm=46.4)   # the hung magnet with the cone cup (hanger 0.4.0): every
                                  # pose keeps its rim floor_mm above the mat, like the arm's own parts (with MAGNET)
CAL_POSES = dict(approach_mm=90.0, grip_above_mm=40.0, look_mm=150.0)   # the camera-mount / joint fit poses, raised for the
                                  # magnet (with MAGNET): at the gripper's heights (55, 9, 110) the cup's rim would be 16 mm below the mat
POSES = {}                        # extra or replacement poses, name: [theta1..theta5 deg], e.g. {"park": [0, 90, -45, -45, 0]}

KINECAL_POSES = 40                # section 5
FRAMES = 10                       # frames averaged per measurement
SETTLE_S = 1.5                    # wait after arriving (the arm wobbles)
STILL = dict(mm=0.4, window=12, timeout_s=5.0)   # then wait until the camera stops swaying (trials.STILL); None: no wait
SCAN_GRIP = "open"                # gripper while the camera measures tags: "open" (closed, the jaw tips cover the picture's bottom),
                                  # "hold" (as before 0.8.2), or a pulse in us
REPEAT_POSES = 4                  # section 6: poses, repetitions, arrival directions
REPEATS = 3
DIRECTIONS = ("all+", "all-", "alt+", "alt-")
APPROACH_US = 60.0
FINISH = "hold"                   # section 7: "hold" (stays powered in level_view) or "limp" (asks you to hold it)

# ---- YOUR settings: put them in my_settings.py next to this notebook (same lines as above, only the ones you
# change). git does not track that file, so "git pull" and "git restore" never touch it; it replaces the values above.
import os
if os.path.exists("my_settings.py"):
    _before = dict(globals())
    exec(open("my_settings.py", encoding="utf-8").read())
    print("from my_settings.py:", ", ".join(k for k in globals() if not k.startswith("_") and k != "In"
                                            and (k not in _before or globals()[k] is not _before[k])) or "nothing")
else:
    print("no my_settings.py: using the values in this cell")'''))

sec("0.2 Imports, robot, session", "Loads the packages and the robot file, makes the board and the measuring object, "
    "loads the camera intrinsics if section 4 saved them before, and makes the session `S` that owns the camera "
    "and the arm. Running it again closes the previous session's camera and port first.",
    "**REQUIRED**, after 0.1 (and again after changing 0.1).",
    "the robot's joints, the board size, the intrinsics in use, and the named poses this arm can reach.")
C.append(code('''# ===================== 0.2 Imports, robot, session (REQUIRED) =====================
import os, sys, time, json
import numpy as np
import matplotlib.pyplot as plt
sys.path.insert(0, "..")
from rot3u_demo4 import robot, vision, sim, geometry
from armprec import targets, intrinsics, kinecal, ik, trials, simcam, session, cpa, playmat, follow
import armprec
NEEDS = "0.8.4"                                   # the armprec version this notebook was written for
if tuple(map(int, armprec.__version__.split("."))) < tuple(map(int, NEEDS.split("."))):
    raise RuntimeError(f"this kernel still has armprec {armprec.__version__} loaded; the notebook needs {NEEDS}. "
                       "The code was updated (git pull) after the kernel started: Kernel > Restart, then run 0.1 and 0.2")
print("armprec", armprec.__version__)
session.release_all(say=lambda s: None)     # whatever earlier cells left open: camera, serial port
SIM = PORT == "SIM"
STAMP = time.strftime("%Y%m%d_%H%M%S")
os.makedirs("results", exist_ok=True)
robot.load_config(ROBOT_CONFIG)
print(robot.describe())
PLAYMAT = TARGET == "playmat"
if PLAYMAT:
    spec = playmat.PlayMatSpec(PLAYMAT_JSON, use=PLAYMAT_TAGS, near_edge_mm=PLAYMAT_NEAR_EDGE_MM).scaled(PLAYMAT_SCALE_BAR_MM)
    BOARD_CENTER_XY = tuple(spec.board_center_in_base())     # where the game puts it
    print(spec.describe())
    EVAL_PTS = spec.to_target([[100, 100], [100, -100], [-100, -100], [-100, 100], [0, 0]])   # the 8 x 8 board's corners, center
else:
    spec = targets.BoardSpec(**BOARD).scaled(SCALE_BAR_MM)
    print(f"board {spec.nx} x {spec.ny} tags of {spec.tag_mm:.2f} mm, {spec.size_mm[0]:.1f} x {spec.size_mm[1]:.1f} mm, ids {spec.first_id}+")
    EVAL_PTS = None
if CAMERA_TILT_DEG is None:
    mount = geometry.CameraMount(**MOUNT, f_px=F_PX_GUESS, ref_width=CAMERA["width"])
else:
    mount = follow.elp_bracket_mount(CAMERA_TILT_DEG, f_px=F_PX_GUESS, ref_width=CAMERA["width"])
    MOUNT_FIXED = True
    print(f"camera: ELP on the {CAMERA_TILT_DEG} deg bracket, mount from its drawing {mount.pos_5}, held in the fit")
if os.path.exists(CAMERA_FILE) and not SIM:
    intr = targets.Intrinsics.load(CAMERA_FILE)
    print(f"intrinsics from {CAMERA_FILE}: f {intr.f_px:.1f} px, rms {intr.rms_px:.2f} px, {intr.n_views} views")
else:
    intr = targets.Intrinsics.nominal(CAMERA["width"], CAMERA["height"], F_PX_GUESS)
    print(f"intrinsics: nominal (f {F_PX_GUESS:g} px, no distortion) until section 4 measures them")
meter = targets.PoseMeter(spec, intr, min_tags=3)
world = None
if SIM:      # simulated arm with a hidden camera mount, joint offsets and a slightly different lens
    world = sim.SimWorld(pose="TABLE", clutter=False)
    R0B = np.column_stack([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])
    T0B = np.eye(4); T0B[:3, :3] = R0B; T0B[:3, 3] = np.array([*BOARD_CENTER_XY, 0.0]) - R0B @ spec.center_mm()
    if PLAYMAT:   # the mat taped 2 mm too far out and 3 mm to the left, turned 0.5 deg, on the plexiglass
        _a = np.radians(0.5); _R = np.array([[np.cos(_a), -np.sin(_a), 0], [np.sin(_a), np.cos(_a), 0], [0, 0, 1]])
        _Tn = spec.T_0_board(BOARD_THICKNESS_MM); _c = spec.center_mm()
        T0B = np.eye(4); T0B[:3, :3] = _R @ _Tn[:3, :3]
        T0B[:3, 3] = (_Tn @ np.r_[_c, 1])[:3] + np.array([2.0, 3.0, 0.0]) - T0B[:3, :3] @ _c
    _f = F_PX_GUESS if PLAYMAT else 700.0           # the play mat run is tried without section 4: lens as guessed
    true_lens = targets.Intrinsics([[_f, 0, 326], [0, _f, 236], [0, 0, 1]], [0, 0, 0, 0, 0], (CAMERA["width"], CAMERA["height"]))
    _true_mount = geometry.CameraMount(pos_5=tuple(np.array(mount.pos_5) + [0.5, 0.5, 1.0]), up_5=mount.up_5,
                                       right_5=mount.right_5) if MOUNT_FIXED else geometry.CameraMount(pos_5=(31.0, 1.5, -58.0))
    camera_factory = lambda w: simcam.SimBoardCamera(w, spec, true_lens, T0B, _true_mount, offsets_deg=(1.5, -2.0, 1.0, 2.5, 0.0),
                                                   px_per_mm=6.0 if PLAYMAT else 8.0)
else:
    camera_factory = None
trials.STILL = STILL
trials.SCAN_GRIP_US = (robot.GRIP_OPEN_US if SCAN_GRIP == "open" else None if SCAN_GRIP == "hold" else float(SCAN_GRIP))
S = session.Session(PORT, CAMERA, STAMP, settle_s=SETTLE_S, mount=mount, poses=POSES, sim_world=world,
                    sim_camera_factory=camera_factory,
                    safety_cfg=dict(SAFETY, floor_mm=SAFETY["floor_mm"] + BOARD_THICKNESS_MM, hang=dict(MAGNET_HANG, floor_mm=BOARD_THICKNESS_MM + MAGNET_TRAVEL_MM, over_x_mm=(PLAYMAT_NEAR_EDGE_MM or 126.0) - 18.0) if MAGNET else None))   # keep clear of the board's face
print("magnet hanger: " + (f"ON - every pose keeps its rim {SAFETY['floor_mm']:g} mm above the mat; calibration poses raised"
                           if MAGNET else "off (MAGNET = False): the gripper's own poses"))
print("named poses:", {k: [round(v) for v in q] for k, q in S.poses.items()})
RESULTS = {"stamp": STAMP, "robot": robot.ROBOT_NAME, "board": spec.to_dict(), "camera": CAMERA}
from dataclasses import asdict
RAW = {"stamp": STAMP}                            # raw measurements: written to results/<stamp>_raw.json as they come


def save_raw():
    with open(f"results/{STAMP}_raw.json", "w") as f:
        json.dump(RAW, f, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))'''))

sec("1. Print the targets", "Writes the AprilTag board page (with a 100 mm scale bar) and, for the chessboard method of "
    "section 4, a chessboard page. Both are US Letter (8.5 × 11 in) with the targets drawn in true millimetres, so A4 "
    "works too.", "**ONCE**. Print at 100% (\"actual size\"), measure the scale bar and put the result in `SCALE_BAR_MM` "
    "(0.1). Tape the board flat on the table.", "the file names.")
C.append(code('''# ===================== 1. Printable targets (ONCE) =====================
if PLAYMAT:
    print("play mat: print tools/apriltag-checkerboard/v2.0.0/checkers_board_v2.pdf (its README: print at 100 %, fold, "
          "tape, near edge 126 mm from the base axis, centered on it; elsewhere: set PLAYMAT_NEAR_EDGE_MM)")
print(targets.save_printable(targets.BoardSpec(**BOARD), "results/apriltag_board.pdf"))
print(intrinsics.Chessboard(**CHESS).save_printable("results/chessboard.pdf"))'''))

sec("2. Control panel", "Buttons for the camera (on, off, a picture with the tags marked), the arm (connect, "
    "disconnect, status, release all), moving to a named pose, and letting the arm go limp. Starting joints that are off, and going "
    "limp, need the box \"arm is supported by hand\" ticked. The same commands work in any cell:",
    "**OPTIONAL**, any time. Each section below also switches on what it needs by itself.",
    extra="""| Command | Does |
| --- | --- |
| `S.camera_on()`, `S.camera_off()` | open or release the camera (release it before using the color picker) |
| `S.arm_on()`, `S.arm_off()` | open the serial port and send the arm's limits / close it; the arm keeps holding |
| `S.go("level_view")` | move to a named pose (asks before starting joints that are off) |
| `S.go([0, 90, -45, -45, 0])` | move to joint angles in degrees (theta1..theta5) |
| `S.limp()` | all joints off (asks you to hold the arm) |
| `S.status()` | camera, arm pulses and angles, named poses |
| `S.list_cameras()` | the cameras Windows reports now, and which one the settings pick |
| `S.check("table")` | is that pose clear of the base, the shoulder and the table, and the move there from here? (moves nothing) |
| `S.reset()` | close every camera and serial port this kernel holds (any cell's); the next section reopens them |

`level_view`: gripper level and pointing straight ahead, every joint well inside its range (computed from the robot file).
`board`: the pose from which section 3 found the board. Add your own in `POSES` (0.1).""")
C.append(code('''# ===================== 2. Control panel (OPTIONAL) =====================
S.panel(meter)'''))

sec("3. Power up and find the board", "Opens the camera and the arm, powers up into a pose aimed at `BOARD_CENTER_XY`, "
    "and looks for the board; if it is not in view, the arm looks around (base turned, gripper tilted). From the first good "
    "picture it works out where the board really lies and chooses the measurement poses for that place.",
    "**REQUIRED**. Hold the arm near the first pose when asked; type `yes`.",
    "\"looked from ...\" lines, a picture with the tags outlined, \"board found at x ..., y ... mm, turned ... deg\", and the "
    "number of measurement poses (25 or more is good).",
    "fewer than 25 poses, or a WARNING that the board is too close: move the board farther out (center 25-30 cm from "
    "the servo axis, near edge about 15 cm out); the poses that would bring the gripper near the base are left out. "
    "Not found at all: light, flatness, focus; is it near `BOARD_CENTER_XY`?")
C.append(code('''# ===================== 3. Find the board (REQUIRED) =====================
S.camera_on(); S.arm_on()
S.lk.cmd("SHAPE * 0")                             # input shaping off: the raw arm is what is measured
_pose_fn = ((lambda: playmat.game_poses(spec, BOARD_THICKNESS_MM, mount, n=KINECAL_POSES, intr=intr, envelope=S.envelope, **(CAL_POSES if MAGNET else {})))
            if PLAYMAT else None)
poses, found, res, frame = trials.find_board(S, meter, BOARD_CENTER_XY, mount, n_poses=KINECAL_POSES, pose_fn=_pose_fn)
vision.show_inline(meter.draw(frame, res), 640)
if found is None:
    raise RuntimeError("board not found from any search pose")
print(f"board found at x {found[0]:.0f}, y {found[1]:.0f} mm, turned {found[2]:.0f} deg ({res.n_tags} tags, "
      f"reprojection {res.reproj_px:.2f} px); {len(poses)} measurement poses"
      + ("" if (len(poses) >= 25 or PLAYMAT) else "  <- few: move the board farther out (center 25-30 cm from the axis)"))
if PLAYMAT:
    print(f"the game puts the board's center at ({BOARD_CENTER_XY[0]:.0f}, 0); found {found[0] - BOARD_CENTER_XY[0]:+.0f} mm in x, "
          f"{found[1]:+.0f} mm in y (rough: from one picture and the arm model); measurement poses: "
          f"{sum('approach' in n for n, _ in poses)} game approach poses, {sum('look' in n for n, _ in poses)} look poses")
else:
    print(f"next time in 0.1: BOARD_CENTER_XY = ({found[0]:.0f}, {found[1]:.0f})")
RESULTS["board_found"] = {"x": found[0], "y": found[1], "yaw_deg": found[2]}
RAW["poses"] = poses; RAW["board_found"] = found; save_raw()'''))

sec("4. Camera intrinsics", "The camera's focal lengths, center and lens distortion. **board** (default): the arm visits "
    "the 10 highest of the measurement poses (camera farthest from the board, gripper farthest from the base), each at "
    "three wrist rolls (0, 60, 120 deg: turning the camera about its own axis is what "
    "fixes the picture's center), and keeps the tag corners seen from each; no hands, nothing else to print. Watch the "
    "camera cable while the wrist rolls. Only poses that stay clear at every roll are used (rolling swings the jaws and the "
    "gripper servo). If the camera drops out partway, the cell stops with what it kept; check the cable, replug the "
    "camera if needed and run the cell again: it continues from the view where it stopped. **chessboard**: "
    "the arm goes to `level_view` (camera looking straight ahead) and you hold the printed chessboard 30–50 cm in front of "
    "it, moving it around the picture; a live picture shows what is found.",
    "**ONCE** per camera, size and orientation. **SKIP IF** 0.2 printed \"intrinsics from ...\" (delete the file to redo).",
    "f near the guess (the HBVCAM at 640 wide: about 700-720 px), rms under 0.5 px, the file saved.",
    "rms over 1 px: blurred pictures or a bent sheet. The per-view errors show the worst views.")
C.append(code('''# ===================== 4. Intrinsics (ONCE per camera) =====================
if os.path.exists(CAMERA_FILE) and not SIM and not REDO_LENS:
    print(f"using {CAMERA_FILE} (f {intr.f_px:.1f} px); set REDO_LENS = True in my_settings.py to calibrate again")
else:
    S.camera_on()
    if INTRINSICS == "board":
        plan = intrinsics.board_view_set(poses, 10, INTRINSICS_ROLLS, env=S.envelope)
        print(f"{len(plan)} views planned: " + ", ".join(n for n, _ in plan[:3]) + ", ...")
        if len(plan) < 6 * len(INTRINSICS_ROLLS):
            raise RuntimeError("too few safe views: move the board farther out and run section 3 again, or use "
                               "INTRINSICS = 'chessboard' (the arm stays at level_view, looking straight ahead)")
        BOARD_VIEWS = globals().get("BOARD_VIEWS", {})   # kept between runs: a rerun continues where it stopped
        views = intrinsics.board_views(S, meter, plan, done=BOARD_VIEWS)
        RAW["board_views"] = {n: None if v is None else [v[0].tolist(), v[1].tolist()] for n, v in BOARD_VIEWS.items()}
        save_raw()
        intr, per = intrinsics.calibrate_from_board(views, (CAMERA["width"], CAMERA["height"]), note=f"{STAMP}, board, {CAMERA}")
    else:
        S.go("level_view")
        coll = intrinsics.Collector(S.cam, intrinsics.Chessboard(**CHESS))
        if coll.auto(n=20, interval_s=1.5, timeout_s=180) < 10:
            raise RuntimeError(f"only {len(coll.views)} views: run this cell again")
        intr, per = coll.calibrate(note=f"{STAMP}, chessboard, {CAMERA}")
    print(f"f {intr.f_px:.1f} px, center ({intr.K[0][2]:.1f}, {intr.K[1][2]:.1f}), rms {intr.rms_px:.2f} px, "
          f"{intr.n_views} views; worst views {sorted(range(len(per)), key=lambda i: -per[i])[:3]}")
    if not SIM:
        if os.path.exists(CAMERA_FILE):
            os.replace(CAMERA_FILE, CAMERA_FILE + ".old")
        intr.save(CAMERA_FILE); print("saved", CAMERA_FILE)
    meter = targets.PoseMeter(spec, intr, min_tags=3)
    mount.f_px = intr.f_px * mount.ref_width / intr.size[0]
RESULTS["intrinsics"] = {"f_px": intr.f_px, "rms_px": intr.rms_px, "n_views": intr.n_views, "K": intr.K, "dist": intr.dist}'''))

sec("4d. Joint calibration by sweeps", "With the board flat on the table where section 3 found it, the arm picks one pose "
    "that looks at it, then sweeps each joint in turn (base, shoulder, elbow, wrist pitch) a few degrees up and back down "
    "with the others still, the camera measuring its pose against the board at every stop. From that, with no ruler: each "
    "joint's real slope (us/deg) and dead band, where the joint axes are, the shoulder's height above the table and the "
    "shoulder-elbow and elbow-wrist distances, and the shoulder's and elbow's zeros. The new slopes and zeros are put in "
    "use for the rest of this notebook, and the lines to paste into robot_config.h are printed. The stops are saved as "
    "they come, so a rerun after an interruption goes on where it stopped.",
    "after section 4 (the lens calibration). Board flat (on the plexiglass or taped down), center 22-30 cm from the waist "
    "axis; set `BOARD_THICKNESS_MM` if the printed face is not on the table itself. About 5 minutes; the arm moves.",
    "the sweep pose and each joint's range, one line per sweep, then per joint: slope against robot_config.h (from the "
    "camera's rotation and, separately, from its path), dead band; the geometry; a ruler check (the distance from the "
    "waist axis to the board's corner, to measure with your ruler); the fit over all stops before and after; and the "
    "robot_config.h lines.",
    "a slope from rotation and from path more than 2 % apart: that joint's sweep was too short or the board too far; "
    "a ruler check off by more than about 5 mm: the lens or the board's printed scale.")
C.append(code('''# ===================== 4d. Joint calibration by sweeps =====================
S.camera_on()
center = found[:2] if "found" in globals() else BOARD_CENTER_XY
Q_SWEEP, SWEEPS = cpa.choose_q0(center, mount, env=S.envelope, board_z_mm=BOARD_THICKNESS_MM, say=print)
SWEEP_STOPS = globals().get("SWEEP_STOPS", [])          # kept between runs: a rerun goes on where it stopped
if globals().get("SWEEP_FROM") != [round(v, 2) for v in Q_SWEEP]:
    SWEEP_STOPS = []                                    # a different sweep pose: start over
SWEEP_FROM = [round(v, 2) for v in Q_SWEEP]
try:
    cpa.run(S, meter, Q_SWEEP, SWEEPS, frames=FRAMES, done=SWEEP_STOPS)
finally:
    cpa.save(SWEEP_STOPS, f"results/{STAMP}_sweeps.json")
JCAL = cpa.analyze(SWEEP_STOPS, Q_SWEEP, board_thickness_mm=BOARD_THICKNESS_MM)
print(cpa.report(JCAL, spec))
print("fit over all stops, robot_config.h as loaded:", cpa.check(SWEEP_STOPS, spec.center_mm(), mount, BOARD_THICKNESS_MM).report().splitlines()[0])
cpa.apply(JCAL)
print("fit over all stops, new values:             ", cpa.check(SWEEP_STOPS, spec.center_mm(), mount, BOARD_THICKNESS_MM).report().splitlines()[0])
print("fit over all stops, new values + dead band: ", cpa.check(SWEEP_STOPS, spec.center_mm(), mount, BOARD_THICKNESS_MM, JCAL).report().splitlines()[0])
print("\\nrobot_config.h JOINTS lines with the new values:")
print(cpa.config_text(JCAL))
RESULTS["joint_calibration"] = JCAL
with open(f"results/{STAMP}_joint_cal.json", "w") as f:
    json.dump(JCAL, f, indent=1, default=float)'''))

sec("4b. Focal-length check", "Checks the lens's focal length with nothing on the arm: the arm goes to `level_view` "
    "(camera looking straight ahead) and the printed board stands upright in front of it, taped to a box or a book, "
    "square to the camera with one tag on the red cross in the middle of the picture (the board's rows are 6 tall, so a gap may sit in the middle: raise or lower the board by half a tag). Lay a ruler on the table along the line of sight "
    "and slide the board to three distances about 5 cm apart (for example 20, 25 and 30 cm on the ruler). Only the "
    "differences between the ruler readings matter, so the ruler's zero can sit anywhere. Each reading takes a picture "
    "and measures the middle tag.",
    "**OPTIONAL**: when section 5's angle check reports pitch off 1.000 (a misjudged field of view reads tilts wrong).",
    "the pixels per mm at each distance, then the focal length and the section 4 value beside it. Within 3 % of each "
    "other: the lens calibration is right, and the joints' slopes are what is off.")
C.append(code('''# ===================== 4b. Focal-length check (OPTIONAL) =====================
from IPython.display import display, Image as IPImage
S.camera_on(); S.go("level_view")
lens = (geometry.frames(S.poses["level_view"])[5] @ mount.T_5c())[:3, 3]
print(f"the lens is about {lens[2]:.0f} mm above the table and {lens[0]:.0f} mm in front of the waist axis: "
      f"stand the board facing the camera with one tag on the red cross (green outline = close enough)")
view = display(IPImage(data=vision.to_jpeg(intrinsics.center_view(S.frame(), meter)[0])), display_id=True)
READINGS = []
while True:
    t = input(f"{len(READINGS)} readings. Enter = new picture; a number = ruler reading at the board (mm); d = done: ").strip()
    img, r = intrinsics.center_view(S.frame(), meter)
    view.update(IPImage(data=vision.to_jpeg(img)))
    if t.lower() == "d":
        if len(READINGS) >= 2:
            break
        print("  need at least two readings (three is better), 5 cm or more apart"); continue
    if not t:
        continue
    if r is None or r[1] > 40:
        print("  not taken: move the board so a tag sits on the cross (the outline turns green)"); continue
    READINGS.append((float(t), r[0]))
    print(f"  {t} mm: {r[0]:.3f} px/mm (tag {r[2]}, {r[1]:.0f} px from the middle)")
f_chk, zero, rms = intrinsics.focal_check(READINGS)
print(f"focal length from the ruler: {f_chk:.0f} px (line fit {rms:.1f} mm); section 4 gave {intr.f_px:.0f} px "
      f"({100 * (intr.f_px / f_chk - 1):+.0f} %)")
RESULTS["focal_check"] = {"readings": READINGS, "f_px": f_chk, "section4_f_px": intr.f_px}'''))

sec("4c. Joint angle check", "With the board standing where 4b had it, each joint in turn moves 6 deg below and 6 deg "
    "above `level_view` (each time arriving from below, so the dead band sits the same way), and the camera measures how "
    "far it turned. Base turns the camera about an axis across the line of sight just as the pitch joints do, and its "
    "slope already checked out, so it is the reference.",
    "**OPTIONAL**: after 4b, when section 5's angle check reports pitch off 1.000. Board in view, at least 5 cm past the "
    "jaw tips; the arm moves.",
    "one line per joint: commanded 12 deg, what the camera saw, and the ratio. Base near 1.000 and a pitch joint off: that "
    "joint's us/deg in robot_config.h is off. All low together: the camera's tilt readings are.")
C.append(code('''# ===================== 4c. Joint angle check (OPTIONAL) =====================
S.camera_on(); S.go("level_view")
JOINT_CHECK = trials.joint_rotation_check(S, meter, S.poses["level_view"], frames=FRAMES)
RESULTS["joint_check"] = JOINT_CHECK'''))

sec("5. Camera mount, board position, joint offsets", "Visits every measurement pose once (always arriving from "
    "below in pulse, so the play sits the same way), measures the camera's pose at each, then fits where the camera "
    "sits on the gripper, where the board lies, and the shoulder and elbow offsets. With `TARGET = \"playmat\"` it also "
    "gives the grasp point's error at each game pose in the game's board coordinates, twice: as the game will see it "
    "(the robot file as it is, the mat where the game assumes it) and as the arm model's own error (offsets and mat "
    "place fitted), with a map of the board.",
    "**REQUIRED** once per set-up (board moved, camera touched, arm re-calibrated: run again). About 3 s per pose.",
    "one line per pose, then the fit (the board taken flat on the table): residual, the mount in frame 5, the board origin "
    "and the offsets; then the angle check: how far the camera turned and tilted between poses against the commanded "
    "joint changes (1.000 is right). The measurements are also saved to results/<stamp>_raw.json.", "residual over 3 mm: backlash and servo dead band (section 6 measures them), a pose with few tags, or a board that is "
    "not flat. A pitch ratio off 1.000 by more than 5 %: see the message it prints.")
C.append(code('''# ===================== 5. Kinematic calibration (REQUIRED once per set-up) =====================
S.camera_on(); S.arm_on()
samples, cal_visits = trials.collect_kinecal(S.lk, S.cam, meter, poses, settle_s=SETTLE_S, frames=FRAMES, sleep=S.sleep)
cal = kinecal.fit(samples, spec.center_mm(), mount0=mount, fit_offsets=True, board_on_table=True,
                 board_z_mm=BOARD_THICKNESS_MM, fix_mount_pos=MOUNT_FIXED, pts_mm=EVAL_PTS)
print("camera position on the gripper:", "held at MOUNT pos_5 (MOUNT_FIXED)" if MOUNT_FIXED else "fitted")
print(cal.report())
CHECK = kinecal.angle_check(samples)              # the joints' angles against the camera, no arm model
print(kinecal.angle_check_text(CHECK))
RESULTS["angle_check"] = CHECK
RAW["kinecal_samples"] = [[list(map(float, q)), np.asarray(T).tolist()] for q, T in samples]
RAW["kinecal_visits"] = [asdict(v) for v in cal_visits]; save_raw()
print("CameraMount for Demo 4:", cal.mount(intr.f_px, intr.size[0]))
RESULTS["kinecal"] = {"rms_mm": cal.rms_mm, "worst_mm": cal.worst_mm, "T_5_cam": cal.T_5_cam.tolist(),
                      "T_0_board": cal.T_0_board.tolist(), "offsets_deg": cal.offsets_deg.tolist(), "poses": cal.n}
plt.figure(figsize=(6, 2.5)); plt.bar(range(len(cal.per_pose_mm)), cal.per_pose_mm); plt.ylabel("residual, mm")
plt.xlabel("pose"); plt.title("what a constant model cannot explain, per pose"); plt.tight_layout(); plt.show()
if PLAYMAT:   # in the game's own coordinates
    _names = [v.pose for v in cal_visits]
    print(playmat.placement_text(spec, BOARD_THICKNESS_MM, cal.T_0_board))
    # nothing fitted: the camera as mounted (MOUNT_FIXED: measured or from the bracket's drawing). The grasp point is not
    # seen by the camera; it is the camera's measured pose plus the mount, so each degree the mount's direction is off
    # moves it about 1 mm.
    GAME_ERR = playmat.game_errors(samples, _names, spec, BOARD_THICKNESS_MM, mount.T_5c() if MOUNT_FIXED else cal.T_5_cam)
    print("\\nwhat the game will see (robot_config.h as it is, the mat where the game puts it):\\n" + playmat.errors_text(GAME_ERR))
    GAME_ERR_FIT = playmat.game_errors(samples, _names, spec, BOARD_THICKNESS_MM, cal.T_5_cam, cal.offsets_deg, cal.T_0_board)
    print("\\nthe arm model's own error (fitted offsets, the mat where the fit found it):\\n" + playmat.errors_text(GAME_ERR_FIT))
    RESULTS["game_errors"] = {"as_configured": GAME_ERR, "fitted": GAME_ERR_FIT}
    RAW["game_errors"] = GAME_ERR; save_raw()
    playmat.error_map(GAME_ERR, spec, "what the game will see: model -> real grasp point (arrows 5 x)"); plt.show()'''))

sec("6. Repeatability and direction effect (Stage 1)", "Picks a few poses spread over the board. For each repetition "
    "and each arrival direction, every pose is visited: first a point offset by ± APPROACH_US on each joint (the direction "
    "pattern), then the pose; wait, measure. The table gives, at the grasp point: scatter of all visits (rms, 95%, max), "
    "the gap between arrival directions (hysteresis: backlash and dead band), the scatter when always arriving the same "
    "way, rotation scatter, and the error against the calibrated model.",
    "**REQUIRED** for Stage 1. About 8 s per visit: 4 poses x 4 directions x 3 repetitions = about 7 minutes.",
    "a table, one row per pose, and a plot of every visit's grasp point around its mean, colored by direction.")
C.append(code('''# ===================== 6. Repeatability (Stage 1) =====================
S.camera_on(); S.arm_on()
sel = trials.repeat_poses(poses, REPEAT_POSES, APPROACH_US, DIRECTIONS, env=S.envelope)   # every direction reachable
print("repeat poses:", [n for n, _ in sel])
vis = trials.repeatability(S.lk, S.cam, meter, sel, reps=REPEATS, directions=DIRECTIONS, approach_us=APPROACH_US,
                           settle_s=SETTLE_S, frames=FRAMES, sleep=S.sleep, log_path=f"results/{STAMP}_repeat.jsonl",
                           now=(lambda: world.t) if SIM else time.time)
rows, overall = trials.summarize(vis, cal.T_5_cam, cal)
print(trials.table(rows, overall))
DEAD = trials.deadband_fit(vis, cal)
print(trials.deadband_text(DEAD))
RESULTS["repeatability"] = {"rows": rows, "overall": overall, "deadband": DEAD}
cols = {"all+": "C0", "all-": "C1", "alt+": "C2", "alt-": "C3"}
fig, ax = plt.subplots(1, len(rows), figsize=(3.2 * len(rows), 3.2), squeeze=False)
for a, r in zip(ax[0], rows):
    mu = np.array(r["mean_xyz"])
    for v in vis:
        if v.pose != r["pose"]: continue
        p = kinecal.grasp_in_board(v.T_cam_board, cal.T_5_cam) - mu
        a.plot(p[0], p[1], "o", color=cols.get(v.direction, "k"), ms=5, label=v.direction)
    h, l = a.get_legend_handles_labels(); u = dict(zip(l, h)); a.legend(u.values(), u.keys(), fontsize=7)
    a.set_title(r["pose"], fontsize=8); a.set_aspect("equal"); a.grid(alpha=.3); a.set_xlabel("board x, mm")
ax[0][0].set_ylabel("board y, mm"); plt.tight_layout(); plt.show()'''))

sec("7. Save and finish", "Saves this session's numbers to `results/<stamp>_precision.json`, parks the arm in `level_view`, "
    "then either leaves it holding (`FINISH = \"hold\"`) or lets it go limp (`\"limp\"`: you will be asked to hold it), and "
    "releases the port and the camera.", "**REQUIRED** at the end.")
C.append(code('''# ===================== 7. Save and finish (REQUIRED) =====================
with open(f"results/{STAMP}_precision.json", "w") as f:
    json.dump(RESULTS, f, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
print("saved", f"results/{STAMP}_precision.json")
S.go("level_view")
S.close(limp=(FINISH == "limp"))'''))

nb.cells = C
nb.metadata["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
nbf.write(nb, sys.argv[1])
print(len(C), "cells")
