"""Writes notebooks/block_follow.ipynb.  python tools/make_follow_notebook.py notebooks/block_follow.ipynb
Copyright (c) 2026 Tico Hannan. BSD-3-Clause."""
import sys
import nbformat as nbf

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


C.append(md("""# Block following: Robot Demo 4 again, with one joint more at a time and a set distance

Copyright (c) 2026 Tico Hannan. BSD-3-Clause. Design: `docs/design.md` (DD-PREC, FOL-1 to FOL-9). Code: `armprec/follow.py`,
`armprec/colorcal.py`.

The gripper camera watches a colored block. Demo 4 kept it in the middle of the picture with two joints. Here each
stage adds a joint, and from three joints on the arm also keeps its jaw tips a set distance from the block.

| Section | Result | Time |
| --- | --- | --- |
| 0 | settings, imports, robot file, session (camera and arm) | 1 min |
| 1 | control panel | any time |
| 2 | block color for this room, sampled with the gripper camera while you hold the limp arm | ONCE per room and light, 2 min |
| 3 | arm powered again, live thresholded picture with the centroid | 1 min |
| 4 | stage 1: base only (Demo 4, one axis) | |
| 5 | stage 2: base + wrist pitch (Demo 4, two axes) | |
| 6 | stage 3: + shoulder, and the distance to the block | |
| 7 | stage 4: + elbow (all four), distance, posture kept | |
| 8 | motion smoothing: measure the arm's sway with the camera, switch on input shaping | OPTIONAL, 2 min |
| R | recalibrate the camera direction and joint zeros with the AprilTag board | OPTIONAL, 4 min |
| 9 | park, hold or limp, release camera and port | |

**Arduino sketch: `servo_bridge` v0.3**, from `studies/arm-precision/firmware/servo_bridge/servo_bridge.ino` (the same
file is in `rot3u-finalproject/firmware/servo_bridge/`). The notebook reads the version from the board when it connects
and stops with instructions if it is older.

| `servo_bridge` | Where | What |
| --- | --- | --- |
| v0.1 | `rot3u-demo4`, as run for Robot Demo 4 on 2026-11-15 | targets in µs, speed and acceleration limits, limits of one robot built in |
| v0.2 | `rot3u-demo4` | adds input shaping (`SHAPE`) |
| **v0.3** | this repository; used by the arm-precision notebook since 2026-11-22 | the robot's limits come from the notebook (`LIM`), so one sketch serves any arm |

**Settings** are shared with the arm-precision notebook: both read `my_settings.py` next to them (port, camera, camera
mount). Add the lines for the block there too.

**Stopping and going back.** Every following cell runs until its time is up or you press the notebook's **stop** button
(■). Either way the arm stops and holds, and the camera and the serial port stay usable: run any cell again, an earlier
one or a later one, in any order. Each cell opens what it needs if it is closed. `S.reset()` releases every camera and
port this kernel holds if something still seems stuck; no kernel restart is needed.

**Safety.** Every pose the follower asks for is checked against the arm's own parts and the table before it is sent
(the same check as the arm-precision notebook); a pose that is not clear is not sent and the picture says BLOCKED.
The arm closes in on the block slowly (40 mm/s at most), and only once the block is lined up and fully in view. The
check does not know where the block or your hand is: keep fingers clear of the jaws, and hold the block from behind
or leave it on a stand. `PORT = "SIM"` runs everything on the simulator."""))

sec("0.1 Settings", "Everything that differs between arms, cameras, rooms and blocks. Keep your own values in "
    "`my_settings.py` next to this notebook (only the lines you change): updates never overwrite that file.",
    "**REQUIRED**, first.", "which values came from `my_settings.py`.")
C.append(code('''# ===================== 0.1 Settings (REQUIRED) =====================
PORT = "COM3"                     # or "SIM"
ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"   # YOUR arm's file
CAMERA = dict(name="ELP", index=1, width=640, height=480, fmt="YUY2", orientation=(180, False, False))   # YUY2: the format the lens file was made in
CAMERA_FILE = "results/camera_elp_640x480.json"   # lens calibration from the arm-precision notebook, if there is one
F_PX_GUESS = 466.0                # focal length in pixels at CAMERA width when there is no CAMERA_FILE
MOUNT = dict(pos_5=(34.1, -0.8, -52.0), up_5=(1.0, 0.0, 0.0), right_5=(0.0, 1.0, 0.0))   # camera on the gripper, frame 5 (mm)
SAFETY = dict(margin_mm=10.0, floor_mm=5.0)
BOARD_THICKNESS_MM = 0.0          # anything lying on the table under the arm (plexiglass, a board): its thickness
POSES = {}

# ---- the block and the room
OBJECT = "green wooden block #1"
ROOM = "home"                     # a new room or new light: a new name here, then section 2
BLOCK_MM = 25.0                   # side of the block's face that looks at the camera (MEASURE IT: the distance comes from it)
REDO_COLOR = False                # True: sample the color again even if profiles/ has this object and room
COLOR_SAMPLES = 8                 # directions to sample from
COLOR_EVERY_S = 4.0               # seconds between samples (time to point the camera somewhere new)
COLOR_K = (2.5, 2.5, 3.0)         # range = mean +/- k * spread, for hue, saturation, brightness
METHOD = "blob"                   # "blob" (largest connected region, as in class) or "edges"
MIN_AREA = 150                    # smallest blob that counts, pixels

# ---- following
START_POSE = "level_view"         # where the arm goes when powered up (a named pose or 5 joint angles in deg)
STANDOFF_MM = 40.0                # jaw tips to the block's near face, measured along the gripper (25 to 50 is 1 to 2 inches)
AIM = "camera"                    # the block is held in the middle of the picture ("camera"), or on the gripper's axis
                                  # ("gripper": 34 mm lower, near the picture's bottom edge when close), or 0 to 1 between them
TIP_AHEAD_MM = 15.0               # how far the closed jaw tips reach beyond the grasp point between the pads (MEASURE IT)
RUN_S = 60.0                      # each stage stops by itself after this long; None: until the stop button
RECORD = False                    # True: an MP4 of each stage's picture in results/
TUNE = {}                         # follower settings to change, e.g. {"kp_xy": 1.5, "approach_mm_s": 25} (follow.FollowConfig)
SHAPING = {}                      # input shaping per joint from section 8: {0: (2.4, 0.08)} = base, 2.4 Hz, damping 0.08
SWAY_STEP_US = 25.0               # section 8: size of the test step

# ---- section R only: the printed AprilTag board
BOARD = dict(nx=5, ny=6, tag_mm=30.0, gap_mm=8.0, first_id=100)
SCALE_BAR_MM = 100.0
BOARD_CENTER_XY = (300.0, 0.0)
KINECAL_POSES = 40
FINISH = "hold"                   # section 9: "hold" or "limp"

import os
if os.path.exists("my_settings.py"):
    _before = dict(globals())
    exec(open("my_settings.py", encoding="utf-8").read())
    print("from my_settings.py:", ", ".join(k for k in globals() if not k.startswith("_") and k != "In"
                                            and (k not in _before or globals()[k] is not _before[k])) or "nothing")
else:
    print("no my_settings.py: using the values in this cell")'''))

sec("0.2 Imports, robot, session", "Loads the packages and the robot file, the lens calibration and the saved block color "
    "if there are any, and makes the session `S` that owns the camera and the arm. Running it again closes the previous "
    "session's camera and port first.", "**REQUIRED**, after 0.1 (and again after changing 0.1).",
    "the package version, the robot's joints, the lens in use, and whether a color for this block and room is saved.")
C.append(code('''# ===================== 0.2 Imports, robot, session (REQUIRED) =====================
import os, sys, time, json
import numpy as np
import matplotlib.pyplot as plt
sys.path.insert(0, "..")
from rot3u_demo4 import robot, vision, sim, geometry, profiles
from armprec import targets, kinecal, trials, session, follow, colorcal
import armprec
NEEDS = "0.6.1"
if tuple(map(int, armprec.__version__.split("."))) < tuple(map(int, NEEDS.split("."))):
    raise RuntimeError(f"this kernel still has armprec {armprec.__version__} loaded; the notebook needs {NEEDS}. "
                       "The code was updated (git pull) after the kernel started: Kernel > Restart, then run 0.1 and 0.2")
print("armprec", armprec.__version__, "| Arduino sketch needed: servo_bridge 0.3 (checked when the arm connects)")
session.release_all(say=lambda s: None)
SIM = PORT == "SIM"
STAMP = time.strftime("%Y%m%d_%H%M%S")
os.makedirs("results", exist_ok=True)
robot.load_config(ROBOT_CONFIG)
print(robot.describe())
CENTER = None                                     # the lens's center in the picture; None: the middle
f_px = F_PX_GUESS
if os.path.exists(CAMERA_FILE) and not SIM:
    intr = targets.Intrinsics.load(CAMERA_FILE)
    f_px, CENTER = intr.f_px, (float(intr.K[0][2]), float(intr.K[1][2]))
    print(f"lens from {CAMERA_FILE}: f {f_px:.1f} px, center {CENTER[0]:.0f}, {CENTER[1]:.0f}")
else:
    intr = targets.Intrinsics.nominal(CAMERA["width"], CAMERA["height"], F_PX_GUESS)
    print(f"lens: nominal, f {F_PX_GUESS:g} px (no {CAMERA_FILE})")
mount = geometry.CameraMount(**MOUNT, f_px=f_px, ref_width=CAMERA["width"])
OFFSETS = None                                    # joint zero corrections (deg) from section R
CAL_FILE = "results/follow_calibration.json"
if os.path.exists(CAL_FILE) and not SIM:
    _c = json.load(open(CAL_FILE))
    if _c.get("robot") == robot.ROBOT_NAME:
        mount = geometry.CameraMount.from_dict(_c["mount"]); OFFSETS = _c["offsets_deg"]
        print(f"camera direction and joint zeros from section R ({_c['when']}): offsets {np.round(OFFSETS, 1).tolist()} deg")
world = camera_factory = None
if SIM:      # a red 30 mm block in front of a simulated arm with a camera like the ELP's
    BLOCK_MM, OBJECT = 30.0, "red block (simulated)"
    world = sim.SimWorld(pose=[0, 85, -65, -40, 0], target=(0, 0, 0), block_mm=BLOCK_MM, clutter=False,
                         cam_up_mm=MOUNT["pos_5"][0], cam_fwd_mm=robot.D5 + MOUNT["pos_5"][2], fov_deg=69.0)
    world.target = (geometry.frames([0, 85, -65, -40, 0])[5] @ np.array([MOUNT["pos_5"][0], 0, 70.0, 1.0]))[:3]
    mount = geometry.CameraMount(**MOUNT, f_px=world.fpx, ref_width=world.W)
    camera_factory = lambda w: sim.SimCamera(w)
    POSES = dict(POSES, level_view=[0, 85, -65, -40, 0])
S = session.Session(PORT, CAMERA, STAMP, settle_s=1.0, mount=mount, poses=POSES, sim_world=world,
                    sim_camera_factory=camera_factory,
                    safety_cfg=dict(SAFETY, floor_mm=SAFETY["floor_mm"] + BOARD_THICKNESS_MM))
PROFILE = None if (REDO_COLOR or SIM) else profiles.find(OBJECT, ROOM, "profiles")
COLOR = PROFILE.model() if PROFILE else None
print(f"block color for '{OBJECT}' in '{ROOM}':", COLOR if COLOR else "none saved: run section 2")
POSTURE = list(S.poses[START_POSE]) if isinstance(START_POSE, str) else list(START_POSE)   # stage 4 leans back toward this
LOGS = {}


def stage(joints, name, **kw):
    """One following run (sections 4 to 7)."""
    LOGS[name] = follow.run_stage(S, COLOR, mount, joints, name=name, seconds=RUN_S, block_mm=BLOCK_MM,
                                  standoff_mm=STANDOFF_MM, tip_ahead_mm=TIP_AHEAD_MM, aim=AIM, shaping=SHAPING, center=CENTER,
                                  offsets_deg=OFFSETS, posture_deg=POSTURE, method=METHOD, min_area=MIN_AREA, stamp=STAMP,
                                  record=f"results/{STAMP}_follow_{name}.mp4" if RECORD else None, **{**TUNE, **kw})


def sim_move_block(dx=0.0, dy=0.0, dz=0.0, ahead=None):
    """Simulator only: put the block `ahead` mm in front of the jaw tips, or shift it (mm, base frame)."""
    if not SIM:
        return
    if ahead is not None:
        q = [robot.us_to_deg(j, world.y[j]) for j in range(5)]
        world.target = (geometry.frames(q)[5] @ np.array([0.0, 0.0, TIP_AHEAD_MM + ahead, 1.0]))[:3]
    world.target = np.asarray(world.target, float) + np.array([dx, dy, dz])'''))

sec("1. Control panel", "Buttons for the camera, the arm, named poses and going limp. The same as typing `S.camera_on()`, "
    "`S.arm_on()`, `S.go(\"level_view\")`, `S.limp()`, `S.status()`, `S.reset()` in a cell.", "**OPTIONAL**, any time.")
C.append(code('''# ===================== 1. Control panel (OPTIONAL) =====================
S.panel()'''))

sec("2. Block color for this room", "Works out the block's color range from the gripper camera itself. The arm goes limp "
    "(you hold it), and you point the camera at the block from several directions so that light and shadow in this room "
    "are all in the samples. Nothing is typed while you hold the arm: a countdown runs on the picture, and when it reaches "
    "zero the white box in the middle is sampled. The box turns green when a sample is taken and red when it is not (the "
    "box must be filled by the block). The line at the top says which view to give next. After the first sample the "
    "right half shows what the range so far picks out.",
    "**REQUIRED** once per room and light (skipped when `profiles/` already has this `OBJECT` and `ROOM`; `REDO_COLOR = True` "
    "samples again). Support the arm, type `yes`, then move the camera by hand. The stop button ends early and keeps the "
    "samples taken.",
    "`sample 1 ... sample 8` lines, then a strip of the sampled pictures with the final range's mask under each: the block "
    "should be white in every one. The profile is saved to `profiles/`.",
    "a block that stays partly black in the strip: sample again with that view included, or raise `COLOR_K`. Background "
    "turning white: lower `COLOR_K`, or choose a block whose color the room does not share.")
C.append(code('''# ===================== 2. Block color (REQUIRED once per room and light) =====================
if COLOR is not None and not REDO_COLOR:
    print(f"using the saved color: {COLOR}\\n(REDO_COLOR = True in 0.1, then 0.2 and this cell, samples it again)")
else:
    S.camera_on()
    S.limp()                                      # asks you to hold the arm
    print(f"Point the camera at the block so it fills the white box. {COLOR_SAMPLES} samples, one every {COLOR_EVERY_S:g} s, "
          "each from a different direction or light. Stop button: end early.")
    _model, _samples, _shots = colorcal.collect(S.cam, OBJECT, n=COLOR_SAMPLES, every_s=COLOR_EVERY_S, k=COLOR_K)
    if _model is None:
        print("no samples taken: the color is unchanged")
    else:
        COLOR = _model
        vision.show_inline(colorcal.coverage(COLOR, _shots), 960)
        PROFILE, _path = colorcal.save_profile(COLOR, OBJECT, ROOM, CAMERA, BLOCK_MM)
        print(f"{COLOR}\\nsaved: {_path}")
    print("The arm is limp. Section 3 powers it up again.")'''))

sec("3. Power up and look", "Powers the arm up into `START_POSE` (asks you to hold it near there first), then shows the "
    "camera picture and the thresholded picture side by side with the centroid marked, for 8 seconds. Nothing follows yet.",
    "**REQUIRED** after section 2 or whenever the arm is limp; also a quick check that the block is found. Hold or place "
    "the block 10 to 25 cm in front of the gripper.",
    "the block white in the right picture with a star on its center, and a line with its distance from the lens. At the end: "
    "how much of the time it was found.",
    "found less than 90 % of the time: section 2 again in this light. The distance far from a ruler's: check `BLOCK_MM`.")
C.append(code('''# ===================== 3. Power up and look (REQUIRED when the arm is limp) =====================
S.camera_on()
S.go(START_POSE)                                  # joints that are off start here: asks you to hold the arm
sim_move_block(ahead=150.0)
_seen, _z = follow.watch(follow.make_rig(S, COLOR, METHOD, MIN_AREA), mount, BLOCK_MM, seconds=8.0, center=CENTER)
print(f"block found in {100 * _seen:.0f} % of the frames" + (f", about {_z:.0f} mm from the lens" if _z else ""))'''))

sec("4. Stage 1: base only", "The base turns to keep the block left-right in the middle of the picture (Demo 4's one-axis "
    "part). Move the block sideways, hold it still, repeat.", "**OPTIONAL**. Stop button or `RUN_S` ends it; the arm holds.",
    "the state line: FOLLOW while moving, HOLD (cross turns green) when on target, LOST when the block is out of the color "
    "range. Then a summary and a plot.")
C.append(code('''# ===================== 4. Stage 1: base =====================
sim_move_block(dy=40.0)
stage((0,), "1_base")'''))

sec("5. Stage 2: base + wrist pitch", "The assignment as it was: two joints keep the block in the middle of the picture.",
    "**OPTIONAL**.", "as stage 1, now also up and down.")
C.append(code('''# ===================== 5. Stage 2: base + wrist pitch =====================
sim_move_block(dy=-30.0, dz=25.0)
stage((0, 3), "2_base_wrist")'''))

sec("6. Stage 3: + shoulder, and the distance", "Three joints, three goals: the block left-right and up-down in the middle of the "
    "picture, and the jaw tips `STANDOFF_MM` short of the block, measured along the gripper. The camera sits 34 mm above "
    "the jaws, so the block ends that much above the line of the jaws (`AIM = \"gripper\"` puts it on that line instead, "
    "at the cost of the block sitting at the picture's bottom edge). "
    "The distance comes from the block's size in the picture and `BLOCK_MM`.",
    "**OPTIONAL**. Start with the block 10 to 20 cm in front of the jaws. Move it slowly toward and away from the gripper.",
    "the text line shows `tips to block NN mm (want 40)`. The arm backs away when you bring the block closer and follows "
    "when you pull it away, at 40 mm/s at most. The summary gives the distance while held.",
    "AT_LIMIT or BLOCKED: with only the shoulder and wrist in the up-down plane the arm cannot reach every place (about "
    "three quarters of the places around the start pose); bring the block to where it can, or go on to stage 4. "
    "`stage((0, 2, 3), \"3_elbow\")` in a new cell tries the elbow in place of the shoulder (it reaches fewer places). The distance wrong by a constant: `BLOCK_MM` or `TIP_AHEAD_MM`. With `AIM = \"gripper\"`, block cut off "
    "at the bottom of the picture: a larger `STANDOFF_MM`, or `AIM = 0.5`.")
C.append(code('''# ===================== 6. Stage 3: base + shoulder + wrist pitch, set distance =====================
sim_move_block(ahead=70.0)
stage((0, 1, 3), "3_base_shoulder_wrist")'''))

sec("7. Stage 4: + elbow", "All four joints for the same three goals. The spare freedom keeps the arm near `START_POSE`'s posture, "
    "so it does not drift into a folded or stretched pose.", "**OPTIONAL**.",
    "as stage 3, with a larger region the arm can follow in, and the approach along the gripper's axis.")
C.append(code('''# ===================== 7. Stage 4: base + shoulder + elbow + wrist pitch, set distance =====================
sim_move_block(ahead=120.0, dy=20.0)
stage((0, 1, 2, 3), "4_all")'''))

sec("8. Motion smoothing", "Two things make the motion smooth. The sketch limits each joint's speed and acceleration "
    "(`track_v`, `track_a` in `TUNE`), always on. And the arm's frame is springy: after a move it sways. This cell measures "
    "that sway: each joint in turn makes one quick small step while the camera watches the block swing in the picture, and a "
    "damped sine is fitted (frequency and damping). Where the sway is clear, the sketch's input shaping is switched on for "
    "that joint (each move is sent as two half moves half a sway period apart, so the second cancels the swing the first "
    "started), and the step is repeated to show the difference.",
    "**OPTIONAL**, with the arm powered and the block in view, **standing on a table or stand, not in your hand**, and "
    "**20 to 30 cm from the lens** (nearer, the step throws it out of the picture; a hand-held block's own motion is "
    "taken for sway). Then run any stage again: it uses `SHAPING`.",
    "one line per joint with the swing in pixels, its frequency and damping; then with shaping on; then the `SHAPING = ...` "
    "line to put in `my_settings.py`.",
    "\"the block left the picture\": block farther away, or a smaller `SWAY_STEP_US`. A joint with no clear sway is left "
    "unshaped; that is fine. Only swings between 1.2 and 12 Hz with a good fit are used. `SHAPING = {}` switches it all off.")
C.append(code('''# ===================== 8. Motion smoothing (OPTIONAL) =====================
sim_move_block(ahead=150.0)
_rig = follow.make_rig(S, COLOR, METHOD, MIN_AREA)
follow.set_shaping(_rig.link, {}, say=lambda s: None)
SWAY = {}
for _j in (0, 1, 2, 3):
    try:
        SWAY[_j] = follow.measure_sway(_rig, _j, step_us=SWAY_STEP_US)
    except RuntimeError as _e:
        SWAY[_j] = {}; print(f"{robot.JOINT_NAMES[_j]}: not measured ({_e})")
SHAPING = {j: (round(r["fit"]["f_hz"], 2), round(r["fit"]["zeta"], 2)) for j, r in SWAY.items() if follow.worth_shaping(r)}
follow.set_shaping(_rig.link, SHAPING)
for _j in SHAPING:
    try:
        _r = follow.measure_sway(_rig, _j, step_us=SWAY_STEP_US, say=lambda s: None)
        print(f"  {robot.JOINT_NAMES[_j]}: swing {SWAY[_j]['pp_px']:.1f} px without shaping, {_r.get('pp_px', float('nan')):.1f} px with it")
    except RuntimeError as _e:
        print(f"  {robot.JOINT_NAMES[_j]}: not measured again ({_e})")
print("for my_settings.py:  SHAPING =", SHAPING)
_fig, _ax = plt.subplots(1, 4, figsize=(12, 2.4))
for _j, _a in zip(SWAY, _ax):
    if "y" in SWAY[_j] and "t_fit" in SWAY[_j]:
        _a.plot(SWAY[_j]["t_fit"], SWAY[_j]["y"])
    _a.set_title(robot.JOINT_NAMES[_j], fontsize=9); _a.set_xlabel("s")
_ax[0].set_ylabel("block swing, px"); plt.tight_layout(); plt.show()'''))

sec("R. Recalibrate with the AprilTag board", "With the printed AprilTag board flat in front of the robot, the arm visits "
    "about 40 poses over it and fits which way the camera points and the shoulder, elbow and wrist zero corrections (the "
    "camera's position on the gripper stays as measured in `MOUNT`). The follower then uses them. Following works without "
    "this: the camera closes the loop, so model errors only change how quickly the error shrinks. It helps most with the "
    "distance and with where the gripper axis sits in the picture.",
    "**OPTIONAL**: after the camera was touched or the arm re-calibrated, when the board is at hand. Take the block away. "
    "About 4 minutes; the arm moves on its own.",
    "\"board found\", one line per pose, the fit, and the corrections saved to `results/follow_calibration.json` (loaded by "
    "0.2 from then on).",
    "board not found: is it near `BOARD_CENTER_XY`, flat and lit? A residual over 10 mm: do not use it (delete the file).")
C.append(code('''# ===================== R. Recalibrate with the AprilTag board (OPTIONAL) =====================
if SIM:
    print("not on the simulator")
else:
    spec = targets.BoardSpec(**BOARD).scaled(SCALE_BAR_MM)
    meter = targets.PoseMeter(spec, intr, min_tags=3)
    S.camera_on(); S.arm_on(); S.lk.cmd("SHAPE * 0")
    _poses, _found, _res, _frame = trials.find_board(S, meter, BOARD_CENTER_XY, mount, n_poses=KINECAL_POSES)
    if _found is None:
        raise RuntimeError("board not found from any search pose")
    print(f"board found at x {_found[0]:.0f}, y {_found[1]:.0f} mm; {len(_poses)} poses")
    _samples, _ = trials.collect_kinecal(S.lk, S.cam, meter, _poses, frames=8, sleep=S.sleep)
    _cal = kinecal.fit(_samples, spec.center_mm(), mount0=mount, fit_offsets=True, board_on_table=True,
                       board_z_mm=BOARD_THICKNESS_MM, fix_mount_pos=True)
    print(_cal.report())
    if _cal.rms_mm > 10.0:
        print("residual over 10 mm: NOT used")
    else:
        mount = _cal.mount(f_px, CAMERA["width"]); OFFSETS = [float(v) for v in _cal.offsets_deg]
        json.dump({"robot": robot.ROBOT_NAME, "when": time.strftime("%Y-%m-%d %H:%M"), "rms_mm": _cal.rms_mm,
                   "mount": mount.to_dict(), "offsets_deg": OFFSETS}, open(CAL_FILE, "w"), indent=1, default=float)
        print(f"in use and saved to {CAL_FILE}")
    S.go(START_POSE)'''))

sec("9. Finish", "Parks the arm in `START_POSE`, then leaves it holding (`FINISH = \"hold\"`) or lets it go limp "
    "(`\"limp\"`: asks you to hold it), and releases the port and the camera.", "**REQUIRED** at the end.")
C.append(code('''# ===================== 9. Finish (REQUIRED) =====================
for _name, (_log, _cfg) in LOGS.items():
    print(_name + ":", follow.summary(_log, _cfg).replace("\\n", "; "))
S.go(START_POSE)
S.close(limp=(FINISH == "limp"))'''))

nb.cells = C
nb.metadata["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
nbf.write(nb, sys.argv[1])
print(len(C), "cells")
