"""Writes notebooks/ball_follow.ipynb.  python tools/make_ball_follow_notebook.py notebooks/ball_follow.ipynb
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


C.append(md("""# Ball following: a small red ball, either camera bracket, gains and start / pause / stop from a panel

Copyright (c) 2026 Tico Hannan. BSD-3-Clause. Design: `docs/design.md` (DD-PREC, FOL-1 to FOL-12). Code: `armprec/follow.py`,
`armprec/followpanel.py`, `armprec/colorcal.py`. The block version of this notebook is `block_follow.ipynb`.

The gripper camera watches a red ball 25 mm across. One or more joints keep it at its place in the picture, and from
three joints on the arm also keeps its jaw tips a set distance from the ball's surface.

**Why a ball.** The distance comes from the object's size in the picture. A block looks bigger when it is turned
corner-on, which reads as "closer". A ball looks the same from every side. Its size is taken from the blob's bounding
box (its diameter), which shading and a highlight on the ball do not change the way they change the blob's area.

**Two camera brackets, one switch: `CAMERA_TILT_DEG` in 0.1.**

| `CAMERA_TILT_DEG` | Bracket (`sw-parts`) | Lens in frame 5 (mm) | Lens axis |
| --- | --- | --- | --- |
| `0` | `elp_camera_bracket` rev 1.4 | (34.1, -0.8, -52.0), measured on the arm 2026-11-28 | along the gripper axis |
| `20` (also `15`, `25`) | `elp_camera_bracket_20` | (29.2, -0.8, -45.2), from the part's drawing, **not yet measured on the arm** | 20° down from the gripper axis, toward the jaw tips |

With the straight bracket the gripper's axis runs along the bottom of the picture, so the ball is held in the middle of
the picture instead, 34 mm above the line of the jaws. With the 20° bracket the lens axis crosses the gripper axis
about 20 mm beyond the jaw tips, so the ball can be held **on the gripper's axis** and still be near the middle of the
picture. `AIM = "auto"` picks accordingly. The follower's arm model takes the bracket into account through the camera
mount (position and direction of the lens in frame 5): every cycle it works out, from the DH model and that mount, how
each joint would move the ball in the camera's view, and solves for the joint motion (`armprec/follow.py`, top).

| Section | Result | Time |
| --- | --- | --- |
| 0 | settings, imports, robot file, session (camera and arm) | 1 min |
| 1 | arm and camera panel | any time |
| 2 | ball color for this room, sampled with the gripper camera while you hold the limp arm | ONCE per room and light, 2 min |
| 3 | arm powered again, live thresholded picture with the centroid | 1 min |
| 4 | **follow panel**: Start, Pause, Resume, Stop; joints; gains and stand-off on sliders, live | the demo |
| 5 | a timed run from code with fixed gains (for repeatable logs) | OPTIONAL |
| 6 | motion smoothing: measure the arm's sway with the camera, switch on input shaping | OPTIONAL, 2 min |
| R | recalibrate the camera direction and joint zeros with the AprilTag board | OPTIONAL, 4 min |
| R2 | check or recalibrate the camera direction with the checkers play mat where the game puts it (no board swap) | OPTIONAL, 4 min |
| 9 | park, hold or limp, release camera and port | |

**Arduino sketch: `servo_bridge` v0.3**, from `studies/arm-precision/firmware/servo_bridge/servo_bridge.ino`. The notebook
reads the version from the board when it connects and stops with instructions if it is older.

**Settings** are shared with the other notebooks here through `my_settings.py` (port, camera). `MOUNT` in that file is
the straight bracket's measured mount and is used when `CAMERA_TILT_DEG = 0`.

**Stopping and going back.** The follow panel runs in the background: its buttons work at once, and the notebook stays
free. Any other cell that moves the arm stops the panel's run first. The arm always ends holding, and the camera and
serial port stay usable: run any cell again in any order. `S.reset()` releases every camera and port this kernel holds.

**Safety.** Every pose the follower asks for is checked against the arm's own parts and the table before it is sent;
a pose that is not clear is not sent and the picture says BLOCKED. The arm closes in slowly (40 mm/s at most, on a
slider), and only once the ball is lined up and fully in view. The check does not know where the ball or your hand
is: hold the ball from behind or on a stick, fingers clear of the jaws. `PORT = "SIM"` runs everything on the
simulator."""))

sec("0.1 Settings", "Everything that differs between arms, cameras, rooms and objects. Keep your own values in "
    "`my_settings.py` next to this notebook (only the lines you change): updates never overwrite that file.",
    "**REQUIRED**, first.", "which values came from `my_settings.py`.")
C.append(code('''# ===================== 0.1 Settings (REQUIRED) =====================
PORT = "COM3"                     # or "SIM"
ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"   # YOUR arm's file
CAMERA = dict(name="ELP", index=1, width=640, height=480, fmt="YUY2", orientation=(180, False, False))   # YUY2: the format the lens file was made in
CAMERA_FILE = "results/camera_elp_640x480.json"   # lens calibration from the arm-precision notebook, if there is one
F_PX_GUESS = 466.0                # focal length in pixels at CAMERA width when there is no CAMERA_FILE
CAMERA_TILT_DEG = 20              # WHICH BRACKET IS ON THE ARM: 20 = elp_camera_bracket_20 (15 and 25 also printed),
                                  # 0 = the previous one, elp_camera_bracket rev 1.4 (lens along the gripper axis)
MOUNT = None                      # tilt 0 only: a measured mount (my_settings.py has it); None: from the drawing
MOUNT_TILTED = None               # tilt 15/20/25: a measured mount, dict(pos_5=..., up_5=..., right_5=...); None: from the drawing
SAFETY = dict(margin_mm=10.0, floor_mm=5.0)
BOARD_THICKNESS_MM = 0.0          # anything lying on the table under the arm (plexiglass, a board): its thickness
POSES = {}

# ---- the ball and the room
OBJECT = "red ball 25 mm"
SHAPE = "ball"                    # "ball" or "block"
ROOM = "home"                     # a new room or new light: a new name here, then section 2
BLOCK_MM = 25.0                   # the ball's diameter (a block: the side of its face). The distance comes from it
REDO_COLOR = False                # True: sample the color again even if profiles/ has this object and room
COLOR_SAMPLES = 8                 # directions to sample from
COLOR_BOX = 0.09                  # sampling box, as a fraction of the picture's height (the ball must fill it)
COLOR_EVERY_S = 4.0               # seconds between samples (time to point the camera somewhere new)
COLOR_K = (2.5, 2.5, 3.0)         # range = mean +/- k * spread, for hue, saturation, brightness
METHOD = "blob"                   # "blob" (largest connected region, as in class) or "edges"
MIN_AREA = 150                    # smallest blob that counts, pixels

# ---- following
START_POSE = "level_view"         # where the arm goes when powered up (a named pose or 5 joint angles in deg)
STANDOFF_MM = 40.0                # jaw tips to the ball's near surface, measured along the gripper (25 to 50 is 1 to 2 inches)
AIM = "auto"                      # "gripper": ball on the gripper's axis; "camera": in the middle of the picture; 0 to 1:
                                  # between; "auto": the gripper's axis if that is near the middle of the picture (tilted
                                  # bracket), else the camera's (straight bracket)
JOINTS = (0, 1, 2, 3)             # joints the panel starts with: (0,) (0, 3) (0, 1, 3) (0, 1, 2, 3); the panel can change it
GAINS = dict(ki_aim=3.0, kp_aim=0.0, kd_aim=0.0,     # sideways and up-down: integral (1/s), proportional, derivative (s)
             ki_dist=1.0, kp_dist=0.0, kd_dist=0.0)  # distance. The panel's sliders start here; its Print button gives this line
TIP_AHEAD_MM = 15.0               # how far the closed jaw tips reach beyond the grasp point between the pads (MEASURE IT)
RUN_S = 60.0                      # section 5: the timed run stops by itself after this long
RECORD = False                    # True: an MP4 of each stage's picture in results/
TUNE = {}                         # other follower settings to change, e.g. {"approach_mm_s": 25} (follow.FollowConfig)
SHAPING = {}                      # input shaping per joint from section 8: {0: (2.4, 0.08)} = base, 2.4 Hz, damping 0.08
SWAY_STEP_US = 25.0               # section 8: size of the test step

# ---- section R only: the printed AprilTag board
BOARD = dict(nx=5, ny=6, tag_mm=30.0, gap_mm=8.0, first_id=100)
SCALE_BAR_MM = 100.0
BOARD_CENTER_XY = (300.0, 0.0)
KINECAL_POSES = 40
SCAN_GRIP = "open"                # gripper while the camera measures tags: "open" (closed, the jaw tips cover the picture's bottom),
                                  # "hold" (as before 0.8.2), or a pulse in us

# ---- section R2 only: the checkers play mat (tools/apriltag-checkerboard v2.0.0), taped where the game puts it
PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.0.0/checkers_board_v2.json"
PLAYMAT_SCALE_BAR_MM = 100.0      # the mat's 100 mm bar (in front of the board) as measured on the print
PLAYMAT_NEAR_EDGE_MM = None       # where the mat lies: the checkers board's near edge from the waist axis, by ruler
                                  # (None: 126 mm, where the checkers game puts it; the game needs the same number)
PLAYMAT_TAGS = ("big", "small")   # which tags count: corner tags (ids 0-3), small ones (200-255), or both
MAT_FACE_MM = 9.35                # height of the mat's printed face above the table (plexiglass + paper)
MAT_FIT = "camera"                # "check": measure and report, change nothing; "camera": fit the camera direction,
                                  # joint zeros kept as they are (from section R, or none); "camera+zeros": also the base,
                                  # shoulder, elbow and wrist zeros, against the mat as it lies (redo after the mat moves)
FINISH = "hold"                   # section 9: "hold" or "limp"

import os
if os.path.exists("my_settings.py"):
    _before = dict(globals())
    exec(open("my_settings.py", encoding="utf-8").read())
    print("from my_settings.py:", ", ".join(k for k in globals() if not k.startswith("_") and k != "In"
                                            and (k not in _before or globals()[k] is not _before[k])) or "nothing")
else:
    print("no my_settings.py: using the values in this cell")'''))

sec("0.2 Imports, robot, session", "Loads the packages and the robot file, the lens calibration and the saved ball color "
    "if there are any, and makes the session `S` that owns the camera and the arm. Running it again closes the previous "
    "session's camera and port first.", "**REQUIRED**, after 0.1 (and again after changing 0.1).",
    "the package version, the robot's joints, the lens in use, and whether a color for this ball and room is saved.")
C.append(code('''# ===================== 0.2 Imports, robot, session (REQUIRED) =====================
import os, sys, time, json
import numpy as np
import matplotlib.pyplot as plt
sys.path.insert(0, "..")
from rot3u_demo4 import robot, vision, sim, geometry, profiles
from armprec import targets, kinecal, trials, session, follow, followpanel, colorcal, playmat
import armprec
NEEDS = "0.8.4"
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
trials.SCAN_GRIP_US = (robot.GRIP_OPEN_US if SCAN_GRIP == "open" else None if SCAN_GRIP == "hold" else float(SCAN_GRIP))
CENTER = None                                     # the lens's center in the picture; None: the middle
f_px = F_PX_GUESS
if os.path.exists(CAMERA_FILE) and not SIM:
    intr = targets.Intrinsics.load(CAMERA_FILE)
    f_px, CENTER = intr.f_px, (float(intr.K[0][2]), float(intr.K[1][2]))
    print(f"lens from {CAMERA_FILE}: f {f_px:.1f} px, center {CENTER[0]:.0f}, {CENTER[1]:.0f}")
else:
    intr = targets.Intrinsics.nominal(CAMERA["width"], CAMERA["height"], F_PX_GUESS)
    print(f"lens: nominal, f {F_PX_GUESS:g} px (no {CAMERA_FILE})")
_m = MOUNT if CAMERA_TILT_DEG == 0 else MOUNT_TILTED
mount = (geometry.CameraMount(**_m, f_px=f_px, ref_width=CAMERA["width"]) if _m else
         follow.elp_bracket_mount(CAMERA_TILT_DEG, f_px=f_px, ref_width=CAMERA["width"]))
_ax = mount.R_5c()[:, 2]
print(f"camera bracket: tilt {CAMERA_TILT_DEG} deg ({'measured mount' if _m else 'mount from the drawing'}): lens at "
      f"({mount.pos_5[0]:.1f}, {mount.pos_5[1]:.1f}, {mount.pos_5[2]:.1f}) mm in frame 5, looking "
      f"{np.degrees(np.arctan2(-_ax[0], _ax[2])):.1f} deg down from the gripper axis")
OFFSETS = None                                    # joint zero corrections (deg) from section R
CAL_FILE = f"results/follow_calibration_tilt{CAMERA_TILT_DEG}.json"
if os.path.exists(CAL_FILE) and not SIM:
    _c = json.load(open(CAL_FILE))
    if _c.get("robot") == robot.ROBOT_NAME:
        mount = geometry.CameraMount.from_dict(_c["mount"]); OFFSETS = _c["offsets_deg"]
        print(f"camera direction and joint zeros from section {_c.get('section', 'R')} ({_c['when']}): "
              f"offsets {np.round(OFFSETS, 1).tolist() if OFFSETS else 'none'} deg")
world = camera_factory = None
if SIM:      # a red ball in front of a simulated arm with a camera like the ELP's on the chosen bracket
    OBJECT = "red ball (simulated)"
    world = sim.SimWorld(pose=[0, 85, -65, -40, 0], target=(0, 0, 0), block_mm=BLOCK_MM, clutter=False, shape=SHAPE,
                         cam_up_mm=mount.pos_5[0], cam_fwd_mm=robot.D5 + mount.pos_5[2], cam_tilt_deg=CAMERA_TILT_DEG,
                         fov_deg=69.0)
    mount = follow.elp_bracket_mount(CAMERA_TILT_DEG, f_px=world.fpx, ref_width=world.W, y5=0.0)
    world.target = (geometry.frames([0, 85, -65, -40, 0])[5] @ mount.T_5c() @ np.array([0, 0, 75.0, 1.0]))[:3]
    camera_factory = lambda w: sim.SimCamera(w)
    POSES = dict(POSES, level_view=[0, 85, -65, -40, 0])
S = session.Session(PORT, CAMERA, STAMP, settle_s=1.0, mount=mount, poses=POSES, sim_world=world,
                    sim_camera_factory=camera_factory,
                    safety_cfg=dict(SAFETY, floor_mm=SAFETY["floor_mm"] + BOARD_THICKNESS_MM))
PROFILE = None if (REDO_COLOR or SIM) else profiles.find(OBJECT, ROOM, "profiles")
COLOR = PROFILE.model() if PROFILE else None
print(f"color for '{OBJECT}' in '{ROOM}':", COLOR if COLOR else "none saved: run section 2")
PANEL = None
POSTURE = list(S.poses[START_POSE]) if isinstance(START_POSE, str) else list(START_POSE)   # stage 4 leans back toward this
LOGS = {}


def follower_settings():
    """What the panel and the timed run are given."""
    return dict(block_mm=BLOCK_MM, shape=SHAPE, standoff_mm=STANDOFF_MM, tip_ahead_mm=TIP_AHEAD_MM, aim=AIM,
                shaping=SHAPING, center=CENTER, offsets_deg=OFFSETS, posture_deg=POSTURE, method=METHOD,
                min_area=MIN_AREA, stamp=STAMP, **{**TUNE, **GAINS})


def sim_move_block(dx=0.0, dy=0.0, dz=0.0, ahead=None):
    """Simulator only: put the ball `ahead` mm in front of the jaw tips, or shift it (mm, base frame)."""
    if not SIM:
        return
    if ahead is not None:
        q = [robot.us_to_deg(j, world.y[j]) for j in range(5)]
        world.target = (geometry.frames(q)[5] @ np.array([0.0, 0.0, TIP_AHEAD_MM + ahead, 1.0]))[:3]
    world.target = np.asarray(world.target, float) + np.array([dx, dy, dz])'''))

sec("1. Arm and camera panel", "Buttons for the camera, the arm, named poses and going limp. The same as typing `S.camera_on()`, "
    "`S.arm_on()`, `S.go(\"level_view\")`, `S.limp()`, `S.status()`, `S.reset()` in a cell.", "**OPTIONAL**, any time.")
C.append(code('''# ===================== 1. Arm and camera panel (OPTIONAL) =====================
S.panel()'''))

sec("2. Ball color for this room", "Works out the ball's color range from the gripper camera itself. The arm goes limp "
    "(you hold it), and you point the camera at the ball from several directions so that light and shadow in this room "
    "are all in the samples. Nothing is typed while you hold the arm: a countdown runs on the picture, and when it reaches "
    "zero the white box in the middle is sampled. The box turns green when a sample is taken and red when it is not (the "
    "box must be filled by the ball: about 5 to 12 cm from the lens for a 25 mm ball). The white highlight on a shiny "
    "ball is left out of the sample by itself. After the first sample the right half shows what the range so far picks out.",
    "**REQUIRED** once per room and light (skipped when `profiles/` already has this `OBJECT` and `ROOM`; `REDO_COLOR = True` "
    "samples again). Support the arm, type `yes`, then move the camera by hand. The notebook's stop button (■) ends early "
    "and keeps the samples taken.",
    "`sample 1 ... sample 8` lines, then a strip of the sampled pictures with the final range's mask under each: the ball "
    "should be white in every one, edge to edge. The profile is saved to `profiles/`.",
    "the ball's shaded edge staying black in the strip: sample again with the ball's darker side in the box, or raise "
    "`COLOR_K`. Background turning white (skin and wood are close to red): lower `COLOR_K`, or sample against the "
    "background the demo will have.")
C.append(code('''# ===================== 2. Ball color (REQUIRED once per room and light) =====================
follow.stop_all()
if COLOR is not None and not REDO_COLOR:
    print(f"using the saved color: {COLOR}\\n(REDO_COLOR = True in 0.1, then 0.2 and this cell, samples it again)")
else:
    S.camera_on()
    S.limp()                                      # asks you to hold the arm
    print(f"Point the camera at the ball so it fills the white box. {COLOR_SAMPLES} samples, one every {COLOR_EVERY_S:g} s, "
          "each from a different direction or light. Stop button: end early.")
    _model, _samples, _shots = colorcal.collect(S.cam, OBJECT, n=COLOR_SAMPLES, every_s=COLOR_EVERY_S, frac=COLOR_BOX, k=COLOR_K)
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
    "**REQUIRED** after section 2 or whenever the arm is limp; also a quick check that the ball is found. Hold or place "
    "the ball 10 to 25 cm in front of the gripper (with the 20° bracket: a little below the gripper's line).",
    "the ball white in the right picture with a star on its center, and a line with its distance from the lens. At the end: "
    "how much of the time it was found.",
    "found less than 90 % of the time: section 2 again in this light. The distance far from a ruler's: check `BLOCK_MM`.")
C.append(code('''# ===================== 3. Power up and look (REQUIRED when the arm is limp) =====================
follow.stop_all()
S.camera_on()
S.go(START_POSE)                                  # joints that are off start here: asks you to hold the arm
sim_move_block(ahead=150.0)
_seen, _z = follow.watch(follow.make_rig(S, COLOR, METHOD, MIN_AREA), mount, BLOCK_MM, seconds=8.0, center=CENTER)
print(f"ball found in {100 * _seen:.0f} % of the frames" + (f", about {_z:.0f} mm from the lens" if _z else ""))'''))

sec("4. Follow panel", "Shows the controls and the live picture. **Start** begins following with the joints chosen in "
    "the list; **Pause** stops the arm where it is (it holds, the picture keeps running) and **Resume** carries on; "
    "**Stop** ends the run, prints its summary and saves its log; **Start** again is a new run. The sliders act on the "
    "running follower at once. **Print** writes the current values as a `GAINS = ...` line for `my_settings.py`; "
    "**Defaults** puts the sliders back where this cell started them.",
    "**The demo.** Run the cell once; then everything is on the buttons. Running the cell again stops the current run and "
    "makes a fresh panel (from `GAINS`, `JOINTS`, `STANDOFF_MM` in 0.1).",
    "the state in bold under the sliders: FOLLOW while moving, HOLD (cross turns green) on target, LOST when the ball is "
    "out of the color range, PAUSED, AT_LIMIT, BLOCKED, STOPPED. With three or four joints also `tips to ball NN mm`.",
    "\"not started: channel ... is not started\": the arm is limp, run section 3. AT_LIMIT often with `base + shoulder "
    "+ wrist`: that set cannot reach every place; use all four.",
    extra="""**The gains.** The error `e` is where the ball is minus where it should be, in mm at the ball: sideways and up-down
(\"aim\") and along the view (\"dist\"). Each cycle the joint command is

    command = integral part + J⁺ (kp · e + kd · de/dt),     integral part grows by J⁺ (ki · e) · dt

where J⁺ turns a wanted motion of the ball in the picture into joint motion.

| Gain | What it does | Too high |
| --- | --- | --- |
| `ki` (1/s) | the share of the error removed per second; alone it ends with no error on a still ball. The workhorse | slow swinging back and forth around the ball |
| `kp` | jumps by this share of the error at once: quicker start | overshoot, buzzing on a still ball |
| `kd` (s) | resists fast change of the error: calms overshoot | jitter (it amplifies camera noise) |

Start from ki 3 / 1 with kp and kd at 0 (how 0.6 ran). To make it quicker: raise `aim ki` toward 4 to 5, or add `aim kp`
0.1 to 0.3. If it overshoots: lower them, or add a little `aim kd` (0.02 to 0.05). Robot Demo 4 ran kp 0.35, ki 3, kd 0
on two joints. `max closing` caps how fast the jaws approach the ball. From code: `PANEL.set(ki_aim=2.0)`,
`PANEL.pause()`, `PANEL.resume()`, `PANEL.stop()`, `PANEL.start((0, 3))`, `PANEL.plot()` (the last finished run).""")
C.append(code('''# ===================== 4. Follow panel (the demo) =====================
follow.stop_all()
sim_move_block(ahead=90.0, dy=25.0)
PANEL = followpanel.FollowPanel(S, COLOR, mount, joints=JOINTS, **follower_settings()).show()'''))

sec("5. A timed run from code", "One following run of `RUN_S` seconds with the joints in `JOINTS` and the gains the panel "
    "shows now (or `GAINS` if the panel was not opened), then the summary, the log file and a plot of the error, the "
    "distance and the joint commands. For comparing settings on equal terms.",
    "**OPTIONAL**. It stops the panel's run first. The notebook's stop button (■) ends it early; the arm holds.",
    "the live picture, then the summary and the plot.")
C.append(code('''# ===================== 5. A timed run from code (OPTIONAL) =====================
_now = {**follower_settings(), **({n: getattr(PANEL.cfg, n) for n in follow.GAINS + ("standoff_mm", "approach_mm_s", "aim")}
                                  if PANEL is not None else {})}
sim_move_block(ahead=90.0, dy=-20.0)
LOGS["timed"] = follow.run_stage(S, COLOR, mount, PANEL.cfg.joints if PANEL is not None else JOINTS, name="timed",
                                 seconds=RUN_S, record=f"results/{STAMP}_follow_timed.mp4" if RECORD else None, **_now)'''))

sec("6. Motion smoothing", "Two things make the motion smooth. The sketch limits each joint's speed and acceleration "
    "(`track_v`, `track_a` in `TUNE`), always on. And the arm's frame is springy: after a move it sways. This cell measures "
    "that sway: each joint in turn makes one quick small step while the camera watches the ball swing in the picture, and a "
    "damped sine is fitted (frequency and damping). Where the sway is clear, the sketch's input shaping is switched on for "
    "that joint (each move is sent as two half moves half a sway period apart, so the second cancels the swing the first "
    "started), and the step is repeated to show the difference.",
    "**OPTIONAL**, with the arm powered and the ball in view, **resting on something so it cannot roll, not in your hand**, and "
    "**20 to 30 cm from the lens** (nearer, the step throws it out of the picture; a hand-held ball's own motion is "
    "taken for sway). Then run section 4's cell again (a new panel picks up `SHAPING`).",
    "one line per joint with the swing in pixels, its frequency and damping; then with shaping on; then the `SHAPING = ...` "
    "line to put in `my_settings.py`.",
    "\"the block left the picture\": ball farther away, or a smaller `SWAY_STEP_US`. A joint with no clear sway is left "
    "unshaped; that is fine. Only swings between 1.2 and 12 Hz with a good fit are used. `SHAPING = {}` switches it all off.")
C.append(code('''# ===================== 6. Motion smoothing (OPTIONAL) =====================
follow.stop_all()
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
_ax[0].set_ylabel("ball swing, px"); plt.tight_layout(); plt.show()'''))

sec("R. Recalibrate with the AprilTag board", "With the printed AprilTag board flat in front of the robot, the arm visits "
    "about 40 poses over it and fits which way the camera points and the shoulder, elbow and wrist zero corrections (the "
    "camera's position on the gripper stays as the mount in use has it). The follower then uses them. **This is the way to "
    "measure the 20° bracket's real direction**; it has not been run with a tilted camera yet, so check the residual. Following works without "
    "this: the camera closes the loop, so model errors only change how quickly the error shrinks. It helps most with the "
    "distance and with where the gripper axis sits in the picture.",
    "**OPTIONAL**: after the camera was touched or the bracket changed, when the board is at hand. Take the ball away. "
    "About 4 minutes; the arm moves on its own.",
    "\"board found\", one line per pose, the fit, and the corrections saved to `results/follow_calibration_tilt<N>.json` (loaded by "
    "0.2 from then on).",
    "board not found: is it near `BOARD_CENTER_XY`, flat and lit? A residual over 10 mm: do not use it (delete the file).")
C.append(code('''# ===================== R. Recalibrate with the AprilTag board (OPTIONAL) =====================
follow.stop_all()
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
        json.dump({"robot": robot.ROBOT_NAME, "tilt_deg": CAMERA_TILT_DEG, "when": time.strftime("%Y-%m-%d %H:%M"),
                   "section": "R", "target": "grid", "rms_mm": _cal.rms_mm,
                   "mount": mount.to_dict(), "offsets_deg": OFFSETS}, open(CAL_FILE, "w"), indent=1, default=float)
        print(f"in use and saved to {CAL_FILE}")
    S.go(START_POSE)'''))

sec("R2. Check or recalibrate with the checkers play mat", "With the checkers play mat taped where the game puts it "
    "(board's near edge 126 mm from the base axis, or `PLAYMAT_NEAR_EDGE_MM` in 0.1, centered on it, on the plexiglass), the arm visits the game's own "
    "approach pose over each dark square and some poses aiming the camera at squares, reads the mat's AprilTags, and "
    "fits the camera's direction (its position on the gripper stays as the mount has it). Nothing to swap: the grid "
    "page is not needed. `MAT_FIT` in 0.1 decides what is done with it:\n\n"
    "| `MAT_FIT` | Fitted | Used and saved |\n| --- | --- | --- |\n"
    "| `\"check\"` | camera direction, the mat's place | nothing: a report only |\n"
    "| `\"camera\"` (default) | camera direction, the mat's place | the camera direction; joint zeros kept as they are |\n"
    "| `\"camera+zeros\"` | camera direction, base, shoulder, elbow and wrist zeros; the mat held at its game place | all of them |\n\n"
    "Why not joint zeros by default: the game poses are much alike, so a zero error and a small shift or turn of the mat "
    "look the same. Held at its game place, the mat pins them down, but then a taping error goes into the zeros: right "
    "for the game as long as the mat stays put, wrong after it moves.",
    "**OPTIONAL**: after the camera was touched or the bracket changed, with the mat taped in place. Take the ball away. "
    "About 4 minutes; the arm moves on its own.",
    "the poses, the fit, the camera's direction before and after, where the mat appears against its game place, and the "
    "grasp-point error the game would see before and after (mm, in the mat's coordinates), with a map. Unless "
    "`MAT_FIT = \"check\"`, the result goes to `results/follow_calibration_tilt<N>.json` (loaded by 0.2 from then on; "
    "section R writes the same file).",
    "mat not found: lit, flat, `MAT_FACE_MM` right? A residual over 5 mm, or the axis moving more than 5 deg: not used; "
    "check the bracket, the lens file and the mount in 0.1.")
C.append(code('''# ===================== R2. Check or recalibrate with the checkers play mat (OPTIONAL) =====================
follow.stop_all()
if SIM:
    print("not on the simulator (tests/test_armprec.py runs this fit on a simulated mat)")
else:
    if BOARD_THICKNESS_MM < MAT_FACE_MM - 1:
        print(f"NOTE: BOARD_THICKNESS_MM is {BOARD_THICKNESS_MM:g}: the follower's floor does not know about the plexiglass; "
              f"set it to {MAT_FACE_MM:g} in 0.1 while the mat is on the table")
    _spec = playmat.PlayMatSpec(PLAYMAT_JSON, use=PLAYMAT_TAGS, near_edge_mm=PLAYMAT_NEAR_EDGE_MM).scaled(PLAYMAT_SCALE_BAR_MM)
    _meter = targets.PoseMeter(_spec, intr, min_tags=3)
    _center = tuple(_spec.board_center_in_base())
    S.camera_on(); S.arm_on(); S.lk.cmd("SHAPE * 0")
    _pose_fn = lambda: playmat.game_poses(_spec, MAT_FACE_MM, mount, n=KINECAL_POSES, intr=intr, envelope=S.envelope)
    _poses, _found, _res, _frame = trials.find_board(S, _meter, _center, mount, n_poses=KINECAL_POSES, pose_fn=_pose_fn)
    if _found is None:
        raise RuntimeError("play mat not found from any search pose")
    print(f"mat found ({_res.n_tags} tags); {sum('approach' in n for n, _ in _poses)} game approach poses, "
          f"{sum('look' in n for n, _ in _poses)} look poses")
    _samples, _visits = trials.collect_kinecal(S.lk, S.cam, _meter, _poses, frames=8, sleep=S.sleep)
    _names = [v.pose for v in _visits]
    _cal = playmat.fit_camera(_samples, _spec, MAT_FACE_MM, mount, OFFSETS, zeros=(MAT_FIT == "camera+zeros"))
    print(_cal.report())
    print(playmat.direction_text(mount, _cal.T_5_cam))
    if MAT_FIT != "camera+zeros":
        print(playmat.placement_text(_spec, MAT_FACE_MM, _cal.T_0_board))
    _before = playmat.game_errors(_samples, _names, _spec, MAT_FACE_MM, mount.T_5c(), OFFSETS)
    _after = playmat.game_errors(_samples, _names, _spec, MAT_FACE_MM, _cal.T_5_cam, _cal.offsets_deg)
    print("\\nwhat the game would see with the camera and zeros in use now:\\n" + playmat.errors_text(_before))
    print("\\n... and with the fitted ones:\\n" + playmat.errors_text(_after))
    playmat.error_map(_after, _spec, "with the fitted camera: model -> real grasp point (arrows 5 x)"); plt.show()
    _moved = np.degrees(np.arccos(np.clip(mount.R_5c()[:, 2] @ _cal.T_5_cam[:3, 2], -1, 1)))
    if MAT_FIT == "check":
        print('MAT_FIT = "check": nothing changed')
    elif _cal.rms_mm > 5.0 or _moved > 5.0:
        print(f"residual {_cal.rms_mm:.1f} mm, axis moved {_moved:.1f} deg: NOT used")
    else:
        mount = _cal.mount(f_px, CAMERA["width"])
        OFFSETS = [float(v) for v in _cal.offsets_deg] if (MAT_FIT == "camera+zeros" or OFFSETS) else None
        json.dump({"robot": robot.ROBOT_NAME, "tilt_deg": CAMERA_TILT_DEG, "when": time.strftime("%Y-%m-%d %H:%M"),
                   "section": "R2", "target": "playmat", "fit": MAT_FIT, "rms_mm": _cal.rms_mm,
                   "mount": mount.to_dict(), "offsets_deg": OFFSETS}, open(CAL_FILE, "w"), indent=1, default=float)
        print(f"in use and saved to {CAL_FILE}")
    S.go(START_POSE)'''))

sec("9. Finish", "Parks the arm in `START_POSE`, then leaves it holding (`FINISH = \"hold\"`) or lets it go limp "
    "(`\"limp\"`: asks you to hold it), and releases the port and the camera.", "**REQUIRED** at the end.")
C.append(code('''# ===================== 9. Finish (REQUIRED) =====================
follow.stop_all()
for _name, (_log, _cfg) in LOGS.items():
    print(_name + ":", follow.summary(_log, _cfg).replace("\\n", "; "))
if PANEL is not None:
    for _i, (_name, _log, _cfg) in enumerate(PANEL.runs):
        print(f"panel run {_i + 1} ({_name}):", follow.summary(_log, _cfg).replace("\\n", "; "))
S.go(START_POSE)
S.close(limp=(FINISH == "limp"))'''))

nb.cells = C
nb.metadata["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
nbf.write(nb, sys.argv[1])
print(len(C), "cells")
