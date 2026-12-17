"""Writes notebooks/pick_place.ipynb.  python tools/make_pick_place_notebook.py notebooks/pick_place.ipynb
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


C.append(md("""# Pick and place: how well the arm moves checkers pieces on the play mat

Copyright (c) 2026 Tico Hannan. BSD-3-Clause. Design: `docs/design.md` (DD-PREC, PP-1 to PP-10). Code: `armprec/pickplace.py`,
`armprec/piecevision.py`, `armprec/gripper.py`.

The arm picks up an S40 checkers piece, carries it and releases it on the checkers play mat, and the gripper camera
measures every step: where the piece stood before, how it sits in the jaws, where it stands afterwards. Positions are
read in the mat's own coordinates from the AprilTags in the same picture, so the placement errors reported do not
depend on the arm model.

| Section | Result | Time |
| --- | --- | --- |
| 0 | settings, imports, robot file, session (camera and arm), jaw sizes, gripper calibration if saved | 1 min |
| 1 | arm and camera panel | any time |
| 2 | **the mat's place, found again** (it may have been bumped) | every session, 1 min |
| 3 | **gripper calibration on a real piece**: contact, hold and release pulses, how the piece sits in the jaws | ONCE per gripper and piece, 5 min |
| 4 | **piece vision**: the piece's color, and a check of its measured position against a square's center | ONCE per room and light, 2 min |
| 5 | one pick and place, every number shown | 1 min |
| 6 | **tour**: one piece over every dark square, one diagonal step at a time | 25 min |
| 7 | **carry distance and tilt**: longer moves, set-downs on the way, pitch changes on one square | 20 min |
| 8 | **king**: the same with two stacked pieces, and making a king | 10 min |
| 9 | results: tables, error map, error against tilt | any time |
| R | camera direction from the play mat, if section 2 says the camera rather than the mat has moved | OPTIONAL, 4 min |
| 10 | park, hold or limp, release camera and port | |

**Arduino sketch: `servo_bridge` v0.3**, checked when the arm connects.

**How a move goes.** Look at the piece from 110 mm; go to 55 mm above it, arriving from higher up so every joint keeps
turning the way it will on the way down; read the mat's tags from there and shift the descent by what they show (the
arm model is 6 to 8 mm off over the work area); come down slowly, read the tags once more 12 mm up; close; lift slowly;
look at the piece in the jaws; carry; come down the same way; open; lift slowly; step back and measure.
`PLACE_CORRECT = "none"` aims the release by the arm model alone (through the mat's place from section 2), so the error
shows what the model is worth; `"tags"` corrects it like the pick. The height above the mat always comes from the tags.

**The jaws.** Before any descent the lowest point of the jaws (the lower plate's tip and the screw head under it) is
worked out from `GRIPPER` in 0.1 and must stay `CLEARANCE_MM` above the mat's face; a move that would not is refused.
On the arm, nothing goes down to grip height until `GRIPPER` holds sizes measured on this gripper (`measured=True`) and
section 3 has found the hold pulse.

**Tilt.** Pitch turns the gripper about the line the jaws close along. A piece picked at one pitch and released at
another is tilted by the difference. The far row is reachable only near -35°, the near row near -70°, so long carries
tilt the piece; section 7 measures what that does.

**Stopping and going back.** Sections 6 to 8 run in the background with Start, Pause, Resume and Stop. Pause takes
effect when the leg being moved ends; Stop stops the arm at once and it holds. Start again goes on with the first move
not yet done; a piece left in the jaws is put down first where it was going. Any other cell that moves the arm stops a
running panel first. `S.reset()` releases every camera and port this kernel holds. `PORT = "SIM"` runs everything on the
simulator."""))

sec("0.1 Settings", "Everything that differs between arms, cameras, rooms and pieces. Keep your own values in "
    "`my_settings.py` next to this notebook (only the lines you change): updates never overwrite that file.",
    "**REQUIRED**, first.", "which values came from `my_settings.py`.")
C.append(code('''# ===================== 0.1 Settings (REQUIRED) =====================
PORT = "COM3"                     # or "SIM"
ROBOT_CONFIG = "../../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h"   # YOUR arm's file
CAMERA = dict(name="ELP", index=1, width=640, height=480, fmt="YUY2", orientation=(180, False, False))   # YUY2: the format the lens file was made in
CAMERA_FILE = "results/camera_elp_640x480.json"   # lens calibration from the arm-precision notebook
F_PX_GUESS = 466.0                # focal length in pixels at CAMERA width when there is no CAMERA_FILE
CAMERA_TILT_DEG = 20              # the bracket on the arm: 20 = elp_camera_bracket_20, 0 = elp_camera_bracket rev 1.4
MOUNT_TILTED = None               # a measured mount, dict(pos_5=..., up_5=..., right_5=...); None: from the drawing
                                  # (results/follow_calibration_tilt20.json from ball_follow R2 or section R is used when there)
CAMERA_POS_5 = None               # the lens's optical center in frame 5 (mm) measured on the arm, (x5, y5, z5); it wins over the
                                  # drawing and over the saved calibration's position (the saved direction is kept). Run R again after
SAFETY = dict(margin_mm=10.0, floor_mm=5.0)
MAGNET = True                     # the magnet hanger is on the gripper (False: taken off; the gripper's own poses again)
MAGNET_TRAVEL_MM = 46.0           # the magnet's cup this far over the mat whenever the arm moves (a king 36.8 + 9; at 42
                                  # the cup touched a king's screw in section 2: the arm stands a few mm lower than its
                                  # model): it must not sweep across pieces. Lower it (e.g. 5) for section R on an empty mat
MAGNET_HANG = dict(point_5=(-8.72, -17.17, 33.07), drop_mm=46.4)   # the hung magnet with the cone cup (hanger 0.4.0): every
                                  # pose keeps its rim floor_mm above the mat, like the arm's own parts (with MAGNET)
MAGNET_JAW_US = 1540              # section M: the gripper's pulse with the magnet (pads 25 mm apart, rubber band round the fingers)
MAGNET_TRIM = (0.0, 0.0)          # section M: aim correction from M6 (mm out along the reach, to the arm's left)
AIM_SQUARES = (22, 18, 3, 6, 27, 30)   # section M6: where the aim is checked (middle, far, near; both sides)
MAGNET_LEAN = ()                  # section M: ((reach mm, deg), ...) the magnet's lean from plumb, from M2 (empty: plumb)
MAGNET_LOOK = True                # section M: the camera's look at a piece before a pick and after a place. False for
                                  # pieces the camera cannot see (grey): picks go to the square's center
MAGNET_SWEEP_DEG = (0, -8, 8, -15, 15)   # section M: base turns tried when a place is hidden behind the magnet or jaws
MAGNET_STEP_MM = 3.0              # section M: up and down over a place in steps this long (one long move swings sideways)
MAGNET_RECHECK_MM = 10.0          # section M: the tags read again this high over a place, to correct the last bit (None: not)
MAGNET_SWING_S = 2.0              # section M: the wait over a place for the hanging magnet to stop swinging (s)
MAGNET_CHECK = True               # section M: the board check after every move. False for pieces the camera cannot tell
                                  # from the mat (grey on black squares): then watch each move yourself
RECOGNIZE = {22: 1, 18: 2}        # section M0: what you put where (1 single, 2 king); the arm says what it sees
SURVEY = {**{s: 1 for s in range(1, 13)}, **{s: 1 for s in range(21, 33)}}   # section M7: the full set (1 single,
                                  # 2 king; squares not named empty). Start position: reds on 1-12, whites on 21-32;
                                  # then swap the colors (same squares, same answer). Kings: e.g.
                                  # {1: 2, 6: 2, 14: 2, 19: 2, 27: 2, 32: 2, 10: 1, 23: 1}
KING_CYCLE = (22, 18, 15)         # section M1K: stack the piece on the 1st onto the one on the 2nd (a crown), carry the
                                  # king to the 3rd and back (the magnet lifts a king as one: it cannot take it apart)
CAL_POSES = dict(approach_mm=90.0, grip_above_mm=40.0, look_mm=150.0)   # the camera-mount / joint fit poses, raised for the
                                  # magnet (with MAGNET): at the gripper's heights (55, 9, 110) the cup's rim would be 16 mm below the mat
POSES = {}
START_POSE = "level_view"

# ---- the play mat (tools/apriltag-checkerboard v2.0.0) on the plexiglass
PLAYMAT_JSON = "../../../tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json"
PLAYMAT_SCALE_BAR_MM = 100.0      # the mat's 100 mm bar as measured on the print
PLAYMAT_NEAR_EDGE_MM = 124.0      # where the mat lies: the board's near edge from the waist axis, by ruler (the game: 126)
PLAYMAT_TAGS = ("big", "small", "margin")
BOARD_THICKNESS_MM = 9.35         # height of the mat's printed face above the table (plexiglass + paper)
MAT_SHIFT_MM = 2.0                # section 2: beyond this shift or turn from where the mat is set, the found place is used
MAT_TURN_DEG = 0.5
BUMP_MM = 15.0                    # a run stops when the mat appears to jump by more than this between two looks from the same pose
                                  # (twice this between different poses). The arm comes to the same pose up to 9-12 mm apart
                                  # depending on where it came from (dead band), so less than that cannot be told from a bump

# ---- the gripper's jaws (armprec/gripper.py). Sir Pinch-a-lot, 2026-12-07, by caliper: plate stack 6.13 mm, screw head
# 8.25 mm below the top of the upper plate, pad 11 mm, tip 10.8 mm wide; gaps 48 mm at 1150 us and 34 at 1400 with the
# jaws pushed apart. On a piece: barely touching at 1540 us, firm at 1560, very firm at 1570; opening, it slips out at 1530.
# Pushed together the jaws still touch the piece at 1430 and clear it at 1410: about 7 mm of play.
GRIPPER = dict(gaps_mm={1150: 48.0, 1400: 34.0, 1540: 25.0},   # gripper pulse: gap between the rubber faces, jaws pushed apart
               play_mm=7.0,                 # how much narrower the gap is with the jaws pushed together
               stack_mm=6.13, screw_below_mm=2.12, screw_from_tip_mm=5.0, pad_len_mm=11.0, tip_width_mm=10.8,
               piece_behind_tip_mm=5.5,     # where a piece's axis is aimed, behind the jaw tips (the middle of the pad)
               stack_mid_x5=-2.65,          # middle of the plate stack below the gripper's axis (not measured: reference drawing)
               measured=True, note="Sir Pinch-a-lot, caliper 2026-12-07")
GRIP_FILE = "results/gripper_calibration_s40.json"   # section 3 writes it; 0.2 loads it
PIECE_FINDER = "color"            # how a piece on the mat is found: "color" (the sampled color) or "mat" (anything that is not
                                  # the bare mat: any piece color, also two-colored ones; the in-hand check still uses the color)
JAW_MIDDLE_RIGHT_MM = 0.0         # where the jaws really meet, across the gripper: section D1's "before either pad touched, the
                                  # piece was +x mm from the middle" ADDED to the value that was set here during that run
CLOSE_STEP_US = 20.0              # section D1: the jaws close this much per step
ROLL_TRIMS = (-9.0, -6.0, -3.0, 0.0, 3.0)   # section D2: the roll trims tried (deg); those the pulse limits do not allow are skipped
ROLL_SWEEP_MM = 15.0              # section D2: the open jaws' lowest point this high above the mat
STANDING_RMS_PX = 3.2             # a piece counts as standing when the upright outline fits within this (px). Raise it a little
                                  # when a piece that stands is refused with "rms 3.x px"; a piece on its side fits far worse
TIP_MARKS = True                  # blue tape on both jaw tips: at grip height the jaws are centered on the piece by them
ROLL_TRIM_DEG = 0.0               # turns the gripper about its own axis by this much at every pose, to level the two jaw tips
                                  # (section D2 finds it). Below 0 needs ROLL_MIN_US under 500
ROLL_MIN_US = None                # the roll servo's lowest pulse for this session; None: the robot file's 500 us, where roll is
                                  # 0 deg, so the roll cannot be commanded below 0. 500 us is the usual low end of a hobby
                                  # servo's pulse range, not a measured stop: many still follow down to about 400 us (-9 deg).
                                  # Needs servo_bridge 0.4 on the board (0.3 refuses pulses under 500). Try 400 with section D2;
                                  # if the gripper does not turn below trim 0, the servo ignores such pulses
STOP_AT_GRASP = True              # section 3: wait at the grip height, jaws open, until Enter (s stops), and save that picture
GRIP_RECHECK_MM = None            # read the tags once more this high above the grip point on the way down (was 12); None: only at
                                  # the approach pose (at 12 mm the few tags left in view gave corrections 10 mm wrong, PP-13)
GRIP_HOLD_US = 1570.0             # the hold pulse (found by hand 2026-12-07). None: from GRIP_FILE, i.e. section 3 must run first
GRIP_RELEASE_US = None            # None: from GRIP_FILE, else the smallest opening that clears the piece with the play (about 1390)
HOLD_MARGIN_US = 30.0             # hold = the pulse that first lifts the piece + this (MG996R: no stalling against the piece)
OPEN_FOR = "wide"                 # jaws on the way down: "wide" (fully open: a lone piece), "tight" (just wider than the
                                  # piece: pieces on the squares around it)
SIDE_CLEAR_MM = 4.0               # "tight": room each side of the piece

# ---- the piece and the moves
OBJECT = "red checker S40"
ROOM = "home"                     # a new room or light: a new name here, then section 4
COLOR_FROM = "red ball 25 mm"     # a saved profile of the same plastic to start from when OBJECT has none yet
REDO_COLOR = False
GRASP_ABOVE_MM = 7.0              # where on the band the pads' middle goes, above the piece's bottom (raised where the jaws need it)
APPROACH_MM = 55.0                # the approach pose, above the grip
LOOK_MM = 110.0                   # lens to piece when looking
CLEARANCE_MM = 1.5                # jaws' lowest point above the surface the piece stands on
RELEASE_MM = 1.0                  # the piece's lowest edge above the surface when the jaws open
PICK_CORRECT = "tags"             # "tags": the descent to a piece is shifted by what the mat's tags show; "none": arm model alone
PLACE_CORRECT = "none"            # the same for the release. "none" measures what the arm model is worth
USE_IN_HAND = True                # allow for where the piece sits across and along the jaws when aiming the release
ERROR_LIMIT_MM = 10.0             # a run stops when a piece stands farther than this from its target
IN_HAND_LIMIT_MM = 10.0           # ... or sat farther than this from its place in the jaws (the release is aimed with where it
                                  # sits, USE_IN_HAND; on the arm a firmly held piece has read up to 7.6 mm along the jaws)
SETTLE_S = 1.0
STILL = dict(mm=0.4, window=12, timeout_s=5.0)   # wait until the camera stops swaying (trials.STILL); None: no wait
SCAN_GRIP = "open"
FRAMES = 3                        # pictures per measurement of a piece

PIECE_SQUARE = 22                 # sections 3 to 5: the square the piece stands on at the start
MOVE_TO = 18                      # section 5
TOUR_START = None                 # section 6: start the tour at this square of its path instead of 5; 17 leaves out the four far
                                  # rows (17, 21, 17, 22, ... 29: the near half of the board). The piece must stand there
TOUR_SLOTS = ()                   # section 6: storage slots to visit after the squares, e.g. ("L4", "R4")
TOUR_RESUME = ""                  # a log folder of an earlier tour (results/<stamp>_pickplace) to go on from
CARRY_ROWS = (1, 2, 3, 5, 7)      # section 7: rows carried, from the near row
CARRY_SET_DOWN = (None, 1, 2, 3)  # None: straight; k: set down every k rows
PITCH_SQUARE = 18                 # section 7: the square for the pitch changes
PITCH_DELTAS = (5, 10, 15, 20)
REPS = 1
KING_GRIPS = ("lower", "seam")    # section 8
KING_SQUARES = (22, 18)           # the king is carried from the first to the second and back
CLEAR_HEIGHTS_MM = (100, 50, 20)  # section C: the heights of the clearance sweep, highest first; each needs the one above it finished
CLEAR_POINTS = "squares"          # "squares" (the 32 dark squares) or "squares+slots" (also the usable storage slots)
CLEAR_MIN_MM = 10.0               # a point is not visited (or not lowered to) when the level above says less than this would be left
CLEAR_CHECKED = False             # True: sections R and 3 to 8 run without section C having reached 50 mm in this session
MAT_FIT = "check"                 # section R: "check", "camera", or "camera+zeros" (also the joint zeros; the mat must lie where 0.1 says)
KINECAL_POSES = 40
FINISH = "hold"                   # section 10: "hold" or "limp"

import os
if os.path.exists("my_settings.py"):
    _before = dict(globals())
    exec(open("my_settings.py", encoding="utf-8").read())
    print("from my_settings.py:", ", ".join(k for k in globals() if not k.startswith("_") and k != "In"
                                            and (k not in _before or globals()[k] is not _before[k])) or "nothing")
else:
    print("no my_settings.py: using the values in this cell")'''))

sec("0.2 Imports, robot, session", "Loads the packages, the robot file, the lens calibration, the camera mount, the jaw "
    "sizes, the saved gripper calibration and piece color if there are any, and makes the session `S` and the "
    "pick-and-place object `PP`. Running it again closes the previous session's camera and port first.",
    "**REQUIRED**, after 0.1 (and again after changing 0.1).",
    "the package version, the robot's joints, the lens and mount in use, the jaws line, the gripper pulses in use, the "
    "feasible gripper pitch per row of the board, and the log folder.")
C.append(code('''# ===================== 0.2 Imports, robot, session (REQUIRED) =====================
import os, sys, time, json
import numpy as np
import matplotlib.pyplot as plt
sys.path.insert(0, "..")
from rot3u_demo4 import robot, vision, sim, geometry, profiles
from armprec import targets, kinecal, trials, session, follow, playmat, gripper, piecevision, pickplace, simcam, simpiece, colorcal, magnet, simmagnet
import armprec
NEEDS = "0.9.23"
if tuple(map(int, armprec.__version__.split("."))) < tuple(map(int, NEEDS.split("."))):
    raise RuntimeError(f"this kernel still has armprec {armprec.__version__} loaded; the notebook needs {NEEDS}. "
                       "The code was updated (git pull) after the kernel started: Kernel > Restart, then run 0.1 and 0.2")
print("armprec", armprec.__version__, "| Arduino sketch needed: servo_bridge 0.3 (checked when the arm connects)")
follow.stop_all()
session.release_all(say=lambda s: None)
SIM = PORT == "SIM"
STAMP = time.strftime("%Y%m%d_%H%M%S")
LOG_DIR = f"results/{STAMP}_pickplace"
os.makedirs("results", exist_ok=True)
robot.load_config(ROBOT_CONFIG)
if ROLL_MIN_US is not None:                       # the roll servo's lowest pulse, for this session (see 0.1)
    robot.MIN_US[4] = int(ROLL_MIN_US)
    print(f"roll: lowest pulse {robot.MIN_US[4]} us = {robot.us_to_deg(4, robot.MIN_US[4]):+.1f} deg (robot file: 500 us = 0 deg)")
print(robot.describe())
trials.STILL = None if SIM else STILL
trials.SCAN_GRIP_US = (robot.GRIP_OPEN_US if SCAN_GRIP == "open" else None if SCAN_GRIP == "hold" else float(SCAN_GRIP))
f_px = F_PX_GUESS
if os.path.exists(CAMERA_FILE) and not SIM:
    intr = targets.Intrinsics.load(CAMERA_FILE); f_px = intr.f_px
    print(f"lens from {CAMERA_FILE}: f {f_px:.1f} px, center {intr.K[0][2]:.0f}, {intr.K[1][2]:.0f}")
else:
    intr = targets.Intrinsics.nominal(CAMERA["width"], CAMERA["height"], F_PX_GUESS)
    print(f"lens: nominal, f {F_PX_GUESS:g} px (no {CAMERA_FILE})")
mount = (geometry.CameraMount(**MOUNT_TILTED, f_px=f_px, ref_width=CAMERA["width"]) if MOUNT_TILTED else
         follow.elp_bracket_mount(CAMERA_TILT_DEG, f_px=f_px, ref_width=CAMERA["width"]))
OFFSETS = None
CAL_FILE = f"results/follow_calibration_tilt{CAMERA_TILT_DEG}.json"
if os.path.exists(CAL_FILE) and not SIM:
    _c = json.load(open(CAL_FILE))
    if _c.get("robot") == robot.ROBOT_NAME:
        mount = geometry.CameraMount.from_dict(_c["mount"]); OFFSETS = _c["offsets_deg"]
        print(f"camera direction and joint zeros from section {_c.get('section', 'R')} ({_c['when']})")
if CAMERA_POS_5 is not None:
    mount = geometry.CameraMount(pos_5=tuple(map(float, CAMERA_POS_5)), up_5=mount.up_5, right_5=mount.right_5, f_px=mount.f_px,
                                 ref_width=mount.ref_width)
    print(f"camera position from CAMERA_POS_5 (measured): run section R again so the zeros and the camera direction fit it")
_ax = mount.R_5c()[:, 2]
print(f"camera: lens at ({mount.pos_5[0]:.1f}, {mount.pos_5[1]:.1f}, {mount.pos_5[2]:.1f}) mm in frame 5, looking "
      f"{np.degrees(np.arctan2(-_ax[0], _ax[2])):.1f} deg down from the gripper axis"
      + ("" if (MOUNT_TILTED or OFFSETS is not None or os.path.exists(CAL_FILE)) else " (from the bracket's drawing, not measured: section R)"))
spec = playmat.PlayMatSpec(PLAYMAT_JSON, use=PLAYMAT_TAGS, near_edge_mm=PLAYMAT_NEAR_EDGE_MM).scaled(PLAYMAT_SCALE_BAR_MM)
print(spec.describe())
meter = targets.PoseMeter(spec, intr, min_tags=3)
JAW = gripper.JawModel(**GRIPPER)
print(JAW.describe())
GRIPCAL = None
GRIP = dict(hold=GRIP_HOLD_US, release=GRIP_RELEASE_US)
if os.path.exists(GRIP_FILE) and not SIM:
    GRIPCAL = json.load(open(GRIP_FILE))
    if GRIPCAL.get("robot") == robot.ROBOT_NAME:
        GRIP = dict(hold=GRIP_HOLD_US or GRIPCAL["hold_us"], release=GRIP_RELEASE_US or GRIPCAL.get("release_used_us"))
        print(f"gripper calibration from {GRIP_FILE} ({GRIPCAL['when']}): lifts a piece at {GRIPCAL['contact_us']:.0f} us")
world = camera_factory = PIECES = None
if SIM:      # a simulated arm with joint zeros a little off, the mat taped a little off, and pieces the jaws can move
    world = sim.SimWorld(pose="TABLE", clutter=False)
    _a = np.radians(0.5); _R = np.array([[np.cos(_a), -np.sin(_a), 0], [np.sin(_a), np.cos(_a), 0], [0, 0, 1]])
    _Tn = spec.T_0_board(BOARD_THICKNESS_MM); _c = spec.center_mm()
    T0B = np.eye(4); T0B[:3, :3] = _R @ _Tn[:3, :3]
    T0B[:3, 3] = (_Tn @ np.r_[_c, 1])[:3] + np.array([2.0, 3.0, 0.0]) - T0B[:3, :3] @ _c
    PIECES = (simmagnet.MagnetSim(BOARD_THICKNESS_MM, world, jaw=JAW) if MAGNET     # the hung magnet and T40 pieces
              else simpiece.PieceSim(BOARD_THICKNESS_MM, JAW))
    camera_factory = lambda w: simcam.SimBoardCamera(w, spec, intr, T0B, mount, offsets_deg=(0.8, -1.0, 0.6, 1.2, 0.0),
                                                   px_per_mm=6.0, pieces=PIECES)
S = session.Session(PORT, CAMERA, STAMP, settle_s=0.3 if SIM else SETTLE_S, mount=mount, poses=POSES, sim_world=world,
                    sim_camera_factory=camera_factory, safety_cfg=dict(SAFETY, floor_mm=SAFETY["floor_mm"] + BOARD_THICKNESS_MM, hang=dict(MAGNET_HANG, floor_mm=BOARD_THICKNESS_MM + MAGNET_TRAVEL_MM, over_x_mm=(PLAYMAT_NEAR_EDGE_MM or 126.0) - 18.0) if MAGNET else None))
print("magnet hanger: " + (f"ON - every pose keeps its rim {SAFETY['floor_mm']:g} mm above the mat; calibration poses raised"
                           if MAGNET else "off (MAGNET = False): the gripper's own poses"))
PROFILE = None if (REDO_COLOR or SIM) else (profiles.find(OBJECT, ROOM, "profiles") or profiles.find(COLOR_FROM, ROOM, "profiles"))
COLOR = vision.PRESETS["red"] if SIM else (PROFILE.model() if PROFILE else None)
COLOR_OWN = SIM or (PROFILE is not None and PROFILE.object == OBJECT)       # False: none, or only COLOR_FROM's, until section 4 has sampled
print(f"color for '{OBJECT}' in '{ROOM}':", (COLOR if PROFILE is None else f"{COLOR} (profile '{PROFILE.object}')") if COLOR else "none saved",
      "" if COLOR_OWN else "-> run section 4 before section 3: the piece's own color has not been sampled")
SETTINGS = {k: v for k, v in globals().items() if k.isupper() and isinstance(v, (int, float, str, tuple, list, dict, bool, type(None)))}


def make_pp():
    """The pick-and-place object from the settings as they are now."""
    JAW.across_y5_mm = -float(JAW_MIDDLE_RIGHT_MM) * float(np.sign(mount.T_5c()[1, 0]) or 1.0)   # picture-right is +-y5
    pp = pickplace.PickPlace(S, spec, meter, intr, mount, JAW, COLOR, BOARD_THICKNESS_MM, offsets_deg=OFFSETS, grip=GRIP,
                             grasp_above_mm=GRASP_ABOVE_MM, approach_mm=APPROACH_MM, look_mm=LOOK_MM, clearance_mm=CLEARANCE_MM,
                             release_mm=RELEASE_MM, open_for=OPEN_FOR, side_clear_mm=SIDE_CLEAR_MM, hold_margin_us=HOLD_MARGIN_US,
                             use_in_hand=USE_IN_HAND, correct=PLACE_CORRECT, pick_correct=PICK_CORRECT, frames=FRAMES,
                             still=None if SIM else STILL, error_limit_mm=ERROR_LIMIT_MM, in_hand_limit_mm=IN_HAND_LIMIT_MM,
                             bump_mm=BUMP_MM, log_dir=LOG_DIR, settings=SETTINGS)
    pp.set_roll_trim(ROLL_TRIM_DEG)
    pp.finder, pp.tip_marks, pp.max_rms_px = PIECE_FINDER, TIP_MARKS, STANDING_RMS_PX
    return pp


CLEAR = {}                         # section C: {height: {"records": [...], "run": Runner}}


def clear_done(h):
    return h in CLEAR and CLEAR[h]["run"] is not None and CLEAR[h]["run"].reason == "finished"


def need_clearance(what, h=50.0):
    """Stops a section that brings the jaws near the mat until the clearance sweep (section C) has finished at h mm
    or lower in this session (on the arm)."""
    if not (SIM or CLEAR_CHECKED or any(clear_done(x) for x in CLEAR if x <= h)):
        raise RuntimeError(f"{what}: first run section C (clearance sweep) down to {h:g} mm, so the jaws' real height over the mat "
                           "is known; CLEAR_CHECKED = True in 0.1 skips this")


def setup(pieces, empty=(), note=""):
    """What to put on the mat before a magnet cell runs: {square or slot: 1 single | 2 king}; empty: places that must be
    clear. On the arm it waits for Enter."""
    _k = {1: "single", 2: "KING"}
    _on = ", ".join(f"{_k.get(int(n), n)} on {q}" for q, n in pieces.items()) or "nothing"
    _txt = f"SET UP: {_on}. Everything else off the mat and its slots" + (f" (keep {', '.join(map(str, empty))} clear)" if empty else "") + "."
    print(_txt + (" " + note if note else ""))
    if not SIM:
        input("set up as above, then press Enter (interrupt the kernel to stop) ")


def ready(what, magnet=False):
    """Stops a section that cannot run as things are: a gripper section with the magnet hung (MAGNET), no color
    sampled for the color finder, no hold pulse yet (on the arm)."""
    follow.stop_all()
    if MAGNET and not magnet:
        raise RuntimeError(f"MAGNET = True: {what} with the jaws would close them under the hanging magnet. Use section M "
                           "(magnet pick and place), or take the hanger off and set MAGNET = False in my_settings.py")
    if not MAGNET and magnet:
        raise RuntimeError("section M needs the magnet hanger on and MAGNET = True in my_settings.py")
    if not magnet:
        need_clearance(what)
    if COLOR is None and PIECE_FINDER == "color":
        raise RuntimeError("no color for the piece yet: run section 4 (or PIECE_FINDER = 'mat' in my_settings.py)")
    if magnet:
        S.camera_on(); S.arm_on()
        return
    if not SIM and PP.grip.get("hold") is None:
        raise RuntimeError(f"{what} needs the gripper's hold pulse: run section 3 (or set GRIP_HOLD_US in 0.1)")
    S.camera_on(); S.arm_on()


def sim_pieces(*squares, king=None):
    """Simulator only: put pieces on these squares (and a second piece on top of the one on `king`)."""
    if not SIM:
        return
    PIECES.pieces.clear()
    for s in squares:
        p = (T0B @ np.r_[spec.to_target([spec.square_center(s)])[0], 1.0])[:3]
        q = PIECES.add(p[0], p[1])
        if s == king:
            PIECES.add(0, 0, on=q)


def make_mp():
    """The magnet pick-and-place object (section M) from the settings as they are now."""
    mp = magnet.MagnetPickPlace(S, spec, meter, intr, mount, JAW, COLOR, BOARD_THICKNESS_MM, offsets_deg=OFFSETS,
                                tool=magnet.MagnetTool(jaw_us=MAGNET_JAW_US, lean=tuple(MAGNET_LEAN), trim=tuple(MAGNET_TRIM)),
                                frames=FRAMES,
                                still=None if SIM else STILL, log_dir=LOG_DIR, settings=SETTINGS)
    mp.set_roll_trim(ROLL_TRIM_DEG)
    mp.finder, mp.max_rms_px = PIECE_FINDER, STANDING_RMS_PX
    mp.check_moves = bool(MAGNET_CHECK)
    mp.swing_s = float(MAGNET_SWING_S)
    mp.step_mm = float(MAGNET_STEP_MM)
    mp.recheck_mm = MAGNET_RECHECK_MM
    mp.look_enabled = bool(MAGNET_LOOK)
    mp.travel_clear = float(MAGNET_TRAVEL_MM) - 36.8          # over a king (rev B, 36.8 mm with its screw)
    mp.sweep_deg = tuple(float(d) for d in MAGNET_SWEEP_DEG)
    if PP.mat.get("found"):                # the mat's place as section 2 found it
        mp.T0b, mp.mat = PP.T0b.copy(), dict(PP.mat)
    return mp


MP = None                          # section M makes it
PP = make_pp()
if not SIM and GRIP["hold"] is None:
    PP.grip["hold"] = None
RUN = {}
print("gripper pulses: open", PP.grip["open"], "| hold", PP.grip["hold"] if PP.grip["hold"] else "NOT SET (section 3)",
      "| release", PP.release_us())
print("gripper pitch that reaches each row (deg), from the robot file and the mat's place as set:")
for _r in range(8):
    _p = [PP.pitches(4 * _r + k) for k in range(1, 5)]
    print(f"  squares {4 * _r + 1:2d}-{4 * _r + 4:2d}: " + "  ".join(f"{min(x):+d}..{max(x):+d}" if x else "  none  " for x in _p)
          + f"   shared by the row: {sorted(set.intersection(*map(set, _p))) or 'none'}")
print("log folder:", LOG_DIR)'''))

sec("1. Arm and camera panel", "Buttons for the camera, the arm, named poses and going limp.", "**OPTIONAL**, any time.")
C.append(code('''# ===================== 1. Arm and camera panel (OPTIONAL) =====================
S.panel(meter)'''))

sec("C. Clearance sweep above the mat", "Finds out how high the jaws really are over the mat before anything goes near it. "
    "The open jaws are held over every dark square (near row first), their lowest point `CLEAR_HEIGHT_MM` above the mat's "
    "face by the arm model, and at each stop the height is measured from the mat's tags, without the arm model. Run it "
    "at 100 mm, look at the result, then at 50, then at 20: each level needs the one above it finished, and skips the "
    "points where the level above says less than `CLEAR_MIN_MM` would be left. Below 40 mm each point is first "
    "approached 30 mm higher and measured there, and the jaws only go down if that leaves `CLEAR_MIN_MM`. The run stops "
    "by itself when the jaws are found at less than half the height asked for. **Pause** waits at the end of the "
    "move in hand, **Stop** stops the arm at once (it holds), **Mark** notes the point in hand, the pulses last sent "
    "and whatever you type next to it, and the run goes on.",
    "**REQUIRED** on the arm before section R and before any pick, down to 50 mm at least; again after the mat's backing, "
    "the table or the arm's zeros changed (`BOARD_THICKNESS_MM` in 0.1 is the mat's face above the table). Nothing on the "
    "mat. Set `CLEAR_HEIGHT_MM` in the cell's first line, run it, press Start; about 3 minutes a level. Keep a hand near "
    "Stop on the first run of each level.",
    "one line per point: the height asked for and the one measured. The second cell prints, per level, the mean and "
    "the extremes, how the error tilts across the mat (mm per 100 mm), what the next level down would leave, and your "
    "marks, and draws the error over the mat. An arm whose zeros are right is within a few mm everywhere; a tilt toward "
    "the far edge of more than 5 mm per 100 mm is a shoulder or elbow zero (section R with `MAT_FIT = \"camera+zeros\"`).",
    "\"no tags read\": the camera sees too little of the mat from there (the far row from high up); those points are "
    "judged from the others. \"not visited\" / \"not lowered\": the level above, or the look from above, says the jaws "
    "would come too close; fix the zeros (section R) and run the levels again. A point the arm's own guard refuses is "
    "reported and skipped.")
C.append(code('''CLEAR_HEIGHT_MM = 100             # this run's level: one of CLEAR_HEIGHTS_MM, highest first
# ===================== C. Clearance sweep above the mat (REQUIRED before R and before any pick) =====================
follow.stop_all()
S.camera_on(); S.go(START_POSE)
_levels = sorted((float(x) for x in CLEAR_HEIGHTS_MM), reverse=True)
_h = float(CLEAR_HEIGHT_MM)
if _h not in _levels:
    raise RuntimeError(f"CLEAR_HEIGHT_MM must be one of {_levels}")
_above = [x for x in _levels if x > _h]
if _above and not clear_done(min(_above)):
    raise RuntimeError(f"run this cell with CLEAR_HEIGHT_MM = {min(_above):g} first and let it finish")
_prev = pickplace.clearance_drops(CLEAR[min(_above)]["records"]) if _above else None
CLEAR[_h] = {"records": [], "run": None}
_jobs = [dict(name=n, XY=xy, h=_h) for n, xy in PP.clearance_points(CLEAR_POINTS)]


def _step(pp, j, _recs=CLEAR[_h]["records"], _prev=_prev):
    return pickplace.hover_text(pp.hover(j["name"], j["XY"], j["h"], prev=_prev, min_clear_mm=CLEAR_MIN_MM, out=_recs))


print(f"{len(_jobs)} points, the jaws' lowest point {_h:g} mm above the mat's face (which is {BOARD_THICKNESS_MM:g} mm above the table)")
RUN["clear"] = CLEAR[_h]["run"] = pickplace.Runner(PP, _jobs, f"clearance sweep at {_h:g} mm", step=_step, unit="points").show()'''))
C.append(code('''# ----- C, results: run after a level has ended
for _h in sorted(CLEAR, reverse=True):
    _lower = [x for x in sorted((float(x) for x in CLEAR_HEIGHTS_MM), reverse=True) if x < _h]
    _run = CLEAR[_h]["run"]
    print(f"--- {_h:g} mm: {_run.reason or _run.state}")
    print(pickplace.clearance_text(CLEAR[_h]["records"], CLEAR_MIN_MM, _lower[0] if _lower else None))
    for _m in _run.marks:
        print(f"  MARK at point {_m['done'] + 1} ({(_m['job'] or {}).get('name', '')}), pulses {_m['pulses']}: {_m['note']}")
    _r = [r for r in CLEAR[_h]["records"] if r.get("drop_mm") is not None]
    if _r:
        plt.figure(figsize=(5.2, 4.6))
        _sc = plt.scatter([-r["XY"][1] for r in _r], [r["XY"][0] for r in _r], c=[-r["drop_mm"] for r in _r], cmap="coolwarm_r", s=260)
        for r in _r:
            plt.annotate(f"{-r['drop_mm']:+.0f}", (-r["XY"][1], r["XY"][0]), ha="center", va="center", fontsize=8)
        plt.colorbar(_sc, label="measured - asked, mm"); plt.gca().set_aspect("equal")
        plt.xlabel("<- left      right ->  (mm)"); plt.ylabel("near  ->  far (mm)"); plt.title(f"jaws at {_h:g} mm: height error"); plt.tight_layout(); plt.show()'''))

sec("2. Find the mat again", "Powers the arm up into `START_POSE` if it is limp (hold it near there when asked), then looks "
    "at the mat from six poses spread over it and works out where it lies: its shift and turn from where "
    "`PLAYMAT_NEAR_EDGE_MM` puts it. The camera mount and the joint zeros are held. Beyond `MAT_SHIFT_MM` or "
    "`MAT_TURN_DEG` the found place is used for every target from here on.",
    "**REQUIRED** every session, and again whenever the mat may have been bumped (a run that stops with \"the mat appears "
    "... from where it was\" asks for it). No piece needs to be moved.",
    "one line per pose with the tags read, then the shift and turn, and a picture with the tags outlined.",
    "\"tags were read from only N poses\": light, flatness, `BOARD_THICKNESS_MM`. A shift of several mm with a mat that has "
    "not moved is the arm model's own error at these poses (the mat's taping and the arm's errors cannot be told apart "
    "from the mat alone): the found place is then the one that makes the arm right on the mat. \"THAT IS FAR\": tape the "
    "mat back or correct `PLAYMAT_NEAR_EDGE_MM`.")
C.append(code('''# ===================== 2. Find the mat again (REQUIRED every session) =====================
follow.stop_all()
S.camera_on()
S.go(START_POSE)                                  # joints that are off start here: asks you to hold the arm
if not SIM:
    S.lk.cmd("SHAPE * 0")
sim_pieces(PIECE_SQUARE)
MAT = PP.refind_mat(shift_mm=MAT_SHIFT_MM, turn_deg=MAT_TURN_DEG, show=lambda f, r, n: vision.show_inline(meter.draw(f, r), 480))
print(PP.mat_text())
_f, _res = PP.frame_pose()
vision.show_inline(meter.draw(_f, _res), 640)'''))

sec("3. Gripper calibration on a piece", "With one piece standing on `PIECE_SQUARE`, the arm looks at it, comes down "
    "over it with the jaws open, and closes them 10 µs at a time; after each step it lifts 25 mm and looks whether the "
    "piece came along. The first pulse that lifts it is the contact pulse; hold = contact + `HOLD_MARGIN_US`. It then "
    "records how the piece sits in the jaws, swings the base 20° each way and looks again (slip), sets the piece down, "
    "and opens 10 µs at a time until the piece stays behind when the jaws lift (release). Saved to `GRIP_FILE`, which "
    "0.2 loads from then on.",
    "**ONCE** per gripper and piece type, after section 4 has sampled the piece's color (again after the rubber pads or the gripper servo change); required when "
    "`GRIP_HOLD_US` in 0.1 is None, otherwise a check of the pulse set there. One piece "
    "on `PIECE_SQUARE`, nothing on the squares around it. About 5 minutes; the arm moves on its own.",
    "one line per pulse tried, then contact, hold and release pulses, where the piece sat in the jaws (mm along and "
    "across the gripper from the aim point), how far it slipped in the shake, and whether it stands where it was.",
    "\"did not lift the piece up to ...\": the jaws close on nothing (is the piece on the square, is `GRIPPER`'s "
    "`piece_behind_tip_mm` right?) or the pads slip (clean them). \"jaw sizes ... are estimates\": set `measured=True` in "
    "`GRIPPER` once its numbers are this gripper's.",
    extra="""**What to measure on the gripper** (calipers, edge to edge), for `GRIPPER` in 0.1:

| `GRIPPER` entry | Measure |
| --- | --- |
| `stack_mm` | top of the upper finger plate to the bottom of the lower one, at the tip |
| `screw_below_mm` | top of the upper plate to the bottom of the screw head at the tip, minus `stack_mm` |
| `pad_len_mm` | the rubber pad along the inner edge |
| `tip_width_mm` | rubber face to the tip's outer edge |
| `gaps_mm` | gap between the two rubber faces with no piece, at two or three gripper pulses, jaws pushed apart |
| `play_mm` | how much narrower that gap is with the jaws pushed together |

Set the gripper from here with `S.go(START_POSE, grip_us=1400)`, or in the Serial Monitor with `LIM 5 1124 1920` and
`TC 5 1400` (`ON 5 1150` first if the channel is off).""")
C.append(code('''# ===================== 3. Gripper calibration on a piece (REQUIRED once) =====================
follow.stop_all()
if COLOR is None or not COLOR_OWN:
    raise RuntimeError("the piece's own color has not been sampled yet: run section 4 first, then this cell")
need_clearance("the gripper calibration")
S.camera_on(); S.arm_on()
sim_pieces(PIECE_SQUARE)
if PP.grip.get("hold") is None:
    PP.grip["hold"] = robot.GRIP_HOLD_US          # only a starting value: the search below replaces it
PP.stop_at_grasp = STOP_AT_GRASP

PP.recheck_mm = GRIP_RECHECK_MM
GRIPCAL = PP.calibrate_grip(PIECE_SQUARE, path=None if SIM else GRIP_FILE)
GRIP = dict(hold=GRIPCAL["hold_us"], release=GRIPCAL.get("release_used_us"))
print(f"contact {GRIPCAL['contact_us']:.0f} us, hold {GRIPCAL['hold_us']:.0f} us, lets go at {GRIPCAL['release_us']} us "
      f"(release used: {GRIPCAL.get('release_used_us')})")
print(f"the piece sat {GRIPCAL['in_hand_reference_mm'][0]:+.1f} mm along and {GRIPCAL['in_hand_reference_mm'][1]:+.1f} mm across "
      f"the gripper from the aim point; slip in the shake: {GRIPCAL['shake_slip_mm']}; still standing: {GRIPCAL['still_standing']}")
print("jaw model said contact at", round(JAW.us_for_gap(25.0)), "us" + ("" if SIM else f"; saved {GRIP_FILE}"))
vision.show_inline(PP.last_view, 640)'''))

sec("D1. Jaw closing study", "Diagnostic. With one piece standing on `PIECE_SQUARE`, the jaws come down wide open to grip "
    "height and close `CLOSE_STEP_US` at a time, stopping short of touching; nothing is lifted. At each step the camera "
    "reads the two tape marks on the jaw tips and the piece's edges: how far each pad is from the piece, whether the piece "
    "is in the middle, and whether it has been pushed. At the end: how fast each jaw comes in and how far the middle "
    "between them drifts while closing.",
    "**OPTIONAL**, when grasps push the piece. Needs the tape marks on both jaw tips and section 4's color. About 2 minutes.",
    "one line per pulse, then the two jaws' travel per 100 µs, the drift of their middle, and where the piece is afterwards. "
    "The pictures are `closing_<pulse>.jpg` in the run's `frames` folder.",
    "\"marks not seen\": a tape mark is outside the picture or its color is not found (blue tape, upper face of each tip).")
C.append(code('''# ===================== D1. Jaw closing study (OPTIONAL) =====================
follow.stop_all()
need_clearance("the closing study")
S.camera_on(); S.arm_on()
sim_pieces(PIECE_SQUARE)
CLOSING = PP.closing_study(PIECE_SQUARE, step_us=CLOSE_STEP_US)
if "middle_right_mm" in CLOSING:
    print(f"-> JAW_MIDDLE_RIGHT_MM = {JAW_MIDDLE_RIGHT_MM + CLOSING['middle_right_mm']:+.1f}   (it was {JAW_MIDDLE_RIGHT_MM:+.1f} in this run)")
vision.show_inline(PP.last_view, 640)'''))

sec("D2. Roll sweep near the mat", "Diagnostic. With **no piece** on `PIECE_SQUARE`, the open jaws are held `ROLL_SWEEP_MM` "
    "above the mat there and the gripper is turned about its own axis through `ROLL_TRIMS`. At each trim the tags tell how "
    "much higher one jaw tip is than the other, and the arm waits for you to look at the tips against the mat.",
    "**OPTIONAL**, to choose `ROLL_TRIM_DEG`. About 1 minute.",
    "one line per trim, then the trim at which the tips are level by the tags. Put the one that looks level into "
    "`ROLL_TRIM_DEG` (0.1 or `my_settings.py`) and run 0.1 and 0.2 again.",
    "a trim is \"outside the roll's pulse limits\": the robot file has roll 0 deg at its lowest pulse (500 us); set `ROLL_MIN_US` (0.1) lower to try pulses below it.")
C.append(code('''# ===================== D2. Roll sweep near the mat (OPTIONAL) =====================
follow.stop_all()
need_clearance("the roll sweep")
S.camera_on(); S.arm_on()
ROLLS = PP.roll_sweep(PIECE_SQUARE, trims=ROLL_TRIMS, h_mm=ROLL_SWEEP_MM)
S.go(START_POSE)'''))

sec("4. Piece vision", "Samples the piece's color with the gripper camera, hands-free: the lens is aimed at the piece on "
    "`PIECE_SQUARE` from three distances and the whole piece is sampled each time, where the mat's tags put a piece standing on that square. Then it measures the piece's "
    "position from the mat's tags and prints how far that is from the printed square's center.",
    "**REQUIRED** once per room and light, before section 3 (skipped when `profiles/` has this `OBJECT` and `ROOM`; `COLOR_FROM`'s "
    "profile is not enough: another object of the same plastic is lit differently; "
    "`REDO_COLOR = True` samples again). Put the piece on `PIECE_SQUARE` by hand, centered on the square as well as you can.",
    "the samples, the saved profile, a picture with the fitted outline in green, and the measured position against the "
    "square's center. Centered by eye, expect 1 to 2 mm; the measurement itself is good to about 0.5 mm.",
    "\"no blob of the piece's color\": sample again in this light. An outline that does not sit on the piece: check the "
    "lens file and `BOARD_THICKNESS_MM`.")
C.append(code('''# ===================== 4. Piece vision (REQUIRED once per room and light) =====================
follow.stop_all()
S.camera_on(); S.arm_on()
sim_pieces(PIECE_SQUARE)
if COLOR is None or not COLOR_OWN or (REDO_COLOR and not SIM):
    _model, _shots = PP.sample_color(PIECE_SQUARE, OBJECT)
    if _model is None:
        raise RuntimeError("no color sample was taken: is the piece on PIECE_SQUARE and lit?")
    COLOR = _model; PP.color = COLOR; COLOR_OWN = True
    vision.show_inline(colorcal.coverage(COLOR, _shots), 960)
    PROFILE, _path = colorcal.save_profile(COLOR, OBJECT, ROOM, CAMERA, 25.0)
    print(f"{COLOR}\\nsaved: {_path}")
else:
    print("using the color in hand:", COLOR)
_m = PP.look(PIECE_SQUARE, name="vision_check")
vision.show_inline(PP.last_view, 640)
if _m["found"]:
    _d = np.array(_m["XY"]) - spec.square_center(PIECE_SQUARE)
    print(f"piece at X {_m['XY'][0]:+.1f}, Y {_m['XY'][1]:+.1f} mm on the mat: {_d[0]:+.1f} mm (far), {_d[1]:+.1f} mm (left) from the center "
          f"of square {PIECE_SQUARE}; outline fit {_m['rms_px']:.1f} px, {_m['n_tags']} tags, standing: {_m['standing']}")
else:
    print("piece not found:", _m["why"])'''))

sec("5. One pick and place", "One whole move with every number: look at the piece on `PIECE_SQUARE`, pick it, look at it "
    "in the jaws, carry it to `MOVE_TO`, release it, step back and measure.",
    "after sections 2 to 4. One piece on `PIECE_SQUARE`.",
    "the pitches used, the correction from the tags, the jaws' height above the mat at the grip, where the piece sat in "
    "the jaws, and where it stands against the target (total, along the reach, across it).",
    "\"grasp failed\": the pick's own picture (in the log folder's `frames/`) shows where the jaws closed. "
    "\"refused: jaws ... above the mat's face\": the jaw sizes in `GRIPPER`, or `GRASP_ABOVE_MM`.")
C.append(code('''# ===================== 5. One pick and place =====================
ready("a pick")
sim_pieces(PIECE_SQUARE)
_r = PP.move(PIECE_SQUARE, MOVE_TO, label="single")
_p, _q = _r["pick"], _r["place"]
print(f"pick at pitch {_p['phi']:+.0f} deg, pads {_p['grasp_h_mm']:.1f} mm up the piece, jaws {_p['jaws_above_surface_mm']:.1f} mm above the mat; "
      f"correction {np.round(_p.get('correction_mm') or [0, 0, 0], 1).tolist()} mm ({_p.get('correction', 'none')})")
print(f"in the jaws: {_p['in_hand']['off_mm'][0]:+.1f} mm along, {_p['in_hand']['off_mm'][1]:+.1f} mm across; slipped on the way {np.round(_q['slip_mm'], 1).tolist()}")
print(f"released at pitch {_q['phi']:+.0f} deg (tilt {_q['tilt_deg']:+.0f}); stands {_r['error_mm']:.1f} mm from the center of {MOVE_TO}: "
      f"{_r['along_mm']:+.1f} along the reach, {_r['across_mm']:+.1f} across; {_r['seconds']:.0f} s")
vision.show_inline(PP.last_view, 640)'''))

sec("6. Tour", "One piece visits every dark square, one diagonal step at a time (squares 5, 1, 6, 2, ... row pair by row "
    "pair), then any `TOUR_SLOTS`. Each move is a full look, pick, carry, release, step back and measure. Runs in the "
    "background: **Start**, **Pause** / **Resume**, **Stop**. It stops by itself on a grasp that fails twice, a piece "
    "lost from the jaws or toppled, an error over `ERROR_LIMIT_MM`, or the mat jumping.",
    "after sections 2 to 4. **Put the piece on square 5** (the far row's neighbour on your left), nothing else on the board. "
    "Run the cell, then press Start. `TOUR_RESUME` goes on from an earlier log folder.",
    "one line per move with the error, the picture of the last measurement, and at the end the reason it stopped. "
    "Section 9 shows the tables and the map.",
    "a stop for the mat: section 2, then Start again. A stop for a failed grasp: put the piece back on the square the "
    "move started from, then Start again.")
C.append(code('''# ===================== 6. Tour =====================
ready("the tour")
_path = pickplace.TOUR[pickplace.TOUR.index(TOUR_START):] if TOUR_START else pickplace.TOUR
sim_pieces(_path[0])
_jobs = pickplace.tour_jobs(slots=TOUR_SLOTS, path=_path)
_done = len([r for r in pickplace.load_records(TOUR_RESUME) if r.get("label") in ("tour", "slot") and r.get("outcome") == "ok"]) if TOUR_RESUME else 0
print(f"{len(_jobs)} moves" + (f", going on after {_done} done in {TOUR_RESUME}: the piece must stand on {_jobs[_done]['a']}" if _done else
                              f": the piece must stand on square {_path[0]}"))
RUN["tour"] = pickplace.Runner(PP, _jobs, "tour", done=_done).show()'''))

sec("7. Carry distance and tilt", "Longer moves from the near row: up `CARRY_ROWS` rows and back, straight (with whatever "
    "pitch change that needs), with set-downs every k rows (`CARRY_SET_DOWN`), and, where the two ends share a pitch, once "
    "with that one pitch. Then pitch changes on one square: picked at one pitch and released on the same square at "
    "another (`PITCH_DELTAS`). Same background controls as the tour.",
    "after section 6. **Put the piece on square 30** (near row), nothing else on the board; for the pitch part the "
    "runner carries it to `PITCH_SQUARE` itself.",
    "one line per move; section 9 groups the errors by kind of move and by tilt.",
    "a piece that topples stops the run: stand it back on the square the move was going to and Start again.")
C.append(code('''# ===================== 7. Carry distance and tilt =====================
ready("the carry study")
sim_pieces(30)
_jobs = pickplace.carry_jobs(PP, CARRY_ROWS, CARRY_SET_DOWN, REPS)
_jobs += [dict(a=30, b=PITCH_SQUARE, label="to the pitch square")] + pickplace.pitch_jobs(PP, PITCH_SQUARE, PITCH_DELTAS, REPS)
print(f"{len(_jobs)} moves: the piece must stand on square 30")
RUN["carry"] = pickplace.Runner(PP, _jobs, "carry").show()'''))

sec("8. King", "Two stacked pieces (the upper one only sits on the lower one's cone) are carried from the first of "
    "`KING_SQUARES` to the second and back, once per grip in `KING_GRIPS`: `\"lower\"` grips the lower piece's band, "
    "`\"seam\"` grips across the two. After each move the camera checks that it is still a king. Then the stack is taken "
    "apart by hand and the arm makes a king itself: it places one piece on the other (set `MAKE_KING = True` below).",
    "after section 6. **Stack the two pieces on the first of `KING_SQUARES`**. For making a king: one piece on each of "
    "`KING_SQUARES`.",
    "per move: the error and whether the stack is still a king.",
    "\"not seated\": the upper piece came off; look at the pictures of that move. The stacking study expects about 38 % "
    "of kings to seat at the first try with 5 mm of placement error, so making a king by the arm model alone will often fail: "
    "try `PLACE_CORRECT = \\\"tags\\\"`.")
C.append(code('''# ===================== 8. King =====================
MAKE_KING = False                 # False: carry a king you stacked; True: one piece on each square, the arm stacks them
ready("the king moves")
_a, _b = KING_SQUARES
if MAKE_KING:
    sim_pieces(_a, _b)
    _jobs = [dict(a=_a, b=_b, on_level=1, label="make a king")]
else:
    sim_pieces(_a, king=_a)
    _jobs = []
    for _g in KING_GRIPS:
        _jobs += [dict(a=_a, b=_b, kind="king", grip=_g, label=f"king {_g}"), dict(a=_b, b=_a, kind="king", grip=_g, label=f"king {_g}")] * REPS
print(f"{len(_jobs)} moves")
RUN["king"] = pickplace.Runner(PP, _jobs, "king").show()'''))

sec("M. Magnet pick and place", "With the magnet hanger on (`MAGNET = True`): M1 one move from `PIECE_SQUARE` to "
    "`MOVE_TO` with the board check, M2 the magnet's lean (the leads push it off plumb, more at far reach), M3 the quick "
    "tour (the 11 hardest moves), M4 the whole tour (every square and usable slot, about 37 min). The guide: "
    "`studies/magnet-pickup/docs/pick-and-place.md`.",
    "after sections R and 2 (and 4 for a colored piece; grey pieces: `PIECE_FINDER = \"mat\"`). servo_bridge 0.6. One piece on "
    "`PIECE_SQUARE`, nothing else on the mat.",
    "M1: the pitches, the correction from the tags, where the piece stands, the board check (empty list = as expected). "
    "M2: the lean table to put in `MAGNET_LEAN`. M3/M4: a panel with Start, Pause and Stop.",
    "\"no gripper pitch puts the magnet over ...\": out of reach with the hanger as set. \"the piece is still on ...\": the "
    "magnet did not take it (cup, power, the screw). \"magnet cooling\": the heat limit, it waits by itself.")
C.append(code('''# ===================== M0. Magnet: single or king? =====================
ready("a magnet look", magnet=True)
setup(RECOGNIZE)
sim_pieces(*[s for s, n in RECOGNIZE.items()], king=next((s for s, n in RECOGNIZE.items() if n == 2), None))
MP = make_mp()
_ok = 0
for _sq, _n in RECOGNIZE.items():
    _r = MP.recognize(_sq)
    _want = {1: "single", 2: "king"}[_n]
    _ok += _r["kind"] == _want
    print(f"square {_sq}: put {_want}, seen {_r['kind']:7s} (fit king {_r.get('king_rms_px', float('nan')):.1f} px, "
          f"single {_r.get('single_rms_px', float('nan')):.1f} px; {_r.get('n_tags')} tags) {'ok' if _r['kind'] == _want else 'WRONG'}"
          + (f"  [{_r['why']}]" if _r.get("why") else ""))
    if _r.get("sweep_deg"):
        print(f"   (seen with the base turned {_r['sweep_deg']:+.0f} deg)")
print(f"{_ok} of {len(RECOGNIZE)} right; pictures in {LOG_DIR}/frames (recognize_*)")'''))
C.append(code('''# ===================== M6. Magnet: aim check (by eye) =====================
ready("a magnet aim check", magnet=True)
setup({}, note=f"It asks for one piece at a time on {', '.join(map(str, AIM_SQUARES))}: move it there when asked.")
MP = make_mp()
_ask = (lambda s: "" if "Enter" in s and "press" in s else "0 0") if SIM else input
_rows, _trim = MP.aim_check(AIM_SQUARES, ask=_ask)
for _r in _rows:
    print(f"square {_r['square']}: cup {_r['far_mm']:+.0f} toward the far edge, {_r['left_mm']:+.0f} to the left "
          f"(out along the reach {_r['out_mm']:+.1f}, arm's left {_r['arm_left_mm']:+.1f}; reach {_r['reach_mm']:.0f} mm)")
print(f"MAGNET_TRIM = {_trim}   <- put this line in my_settings.py; in use from now on (run make_mp again)")
MAGNET_TRIM = _trim'''))
C.append(code('''# ===================== M1. Magnet: one move =====================
ready("a magnet move", magnet=True)
setup({PIECE_SQUARE: 1}, [MOVE_TO])
sim_pieces(PIECE_SQUARE)
MP = make_mp()
MP.set_board({PIECE_SQUARE: 1})
_v, _where, _unseen = MP.board_views()
print(f"board check: {len(_v)} views; not seen from any: {_unseen or 'none'}")
_r = MP.move(PIECE_SQUARE, MOVE_TO, label="magnet single")
print(f"pick at pitch {_r['pick']['phi']:+.0f}, place at {_r['phi']:+.0f}; correction {np.round(_r['corr'], 1).tolist()} mm; "
      f"stands {_r['error_mm']:.1f} mm from the center of {MOVE_TO}" if _r.get("error_mm") is not None else "placed (not measured)")
print("board check after the move:", _r.get("check"))'''))
C.append(code('''# ===================== M1K. Magnet: make a king, carry it, take it apart =====================
ready("a magnet move", magnet=True)
_a, _b, _c = KING_CYCLE
setup({_a: 1, _b: 1}, [_c])
sim_pieces(_a, _b)
MP = make_mp()
MP.set_board({_a: 1, _b: 1})
for _what, _args, _kw in ((f"stack {_a} onto {_b}", (_a, _b), dict(on_level=1)),
                          (f"carry the king {_b} -> {_c}", (_b, _c), dict(checkers=2)),
                          (f"carry the king back {_c} -> {_b}", (_c, _b), dict(checkers=2))):
    _r = MP.move(*_args, label=_what, **_kw)
    _e = _r.get("error_mm")
    print(f"{_what}: pitch {_r['pick']['phi']:+.0f}/{_r['phi']:+.0f}, " + ("not measured" if _e is None else f"stands {_e:.1f} mm off")
          + (f", board check {_r.get('check') or 'as expected'}" if MP.check_moves else ", not checked (MAGNET_CHECK = False): look at it"))
for _sq in ((_a, _b, _c) if MP.check_moves else ()):
    _r = MP.recognize(_sq); print(f"now on {_sq}: {_r['kind']}")
print(f"take the king on {_b} apart by hand before the next run")'''))
C.append(code('''# ===================== M2. Magnet: its lean =====================
ready("a magnet move", magnet=True)
if MP is None:
    MP = make_mp(); MP.set_board({MOVE_TO: 1})
_home = next(iter(MP.board or {MOVE_TO: 1}))
setup({_home: 1}, [1, 4, 2, 13, 29, 32])
_keep, MP.check_moves = MP.check_moves, False          # the fine look after each place measures the offset
MP.records.clear()
for _sq in (1, 4, 2, 13, 29, 32):
    MP.move(_home, _sq); MP.move(_sq, _home)
MP.check_moves = _keep
_lean = MP.fit_lean()
print("MAGNET_LEAN =", _lean, " <- put this line in my_settings.py; it is in use from now on")
MP.tool.lean = _lean'''))
C.append(code('''# ===================== M3. Magnet: quick tour =====================
ready("a magnet move", magnet=True)
if MP is None:
    MP = make_mp(); MP.set_board({MOVE_TO: 1})
_home = next(iter(MP.board))
setup({_home: 1}, [q for q in MP.QUICK if q != _home])
RUN["magnet"] = pickplace.Runner(MP, MP.tour_jobs(_home, quick=True), name="magnet quick tour",
                                 step=lambda pp, j: pp.run_job(j), unit="moves")
RUN["magnet"].show()'''))
C.append(code('''# ===================== M4. Magnet: whole tour =====================
ready("a magnet move", magnet=True)
_home = next(iter(MP.board))
setup({_home: 1}, note="Every other square and usable slot is visited: all clear.")
RUN["magnet_all"] = pickplace.Runner(MP, MP.tour_jobs(_home), name="magnet tour", step=lambda pp, j: pp.run_job(j),
                                     unit="moves")
RUN["magnet_all"].show()'''))
C.append(code('''# ===================== M5. Magnet: a king through the hardest places =====================
ready("a magnet move", magnet=True)
MP = make_mp()
_home = KING_CYCLE[1]
setup({_home: 2}, [q for q in MP.QUICK if q != _home])
sim_pieces(_home, king=_home)
MP.set_board({_home: 2})
RUN["magnet_king"] = pickplace.Runner(MP, MP.tour_jobs(_home, quick=True, checkers=2), name="magnet king tour",
                                      step=lambda pp, j: pp.run_job(j), unit="moves")
RUN["magnet_king"].show()'''))

C.append(code('''# ===================== M7. Magnet: the full set, every square read =====================
ready("a magnet survey", magnet=True)
setup(SURVEY)
MP = make_mp()
if SIM:
    sim_pieces(*[q for q, n in SURVEY.items()], king=next((q for q, n in SURVEY.items() if n == 2), None))
_rows, _ok = MP.survey(SURVEY)
for _sq, _want, _got, _how, _sh in _rows:
    print(f"square {_sq:2d}: put {_want:7s} seen {_got:7s} ({_how}; shares {_sh}) {'ok' if _got == _want else 'WRONG'}")
print(f"{_ok} of 32 right; pictures in {LOG_DIR}/frames (survey_*, recognize_*)")'''))

sec("9. Results", "Tables of every move made in this session: by kind of move and by tilt at release, with the mean and "
    "worst placement error; a map of the board with an arrow from each target to where the piece stood; error against "
    "tilt; and the worst moves with the names of their pictures.",
    "any time; again after more moves.", "the tables and two plots. Everything is also in the log folder: `session.json`, "
    "`moves.jsonl` (one line per look, pick, place and move) and `frames/`.")
C.append(code('''# ===================== 9. Results =====================
_recs = PP.records
print(pickplace.summary_text(_recs))
print()
print("by tilt at release:")
print(pickplace.summary_text(_recs, "tilt"))
_ok = [r for r in _recs if r.get("error_mm") is not None]
if _ok:
    pickplace.error_map(_ok, spec); plt.show()
    plt.figure(figsize=(5, 3)); plt.plot([abs(r["tilt_deg"]) for r in _ok], [r["error_mm"] for r in _ok], "o")
    plt.xlabel("tilt at release, deg"); plt.ylabel("placement error, mm"); plt.grid(alpha=.3); plt.tight_layout(); plt.show()
    print("worst moves:")
    for r in sorted(_ok, key=lambda r: -r["error_mm"])[:5]:
        print(f"  {r['from']} -> {r['to']} ({r['label']}): {r['error_mm']:.1f} mm, tilt {r['tilt_deg']:+.0f} deg, picture {r['place']['measured']['picture']}")
for r in [r for r in _recs if r.get("outcome") != "ok"]:
    print(f"not ok: {r['from']} -> {r['to']} ({r.get('label', '')}): {r['outcome']}")
print("log folder:", LOG_DIR)'''))

sec("R. Camera direction from the play mat", "As `ball_follow` section R2: the arm visits the game's poses over the mat "
    "and fits the camera's direction on the gripper (its position stays as the mount has it). `MAT_FIT = \"check\"` "
    "reports only; `\"camera\"` puts the result in use and saves it to `results/follow_calibration_tilt<N>.json`, "
    "which 0.2 loads from then on. `\"camera+zeros\"` also fits the base, shoulder, elbow and wrist zeros, with the mat "
    "held exactly where 0.1 puts it (`PLAYMAT_NEAR_EDGE_MM`, square to the base): check that with a ruler first.",
    "**ONCE** per bracket with `\"camera+zeros\"` (until `results/follow_calibration_tilt<N>.json` exists, 0.2 uses the "
    "drawing's camera and no joint zeros, and section 2's fit is 10 mm or worse); again when the camera was touched or the bracket changed, or when section 2 finds the mat several mm away "
    "although it has not moved. Take the pieces off the mat. About 4 minutes.",
    "the fit, the camera's direction before and after, and the grasp-point error the game would see with each.",
    "a residual over 5 mm, or the axis moving more than 5°: not used.")
C.append(code('''# ===================== R. Camera direction from the play mat (OPTIONAL) =====================
follow.stop_all()
if SIM:
    print("not on the simulator (tests/test_armprec.py runs this fit on a simulated mat)")
else:
    need_clearance("section R")
    S.camera_on(); S.arm_on(); S.lk.cmd("SHAPE * 0")
    _pose_fn = lambda: playmat.game_poses(spec, BOARD_THICKNESS_MM, mount, n=KINECAL_POSES, intr=intr, envelope=S.envelope, **(CAL_POSES if MAGNET else {}))
    _poses, _found, _res, _frame = trials.find_board(S, meter, tuple(spec.board_center_in_base()), mount, n_poses=KINECAL_POSES, pose_fn=_pose_fn)
    if _found is None:
        raise RuntimeError("play mat not found from any search pose")
    _samples, _visits = trials.collect_kinecal(S.lk, S.cam, meter, _poses, frames=8, sleep=S.sleep)
    _names = [v.pose for v in _visits]
    json.dump({"names": _names, "pulses": [s[0] for s in _samples], "T_cam_board": [np.asarray(s[1]).tolist() for s in _samples]},
              open(os.path.join(LOG_DIR, "mat_fit_samples.json"), "w"))
    _cal = playmat.fit_camera(_samples, spec, BOARD_THICKNESS_MM, mount, OFFSETS, zeros=(MAT_FIT == "camera+zeros"))
    print(_cal.report())
    print(playmat.direction_text(mount, _cal.T_5_cam))
    if MAT_FIT != "camera+zeros":
        print(playmat.placement_text(spec, BOARD_THICKNESS_MM, _cal.T_0_board))
    print("\\nwith the camera in use now:\\n" + playmat.errors_text(playmat.game_errors(_samples, _names, spec, BOARD_THICKNESS_MM, mount.T_5c(), OFFSETS)))
    print("\\nwith the fitted one:\\n" + playmat.errors_text(playmat.game_errors(_samples, _names, spec, BOARD_THICKNESS_MM, _cal.T_5_cam, _cal.offsets_deg)))
    _moved = np.degrees(np.arccos(np.clip(mount.R_5c()[:, 2] @ _cal.T_5_cam[:3, 2], -1, 1)))
    if MAT_FIT == "check":
        print('MAT_FIT = "check": nothing changed')
    elif _cal.rms_mm > 7.0 or _moved > 5.0:          # 7 mm: the arm's play alone leaves 4-6 mm (2026-12-08)
        print(f"residual {_cal.rms_mm:.1f} mm, axis moved {_moved:.1f} deg: NOT used")
    else:
        mount = _cal.mount(f_px, CAMERA["width"])
        OFFSETS = [float(v) for v in _cal.offsets_deg] if (MAT_FIT == "camera+zeros" or OFFSETS) else None
        json.dump({"robot": robot.ROBOT_NAME, "tilt_deg": CAMERA_TILT_DEG, "when": time.strftime("%Y-%m-%d %H:%M"),
                   "section": "pick_place R", "target": "playmat", "fit": MAT_FIT, "rms_mm": _cal.rms_mm,
                   "mount": mount.to_dict(), "offsets_deg": OFFSETS}, open(CAL_FILE, "w"), indent=1, default=float)
        _records = PP.records
        PP = make_pp(); PP.records = _records
        print(f"in use and saved to {CAL_FILE}; run section 2 again")
    S.go(START_POSE)'''))

sec("10. Finish", "Stops any run, opens the jaws if they hold nothing, parks the arm in `START_POSE`, then leaves it holding "
    "(`FINISH = \"hold\"`) or lets it go limp (`\"limp\"`: asks you to hold it), and releases the port and the camera.",
    "**REQUIRED** at the end. If the jaws still hold a piece, take it out when asked.")
C.append(code('''# ===================== 10. Finish (REQUIRED) =====================
follow.stop_all()
if PP.held is not None:
    print("the jaws still hold a piece: it stays gripped. Take it, then run S.go(START_POSE, grip_us=robot.GRIP_OPEN_US)")
    S.go(START_POSE, grip_us=PP.grip["hold"])
else:
    S.go(START_POSE, grip_us=robot.GRIP_OPEN_US)
print(pickplace.summary_text(PP.records).splitlines()[-1])
S.close(limp=(FINISH == "limp"))'''))

nb.cells = C
nb.metadata["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
nbf.write(nb, sys.argv[1])
print(len(C), "cells")
