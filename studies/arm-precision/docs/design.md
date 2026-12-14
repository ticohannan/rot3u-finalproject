# DD-PREC: arm precision study

**Version:** 0.9.23
**Status:** PROPOSED. Stage 0 and Stage 1 run on hardware once (2026-11-22, `runs/2026-11-22_elp`); calibration open
**Updated:** 2026-12-07
**Applies to:** `studies/arm-precision` (`armprec` 0.9.23, vendored `rot3u_demo4` 0.3.5, `firmware/servo_bridge` v0.3)

## 1. Purpose

How exactly can a ROT3U arm with MG996R servos put its gripper somewhere, and how does that change as more
joints take part in camera tracking? The numbers decide what the final project (a checkers-playing arm with
stackable pieces) can promise: square size, piece size, whether every move needs a camera correction just
before contact. The measuring instrument is the gripper camera itself, looking at a printed AprilTag board
on the table (no second camera needed).

## 2. Plan

| Stage | Joints in the tracking loop | New controlled quantity | Questions the stage answers |
| --- | --- | --- | --- |
| 0 | (instrument) | | Camera intrinsics; camera pose from the board to < 0.5 mm; camera mount and board place from many poses; shoulder and elbow offsets |
| 1 | base, wrist pitch (Robot Demo 4 as recorded) | block centered | Per joint: dead band, backlash, stick-slip, gain, wobble, settling. Repeatability and direction effect at the grasp point over the board area. Tracking: time to center, final error in px and mm |
| 2 | + shoulder | distance to the block (its size in the picture; target set by a snapshot or a slider) | The same for the shoulder, the most heavily loaded joint (sag against reach) |
| 3 | + elbow | gripper pitch (level, or pointing down at the table) from the model, checked against the board | Redundancy: base and wrist fast and fine, shoulder and elbow slow; null-space return to mid-range |
| 4 | + wrist roll | jaws turned to the block's edges (the edge detector's angle) | Roll repeatability; whether jaw orientation matters for neighbors on the board |
| 5 | all | approach along the gripper axis to contact | Error at contact: bias (removable by calibration), scatter (repeatability), direction effect, map over the board; model only against a camera correction before contact |

**Pass test for stages 1 to 4:** 20 block placements, at least 95% end centered without hunting and with no
joint at a limit; settling under about 2 s; session log saved; the stage's per-joint measurements repeated
for the new joint.

The placement error measured in stage 5 is the input the stackable-pieces study (`studies/stackable-pieces`,
"placement-error stack rate") needs to say how reliably a piece stacks.

## 3. Requirements (Stage 0 and the statistics)

| ID | Requirement |
| --- | --- |
| PR-1 | Camera intrinsics: from 8 or more views of the AprilTag board taken by the arm itself, at several wrist rolls (`intrinsics.board_view_set`, `board_views`, `calibrate_from_board`; k3 held at 0), or from 10 or more views of a hand-held printed chessboard (`intrinsics.calibrate`, live `Collector`) with the arm in `level_view`. Focal lengths, principal point, distortion, RMS reprojection error, per-view errors. Saved as JSON with the image size it holds for. A nominal model (f guess, no distortion) is used until then |
| PR-2 | Printable targets: an AprilTag 36h11 grid (default 5 × 6 tags of 30 mm, 8 mm gaps, ids 100–129, clear of the corner tags 0–3 of `tools/apriltag-checkerboard`: 182 × 220 mm on letter paper) and a chessboard (9 × 6 inner corners, 25 mm), each with a 100 mm scale bar or square size to check the print. `BoardSpec.scaled(measured_mm)` corrects the board for the printer's scale |
| PR-3 | Camera pose from one frame (`PoseMeter.measure`): detect tags (OpenCV ArucoDetector, subpixel corners), match to the board, `solvePnP` (IPPE) refined by Levenberg-Marquardt; refuse fewer than 4 tags; report tags seen and RMS reprojection error. `trials.measure` averages n frames and reports the frame-to-frame scatter |
| PR-4 | Camera mount and board place (`kinecal.fit`): from poses (pulses, T_cam_board), solve T_5_cam and T_0_board by Gauss-Newton on the board's corners in the base frame. Pulses are taken as the PCA9685 outputs them (4.89 µs steps). Report residual RMS and worst, per pose |
| PR-5 | Optional joint offsets in the same fit: shoulder and elbow only. A base offset cannot be told from a turn of the board about the base axis, and a wrist-pitch or roll offset cannot be told from the mount; both are left out and the design says why (§4) |
| PR-6 | Measurement poses from inverse kinematics (`ik.solve`): grasp point and gripper pitch to joint angles with the loaded `robot_config.h`, elbow up, inside each joint's range less a margin (roll exempt: 0 is its limit). `ik.board_view_poses` keeps the poses whose camera (nominal mount) has the board's center in the middle 60% of the picture at 140–450 mm, and picks up to n spread out in joint space |
| PR-7 | Repeatability runs (`trials.repeatability`): each visit moves to the pose offset by ± approach_us per joint (named direction patterns), then to the pose, waits, measures; visits are logged as JSON lines as they happen |
| PR-8 | Statistics (`trials.summarize`) at the grasp point in board coordinates: RMS, 95th percentile and worst distance from the mean; largest gap between arrival-direction means (hysteresis); scatter within one direction; RMS rotation; mean frame noise; with a kinematic calibration, the mean's distance from the calibrated model (accuracy) |
| PR-9 | Simulation for every requirement above: a simulated gripper camera (`simcam.SimBoardCamera`) renders the board from the simulated arm's true joint positions (`rot3u_demo4.sim`, with servo dead band, backlash and wobble), a hidden true mount and hidden joint offsets |
| PR-10 | The notebook `notebooks/precision_stage0.ipynb` runs Stage 0 and a first Stage 1 repeatability run end to end on the arm, or on the simulator with `PORT = "SIM"`. Everything specific to one arm and camera is in its settings cell: robot file, camera (index, size, rotate/flip), rough mount, board, extra poses |
| PR-11 | A session (`session.Session`) owns the camera and the serial link. The camera is picked by USB id or a part of its name (Windows renumbers cameras; the index only breaks ties), so a laptop's built-in camera is never taken by mistake: camera and arm on and off any number of times, moves to named poses or joint angles (joints that are off start only after a confirmation that the arm is supported), limp with the same confirmation, status. Named poses come from the robot file: `level_view` (gripper level along theta1 = 0, shoulder, elbow and wrist as far from their limits as possible), Demo 4's `wall` and `table` where reachable, `board` (where the board was found). A button panel gives the same controls. Each stage cell switches on what it needs |
| PR-12 | Finding the board (`trials.find_board`): look from the pose aimed at the rough center; if not in view, look around (base turned, gripper tilted); locate the board with the nominal model (`kinecal.locate_board`) and choose the measurement poses for that place; report how many there are |
| PR-13 | Collision checks (`armprec.safety`): every pose and every move is checked before it starts against boxes around the arm's parts from the CAD (`armprec/data/rot3u_envelope.json`, built by `tools/make_envelope.py`): wrist, gripper and camera at least `margin_mm` (10) from the base (cylinder r 72 mm, 0-100 mm high), from the waist bracket and shoulder servo (checked in the arm's plane, they turn with the waist) and from the upper arm; every part of links 2-5 at least `floor_mm` (5) above the table; jaws taken fully open. Moves are straight in joint space (`robot.goto` makes the channels arrive together) and sampled every 2 deg; a blocked move goes through the via pose (up, turn, down); otherwise it is refused and nothing moves. Generated poses (`ik.board_view_poses`, `intrinsics.board_view_set` at every roll) are filtered the same way; `find_board` warns when too few clear poses see the board. Interrupting a move stops the arm where it is. An arm that already stands under the table clearance (left near the mat when a run stopped) may move up to the via pose, straight or one joint first, on a path where nothing gets lower than it is; targets under the clearance stay refused |
| PR-14 | Calibration checks: `kinecal.fit(board_on_table=True)` fits only the board's x, y and turn (the free fit traded the board's height against the mount and offsets on hardware); `kinecal.angle_check` compares the camera's own rotation between poses with the commanded joint changes, base and pitch separately, with no arm model and no mount |
| PR-15 | Dead bands: `trials.deadband_fit` fits each joint's half dead band (µs) from the repeatability visits through the arm's Jacobian; `trials.repeat_poses` chooses repeatability poses whose approach points are all clear; the notebook writes its raw measurements to `results/<stamp>_raw.json` as they come; `tools/analyze_run.py` re-analyzes a saved run |
| PR-16 | Joint calibration by sweeps (`armprec.cpa`, notebook section 4d), from one placement of the board flat on the table and no measuring: from a pose chosen to see the board (`choose_q0`), each of base, shoulder, elbow and wrist pitch sweeps up to ±12° up and back down with the others still. Per joint: slope against `robot_config.h` from the camera's rotation and, separately, from the path of its position about the axis; full dead band (up against down); the axis line. From the axes: base axis on the board (a ruler check), shoulder height above the table (d1, plus `BOARD_THICKNESS_MM`), r2, r3, and the shoulder's and elbow's true angles (zeros). New US0/USPD (base and wrist keep their angle at the sweep pose) go into use for the session and print as `robot_config.h` lines with LASH filled. Pulses are quantized as the bridge does ((int)(x + 0.5)) |

## 3b. Block following (`armprec.follow`, `armprec.colorcal`, `notebooks/block_follow.ipynb`)

Robot Demo 4 again on the tools of this study: the block is followed with one joint more at a time, and from three
joints on the jaw tips keep a set distance from it. The arm model only steers; the camera closes the loop, so the
model errors measured in this study (6 to 8 mm over the work area) do not limit where the block ends up in the
picture. Sketch: `servo_bridge` v0.3 (v0.1 ran the first Demo 4; the notebook refuses an older sketch).

| ID | Requirement |
| --- | --- |
| FOL-1 | One joint (base): the block's left-right error in the picture is removed; the other joints do not move |
| FOL-2 | Two joints (base, wrist pitch): the block is held at the picture's center (Demo 4) |
| FOL-3 | Three joints (base, shoulder, wrist pitch; or the elbow in place of the shoulder): the jaw tips are held `STANDOFF_MM` short of the block's near face, measured along the gripper, with the block in the middle of the picture (`AIM = "camera"`, the default: 34 mm above the line of the jaws) or on the gripper's axis (`"gripper"`), or between. A block cut off at a picture edge has its center put back where the whole block's would be. Depth from the blob's size and the block's side: Z = f × side / √area; a blob cut off at one pair of picture edges is sized along the other direction |
| FOL-4 | Four joints: the same three goals; the spare freedom pulls toward the start pose's posture; a joint at its limit is left out and the others take over |
| FOL-5 | The arm closes in at no more than `approach_mm_s` (40 mm/s), only when the block is within `approach_px` of its place and fully in view; a nearer raw depth reading is believed at once; it backs away at up to 80 mm/s |
| FOL-6 | Every commanded pose is checked against the collision envelope first; a pose that is not clear is not sent (state BLOCKED). Pulse limits are kept with a margin |
| FOL-7 | Block lost: targets frozen (state LOST). On target within the dead bands for 4 frames: targets frozen (HOLD) until the error leaves the outer band. Stop button or time limit: `X` is sent, the arm holds, camera and port stay usable |
| FOL-8 | Smoothing: speed and acceleration limits in the sketch per followed joint; low-pass on the block's position and depth; per-joint rate caps; input shaping per joint from a sway measurement with the camera (`measure_sway`: quick step, damped-sine fit along the block's swing; `set_shaping`) |
| FOL-9 | Block color from the gripper camera with the arm limp and hand-held (`colorcal`): timed, hands-free samples of a box in the picture's middle from several directions; a sample is refused unless one color fills the box and matches the first sample's hue; samples pooled so the spread between directions widens the range; saved as an object profile per object and room |
| FOL-10 | The notebook is self-contained (settings shared with the precision notebook through `my_settings.py`; color sampling; power-up; stages; sway; optional recalibration with the AprilTag board, camera position held; finish) and each cell can be stopped and any cell run again |
| FOL-11 | Gains and run control (`armprec.followpanel`, `notebooks/ball_follow.ipynb` section 4): command = integral part + J⁺(kp e + kd de/dt), integral part growing by J⁺(ki e) dt, with separate gains for aim (sideways, up-down) and distance; defaults ki 3 / 1, kp = kd = 0 (the 0.6 behaviour; `kp_xy`, `kp_z` still accepted as ki). The kp and kd parts are capped (10 mm of distance, 6° per joint) and obey the approach gate. A panel runs the follower in a background thread: Start, Pause (arm stopped and holding, picture live), Resume, Stop (summary, log saved), Start again; joints list; sliders for the six gains, stand-off and closing speed acting on the running follower; the values printed as a settings line. Cells that move the arm stop a running panel first (`follow.stop_all`) |
| FOL-12 | Ball and brackets: `shape = "ball"` sizes the object by its blob's bounding box (diameter; unchanged by shading, a highlight, or any turn of the object) and puts the goal at its center, the stand-off measured to its surface. The camera mount is general (position and axes in frame 5): `follow.elp_bracket_mount(tilt)` gives it for `elp_camera_bracket` rev 1.4 (tilt 0: the mount measured on the arm) and `elp_camera_bracket_20` (15, 20, 25°, from the part's drawing: at 20°, lens at (29.2, -0.8, -45.2), axis 20° toward the jaws, crossing the gripper axis about 35 mm ahead of the grasp point). `aim = "auto"`: the object is held on the gripper's axis when that goal lies within the middle half of the picture (tilted bracket), else on the camera's axis (straight bracket) |

How a cycle works, with the formulas: the module text of `armprec/follow.py`.

## 3c. The checkers play mat as the target (`armprec.playmat`, precision notebook `TARGET = "playmat"`)

| ID | Requirement |
| --- | --- |
| PR-17 | The play mat's layout JSON (`tools/apriltag-checkerboard/v2.0.0`) is a camera target like the grid board: every tag's corners (4 corner tags of 40 mm, 56 of 14 mm), the print's scale from its 100 mm bar, a render for the simulator. Its game placement is the one the checkers game uses: centered on the base x axis, near edge `near_edge_from_base_mm` (126) from the base axis, face on the plexiglass |
| PR-18 | Measurement poses are the game's own: the approach pose over each dark square (steepest pitch whose grip and 55 mm approach both reach, as the play mat's reach check), then look poses (camera aimed at a square from 110 mm), kept only where at least 4 tags are predicted readable. The grip pose itself is never visited |
| PR-19 | Section 5 reports, besides the fit, the grasp point's error at each pose in the game's mat coordinates (X far, Y left, Z up): as the game will see it (robot file as it is, camera as mounted, mat where the game puts it: nothing fitted) and the arm model's own (fitted offsets, mat where the fit found it), with the fitted mat's shift and turn from its game place and a map of the board. The residual is taken at the 8 x 8 board's corners and center, not the whole mat's. Joint offsets fitted from these alike poses trade with the mat's place and are not used from this run |
| PR-20 | The play mat at its game place, measured from the game's poses, gives the camera's direction on the gripper with the joint zeros held (`playmat.fit_camera`, `kinecal.fit(offsets0_deg=)`); with the mat held at its game place (`kinecal.fit(board_T=)`) also the base, shoulder, elbow and wrist zeros, which then include any taping error. `ball_follow.ipynb` section R2 does either without swapping to the grid board |
| PR-21 | When the camera sees tags that are not on the target in use (the play mat on the table, the grid board set, or the reverse), the board search stops at the first pose with 8 or more such tags and names the ids seen and the target's own. Measurement poses use the gripper pulse `trials.SCAN_GRIP_US` (notebooks: `SCAN_GRIP = "open"`), so the jaw tips cover less of the picture. The play mat poses add up to n // 5 poses aimed at the tags nearest the base (board's near row, corner tags 2 and 3), so every tag is seen; a tag in the bottom 20 % of the picture (jaw tips) is not counted as readable. The precision notebook's default bracket is the 20° one (`CAMERA_TILT_DEG = 20`). `PLAYMAT_NEAR_EDGE_MM` sets where the mat lies (the board's near edge from the waist axis); None: the game's 126 mm |

## 3d. Pick and place of checkers pieces (`armprec.pickplace`, `piecevision`, `gripper`, `notebooks/pick_place.ipynb`)

The arm picks up, carries and releases S40 checkers pieces (25 mm band 12 mm tall, 40° cone on a shoulder; a king is
two stacked, the upper one only seated on the lower one's cone) on the play mat, and the gripper camera measures
every step. Every position reported is in the mat's coordinates, from the tags in the picture it was measured in.

| ID | Requirement |
| --- | --- |
| PP-1 | The mat's place is found again before work (`PickPlace.refind_mat`): from six look poses spread over the mat, the mat's x, y and turn are fitted with the camera mount and the joint zeros held (`kinecal.fit(fix_mount=True)`). Shift and turn are reported against where the mat is set (`PLAYMAT_NEAR_EDGE_MM`); beyond 2 mm or 0.5° the found place is used for every target, beyond 15 mm or 3° the report asks for the mat to be put back. The arm's own error at those poses goes into the found place (the two cannot be told apart from the mat alone) |
| PP-2 | The jaws are a model with measured numbers (`gripper.JawModel`): gap between the rubber faces against gripper pulse (the fingers swing on links: half gap = y0 + L sin θ, fitted to two or three measured gaps), the play between jaws pushed apart and pushed together, where the tips are along the gripper (they move back as the jaws open), the plate stack, the screw head under the tip, the pad. Before any move below the approach height, the jaws' lowest point, as they are and closed to the hold pulse, must be `CLEARANCE_MM` (1.5) above the surface the piece stands on (`GripEnvelope`), or the move is refused. On an arm, no descent to grip height with jaw sizes not measured on it (`measured`). `calibrate_grip` finds on a real piece: the pulse that first lifts it (closing 10 µs at a time, lifting 25 mm, looking), hold = that + 30 µs, the opening that lets it go, how it sits in the jaws, slip after swinging the base ±20°; the release pulse used clears the piece with the play |
| PP-3 | A piece's place from one picture (`piecevision`): found by color, then the outline an upright piece of known shape would have is fitted to the outline seen, using only outline points that belong to the piece (not at the picture's edge, under a finger, or on a neighbouring piece). On the mat (`on_mat`): mat X, Y from that picture's tag pose, within 0.5 mm in simulation; a flag for not standing; king or single piece (`stack_kind`). In the jaws (`in_hand`): how far along and across the gripper the piece sits from the aim point |
| PP-4 | Pick (`PickPlace.pick`): look at the piece from 110 mm; approach 55 mm above it, arriving from higher up on the same vertical line so each joint's play sits as on the way down; read the tags there and shift the descent by the difference between where the jaws are and where they should be (`PICK_CORRECT = "tags"`; where no tags are in view from the approach pose, the far row, a second look at the grip's own pitch is used); read the tags again 12 mm up; close to the hold pulse; lift slowly; measure the piece in the jaws. The pads' middle goes `GRASP_ABOVE_MM` (7) up the band, higher where the jaws' clearance needs it. A missed grasp is tried once more after a fresh look |
| PP-5 | Place (`PickPlace.place`) and measurement: the held piece's bottom center is aimed at the target through the mat's place, by the arm model alone (`PLACE_CORRECT = "none"`: the error is what the model is worth) or corrected from the tags like the pick (`"tags"`); the height above the mat always comes from the tags when in view. Where the piece sits across and along the jaws is allowed for. The jaws open to the release pulse, lift slowly, the arm steps back and measures: error vector, along and across the reach, standing or not |
| PP-6 | Tilt: a piece picked at pitch φ1 and released at φ2 is tilted by φ2 − φ1 (pitch turns the gripper about the line the jaws close along). The pitch pair with the least change is chosen per move; the piece's lowest edge is brought to `RELEASE_MM` (1) above the surface. Studies as job lists (`carry_jobs`, `pitch_jobs`): moves of 1 to 7 rows straight, with set-downs every k rows, and with one common pitch where there is one; pitch changes of 5 to 20° on one square. Results by kind of move and by tilt (`summary`) |
| PP-7 | Runs (`pickplace.Runner`): a list of moves in a background thread with Start, Pause (at the end of the leg), Resume and Stop (at once; the arm holds; camera and port stay usable); Start goes on with the first move not done, putting down a piece left in the jaws first; `load_records` gives a saved run's moves for going on after a restart. A run stops by itself with the reason: grasp failed twice, piece lost from the jaws, toppled, placement error over `ERROR_LIMIT_MM`, piece more than `IN_HAND_LIMIT_MM` from its place in the jaws, the mat's tags jumping more than `BUMP_MM` between two looks. The tour (`TOUR`) takes one piece over all 32 dark squares one diagonal step at a time |
| PP-8 | King: a stack of two is carried gripped on the lower piece's band or across the seam between the two; after each move the camera says whether it is still a king. A piece is placed on another (`on_level=1`) and the seating checked |
| PP-9 | Simulation (`simpiece.PieceSim`, `simcam.SimBoardCamera(pieces=)`): pieces on the simulated mat that the simulated jaws grip (axis on the pads, pads on the band), knock aside (a jaw on top of or closing off a piece), carry rigidly, and release: a tilted piece lands on its lower edge and rocks upright, shifted; beyond a tilt limit it falls over; over another piece it seats within a set distance of its axis, else slides off; the top of a king rides until a tilt limit. Pieces and jaw tips are painted into the camera's picture. The limits are assumptions for exercising the code, not measurements |
| PP-10 | The notebook `notebooks/pick_place.ipynb` (from `tools/make_pick_place_notebook.py`): settings shared through `my_settings.py`; sections re-find mat, gripper calibration, piece vision, one move, tour, carry and tilt, king, results, camera recalibration, finish; each can be stopped and run again; runs on `PORT = "SIM"`. Log folder `results/<stamp>_pickplace/`: `session.json` (versions, robot file text and hash, lens, mount, mat place, jaws, settings), `moves.jsonl` (one line per mat fit, pick, place and move: squares, poses, pitches, tilt, corrections, jaws' height, piece before and after, in-hand offset and slip, outcome), `frames/` (look, in-hand and step-back pictures with the fitted outline) |
| PP-11 | Before anything goes near the mat, the jaws' real height over it is known: a clearance sweep (notebook section C, `PickPlace.hover`, `jaw_height`) holds the open jaws over every dark square at 100, 50 and 20 mm by the arm model and measures the height of their lowest point from the mat's tags and the camera's place on the gripper, without the arm model (one tag is enough). Each level needs the one above it finished and skips points the level above leaves under 10 mm; below 40 mm a point is approached 30 mm higher, measured, and lowered only if 10 mm would be left; the run stops when the jaws are at less than half the height asked for. Pause, Stop and Mark (the point in hand, the pulses last sent, a note) in the background runner. On the arm, sections R and 3 to 8 refuse to run until the sweep has finished at 50 mm or lower in the session (`CLEAR_CHECKED = True` skips) |
| PP-12 | With joint zeros in use, every pose the pick-and-place code moves to is checked against the robot file's limits on the pulses actually sent (`PickPlace.command`, the one place model angles become commanded angles), and the guards check where the arm really is (`safety.Envelope.offsets`) |
| PP-13 | Going down to a piece, the tags are read at the approach pose (55 mm up) and once more at `recheck_mm` above the grip point (12 mm; None leaves it out, notebook `GRIP_RECHECK_MM`); at the grip height (jaws open) the picture is saved and the grasp point's place by the tags is logged and printed against the piece's middle (`seen_off_mm`) |
| PP-14 | At grip height, jaws open, the tags are read and the grasp point is moved onto the piece (up to 3 times, to 1.5 mm; `grasp_trim`), keeping the closed jaws clear of the mat. In the gripper calibration the jaws open wide after each try that does not lift the piece, before going down again, and the run stops when the piece no longer stands within 5 mm of where it was |
| PP-15 | A piece on the mat can be found without its color (`piecevision.mat_mask`, `on_mat(finder="mat")`, notebook `PIECE_FINDER`): the mat's own picture is laid into the frame by the tag pose and scaled to the frame's light, and whatever is not the mat is fitted with the piece's outline. When no upright piece is at the place asked, the whole picture is searched and an upright piece within 18 mm is returned (`wide`) |
| PP-16 | With a tape mark on each jaw tip (`TIP_MARKS`), at grip height the piece's place between the two marks is read from the picture (`piecevision.tip_offset`, no tags or camera mount needed) and the jaws are moved across until it is in the middle (1.5 to 8 mm; undone when it gets worse) |
| PP-17 | Jaw closing study (`closing_study`, notebook D1): jaws wide at grip height over a piece, closed in steps short of touching, nothing lifted; per step the two tape marks and the piece's edges from the picture, the clearance of each pad, the piece's place between the jaws and whether it was pushed; at the end each jaw's travel per 100 us and the drift of the middle between them |
| PP-18 | Roll sweep (`roll_sweep`, notebook D2): open jaws 15 mm above the mat at the gripping pitch, at each roll trim the tip height difference from the tags and a stop to look; reports the trim at which the tips are level |
| PP-19 | Before going down, the piece is fitted a second time from the approach pose (`two_view`); the two fits more than 8 mm apart, or a very poor second fit, stop the move as "not upright" (a piece on its side can pass one view) |
| PP-20 | Where the jaws meet across the gripper is a setting learned from the closing study (`JawModel.across_y5_mm`, notebook `JAW_MIDDLE_RIGHT_MM`), and before closing the piece is centered by the tape marks twice: jaws open, then 14 mm wider than the piece (`pre_close_mm`) |
| PP-21 | The mat counts as bumped when the tags put it more than `BUMP_MM` from where the last look from the same pose had it, or more than 2 x `BUMP_MM` from the last look from another pose |
| PP-22 | The roll trim is a roll angle of the arm model: poses are solved with it and the camera and jaws turn with it in the model |
| PP-23 | At grip height with fewer than 3 tags read, a single piece's place against the jaws' grasp point is taken from the picture alone (`_piece_offset`: the arm model only gives the mat's plane; the piece's outline is fitted on it) and the jaws are moved onto it once when it is more than 3 mm off; the tag correction needs 3 tags. Off by default (`piece_trim`): at the right grip height too little of the piece is in the picture |
| PP-24 | After the lift, a single piece found more than 3.5 mm from its place along the jaws is set down, the jaws are moved along their own axis by the miss (not into the mat), and it is gripped again, up to twice (`regrasps`, `regrasp_mm`). The first look is 15 mm up. A piece found toward the jaw tips means the pads were too high on it: for the second grip the mat's believed height is lowered by 0.8 of the miss's vertical part, at most 9 mm below where it was found |
| PP-25 | Where no 3 tags are read at grip height, the jaws are lowered by the median of the height corrections the tags gave at the last picks (up to 5) where they were read; a run's panel shows every saved picture as it is taken |

Sizes behind the jaw model for Sir Pinch-a-lot are in `docs/observations.md` (2026-12-07). The fingers' swing radius
(30.8 mm) and the plate stack's place against the gripper's axis are taken from Addison Sears-Collins' model of the
arm (6 DOF robotic arm, 2020, automaticaddison.com), whose finger tips differ from this gripper's.

Not done yet: the commanded-against-reported stream of the arm during a move (`STREAM`) in the log; a video per run;
storage slots in the reach table (the tour takes `TOUR_SLOTS` by name); the jaws' footprint against pieces on the
squares around a pick (`OPEN_FOR = "tight"` only narrows the opening).

## 4. What the gripper camera can and cannot measure

- **Can:** the camera's full pose relative to the board, every visit, to well under a millimetre and 0.1°
  (30 mm tags at 15–30 cm). Differences between visits are therefore measured directly, with no model:
  repeatability and direction effects need nothing but the board.
- **Cannot, by itself:** where the grasp point is on the gripper relative to the camera beyond what the mount
  fit gives. A constant wrist-pitch or roll offset and a mount error look identical to the camera. The camera
  pose stays right; the grasp point follows the mount, which is as good as the bracket measurement (about
  ±1 mm). A touch check (grasp point brought to marked board points) is the planned independent check
  (Stage 5).
- A base offset looks like a turned board: harmless, because positions are taken in board coordinates, as the
  game will be (the team's board detection uses AprilTags too).

## 5. Tests

`python tests/run_tests.py` (or `python -m pytest tests -q`). Simulated hardware only.

| Requirement | Test |
| --- | --- |
| PR-1 | `test_intrinsics_from_rendered_chessboards` (f within 1%, center within 3 px from 15 rendered views) |
| PR-2 | `test_printables_and_scale` |
| PR-3 | `test_board_pose_from_a_rendered_frame` (under 0.5 mm and 0.2° against the simulated truth) |
| PR-4, PR-5 | `test_kinecal_recovers_mount_board_and_offsets` (mount and board within 1 mm; shoulder and elbow offsets within 0.2°) |
| PR-4 | `test_quantize_is_the_pca9685_step` |
| PR-6 | `test_ik_round_trip_and_limits`, `test_board_view_poses_see_the_board` |
| PR-7, PR-8 | `test_repeatability_sees_backlash_as_direction_gap`, `test_summarize_accuracy_against_the_model` |
| PR-9 | used by every test above |
| PR-1 (board method) | `test_intrinsics_from_the_board_by_the_arm` (f within 1%, center within 4 px from 8 poses at 3 rolls) |
| PR-10 | not automated yet (run with `PORT = "SIM"`) |
| PR-11 | `test_session_controls_are_safe_to_repeat`, `test_camera_found_by_usb_id_or_name_not_index` |
| PR-12 | `test_locate_board_from_one_frame`, `test_intrinsics_from_the_board_by_the_arm` |
| PR-13 | `test_poses_near_the_base_are_refused`, `test_moves_are_straight_and_go_around_the_base` |
| PR-15 | `test_deadband_fit_finds_each_joints_play`, `test_board_views_continue_after_the_camera_drops_out`, `test_a_stalled_camera_is_reopened_by_one_owner_only` |
| PR-16 | `test_joint_sweeps_find_slopes_zeros_and_links` |
| PR-11 (resources) | `test_cameras_are_released_between_cells`, `test_serial_port_is_released_between_cells` |
| FOL-1, FOL-2 | `test_follow_one_and_two_joints_center_the_block` |
| FOL-3, FOL-4 | `test_follow_three_and_four_joints_hold_the_distance` (true tip-to-block distance within 8 mm of 40, block within 6 mm of the axis, also after the block is moved) |
| FOL-5 | `test_follow_approaches_slowly_from_far_and_never_overshoots_into_the_block` |
| FOL-6, FOL-7 | `test_follow_refuses_poses_the_envelope_forbids_and_stops_at_limits` |
| FOL-8 | `test_measure_sway_finds_the_frame_frequency_and_shaping_is_set` (2.4 Hz frame found within 0.3 Hz; swing halved or better with shaping) |
| FOL-9 | `test_colorcal_pools_light_and_shadow_into_one_range` |
| FOL-10 | `test_block_follow_notebook_runs_on_the_simulator` |
| PR-17, PR-18 | `test_playmat_target_measures_in_game_coordinates` |
| PR-19 | `test_precision_notebook_runs_with_the_playmat_on_the_simulator` |
| PR-20 | `test_playmat_fits_the_camera_direction_and_with_the_mat_held_the_zeros`; the R2 cell is run (as a no-op) by `test_ball_follow_notebook_runs_on_the_simulator_with_both_brackets` |
| PR-21 | `test_wrong_target_is_named_and_the_scan_grip_is_used` |
| FOL-11 | `test_gains_kp_and_kd_act_and_the_old_names_still_work`, `test_follow_panel_start_pause_resume_stop_and_live_gains` |
| FOL-12 | `test_elp_bracket_mounts_match_the_measured_one_and_the_part_report`, `test_ball_is_followed_with_the_straight_and_the_tilted_bracket`, `test_ball_follow_notebook_runs_on_the_simulator_with_both_brackets` |
| PP-1 | `test_the_mat_is_found_again_after_it_moved` (a mat 4, −3 mm and 1° off found within 1 mm and 0.2° by an arm without play) |
| PP-2 | `test_jaw_model_fits_the_measured_gaps_and_keeps_the_jaws_off_the_mat`, `test_gripper_calibration_finds_the_contact_and_release_pulses` (contact within 20 µs) |
| PP-3 | `test_piece_position_from_a_rendered_frame` (within 0.5 mm on near, middle and far squares; king against single; lying piece) |
| PP-4, PP-5 | `test_pick_carry_and_place_with_a_wrong_arm_model` (joint zeros about 1° off, mat off: 7 moves from the far row to the near row, all standing, under 10 mm) |
| PP-6 | `test_a_tilted_release_shifts_the_piece_and_a_toppled_piece_stops_the_run`, `test_carry_and_pitch_job_lists` |
| PP-7 | `test_runs_pause_stop_resume_and_stop_for_a_moved_mat` |
| PP-8 | `test_a_king_is_carried_by_either_grip_and_made_by_the_arm` |
| PP-9 | used by every PP test |
| PP-10 | `test_pick_place_notebook_runs_on_the_simulator` (every cell; the whole tour, a short carry study, the king moves: 50 moves, all ok), `test_pick_place_notebook_settings_cells_run_for_a_real_port_with_saved_files` |
| PP-11 | `test_clearance_sweep_measures_the_jaws_height_and_stops_a_low_arm`; the notebook test runs section C at 100, 50 and 20 mm |
| PP-12 | `test_every_pose_respects_the_joint_limits_with_the_saved_zeros` (mat look, piece look, sweep and grasp poses with the zeros fitted on 2026-12-08) |
| PP-13 | `test_gripper_calibration_logs_where_the_tags_put_the_jaws` |
| PP-15 | `test_a_piece_is_found_against_the_mat_and_after_it_was_pushed_away` |
| PP-17, PP-18 | `test_closing_study_and_roll_sweep_run_and_leave_things_as_they_were` |
| PP-24 | `test_a_piece_held_off_its_place_along_the_jaws_is_set_down_and_gripped_again` |

## 6. Status

Stage 0 and Stage 1 ran on Sir Pinch-a-lot with the ELP camera on 2026-11-22 (WinPython 3.12): same-direction
repeatability 1.05 mm rms, direction gap 8.1 mm, half dead bands 3.7-9.8 µs per joint. Open: pitch angles read
0.83 × commanded (pitch-joint slopes or the lens's field of view), so the kinematic calibration is not usable
yet. Results and measurements: `runs/2026-11-22_elp/README.md`, `docs/observations.md`. Tests pass on Linux
(Python 3.13, OpenCV 5.0). The vendored `rot3u_demo4` started as a copy of `rot3u-finalproject/demo4` (0.3.0)
and now carries the session, camera and motion fixes (0.3.3); it moves into `host/` when the host packages are
merged.

Block following (3b) passes its tests on the simulated arm (camera like the ELP's, servos with dead band and
backlash, a springy frame for the sway test). First run on Sir Pinch-a-lot 2026-11-29 with 0.6.0 (`docs/observations.md`);
0.6.1 and 0.7.0 (ball, tilted bracket, panel) not yet run on hardware; the 20° bracket's mount is from its drawing.

Pick and place (3d) passes its tests on the simulated arm (servos with dead band and backlash, joint zeros about 1°
off, the mat taped a few mm off): the whole tour, carries, pitch changes and kings end with the piece standing, 3 mm
from its target on average and 9 mm at worst with the release aimed by the arm model alone. NOT YET RUN ON HARDWARE.
The jaw sizes and the hold pulse are Sir Pinch-a-lot's, measured 2026-12-07.
