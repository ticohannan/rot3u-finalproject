# Gripper pick and place on the play mat: where it stands

**Version:** 1.0
**Status:** ACTIVE; gripper work paused 2026-12-11 in favour of a magnet pick-up
**Updated:** 2026-12-11
**Applies to:** Sir Pinch-a-lot (ROT3U arm A, Rev B), `armprec` 0.9.23, `servo_bridge` 0.4, `pick_place.ipynb`

Tico's summary of a week of runs (2026-12-07 to 12-11). The day-by-day record is in
[`observations.md`](observations.md) and the repository `CHANGELOG.md`; requirements are in [`design.md`](design.md).

## 1. The arm as it is now

| Item | Value |
| --- | --- |
| Servos | base, wrist, roll, gripper MG996R; shoulder DS3235MG, elbow DS3235SG (2026-12-08). The DS3235 hold without pulses: limp frees them only with the 5.6 V supply off (`docs/robots/servos.md`) |
| Firmware | `servo_bridge` 0.4: built-in limits 400-2600 us. Roll follows pulses under 500 us |
| Camera | ELP USBFHD01M-L21 on the 20 deg bracket, 640 x 480 **YUY2**. MJPG frames the picture 12.7 % larger: the lens file is YUY2's |
| Lens file | `notebooks/results/camera_elp_640x480.json` (f 465.6 px, center 312, 257) |
| Camera and zeros | `notebooks/results/follow_calibration_tilt20.json` (section R, 2026-12-09 15:30): offsets base -1.90, shoulder +1.23, elbow +1.27, wrist +0.57 deg; camera 19.6 deg down from the gripper axis |
| Lens position | `CAMERA_POS_5 = (29.2, -0.8, -34.7)` mm in frame 5, fitted from a grasp. Arm CAD plus the bracket print gives (29.6, -0.7, -44.9); a ruler on the gripper says the real tips are about 5 mm nearer the lens than the CAD. The fitted value is a working number, not the lens's true place |
| Roll | `ROLL_TRIM_DEG = -5.5` levels the jaw tips (section D2); needs `ROLL_MIN_US = 400` |
| Jaws | meet 3 mm to one side of the middle of the open tips: `JAW_MIDDLE_RIGHT_MM = 3.0` (section D1). Left jaw closes 3.8 mm per 100 us, right 3.3 |
| Gripper pulses | open 1150; a 25 mm piece lifts at 1520, hold 1550 (`HOLD_MARGIN_US` 30) or 1570 (50), lets go at 1490-1510 |
| Mat | play mat 2.0.0 on plexiglass, face 9.25 mm, near edge 124 mm from the base axis. Square numbering: [`square-numbering.md`](square-numbering.md) |
| Blue tape | one mark on the upper face of each jaw tip; read by `piecevision.tip_offset` |

Tico's `notebooks/my_settings.py` (not in the repository) holds: `CAMERA` with `fmt="YUY2"`, `CAMERA_FILE`,
`CAMERA_POS_5`, `BOARD_THICKNESS_MM = 9.25`, `JAW_MIDDLE_RIGHT_MM = 3.0`, `ROLL_TRIM_DEG = -5.5`,
`ROLL_MIN_US = 400`, `HOLD_MARGIN_US`, `ROOM`, `TOUR_START`, `CLEAR_CHECKED = True`.

## 2. What works and carries over to any tool

- **Finding the mat** (section 2): 6 looks, fit 7 mm rms, the found place is used for every target.
- **Finding a piece from the look pose**: by its sampled color (`ROOM` names the light), or with no sample by
  what is not the bare mat (`PIECE_FINDER = "mat"`, tried on one real picture). A standing piece fits its
  outline within 3.2 px. Asked at the wrong square, the message names the square where a piece stands.
- **Position at the approach pose** (55 mm above the grip point): many tags in view, the tag correction there
  is dependable at every square that was tried, far row included.
- **Collision guard** (`armprec.safety`), clearance sweep (section C), the runner with Start, Pause, Stop,
  Mark, and the log folder with every picture.
- **Centering across the jaws by the tape marks**: within about 1.5 mm; needs no tags.

## 3. What does not work, and why

The arm repeats to 9-12 mm when it comes to a pose from different sides (servo dead band), and its model is
off by up to 10 mm in height across the mat. A grasp needs about 3 mm in height and along the jaws.

| Symptom | Cause | State |
| --- | --- | --- |
| Jaws 20 mm too high (12-09) | lens position from the drawing | fitted `CAMERA_POS_5` |
| Piece pushed sideways while closing | jaws 3 to 4 mm to one side, every time | `JAW_MIDDLE_RIGHT_MM`, tape-mark centering |
| Mat "turned 5 deg" after the roll trim | trim was not in the arm model | fixed 0.9.13 |
| Piece gripped near the pad ends, turns and falls | jaws about 7 mm too high where fewer than 3 tags are read at grip height; only 3 tags are in view there at best | **open** |
| Far two rows | no tags in view at grip height, and one 2-tag reading was 14 mm wrong | **open** |

Tried against the open rows and not enough: the piece's outline at grip height (too little of it in the
picture once the jaws are at the right height; off by default); a second grip after a look into the jaws
15 mm up (the jaws are at the mat by the arm model and cannot go deeper; allowed to go lower in 0.9.21, not
proven); the height the tags gave at earlier picks (`_z_trims`, 0.9.23: 0.8 mm where 8 were needed; to be
removed). Not yet tried: the board's square corners as a height reference at grip height (about a dozen in
view), a groove around the piece at pad height, more tags along the far and side margins.

Numbers: five pick and place moves in a row between squares 22 and 18 ended 1.7 to 3.8 mm from the square's
center, 67 to 99 s each (2026-12-10). The tour over the near half got through at most 3 moves.

With several pieces on the board the jaws (48 mm open, pads 11 mm) would also have to pass between
neighbours 35 mm apart; that was never tried.

## 4. Known loose ends in the code

- `test_pick_place_notebook_runs_on_the_simulator` fails in the king study (a piece 6.3 mm from its place in
  the jaws). All other study tests (60) and the repository tests pass.
- The simulator draws no tape marks: the centering by them has one test against a simulated dead band.
- `PickPlace._z_trims` (PP-25) should come out.
- `servo_bridge` 0.4 runs on the arm (it answers `HELLO servo_bridge 0.4`); its change to the built-in limits has no test.
