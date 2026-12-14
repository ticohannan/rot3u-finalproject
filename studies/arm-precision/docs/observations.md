# Arm precision study: hardware observations

What the cameras, servos and joints of Sir Pinch-a-lot (ROT3U arm A, Rev B) have been measured to do in this
study. Newest first within each section. Each entry names the run it comes from; the runs are in
`runs/<date>_<camera>/` with their raw data, and `tools/analyze_run.py` reproduces the numbers.
Bench-servo measurements from before this study (MG996R dead band about 10 µs, slope 11.3 µs/deg unloaded,
chord method) agree with the joint numbers below.

## Cameras

### ELP-USBFHD01M-L21 (OV2710, 2.1 mm M12 lens) on elp_camera_bracket rev 1.4

From run 2026-11-22_elp (USB id 05A3:9230, reported as "HD USB Camera"; 640 × 480).

| Quantity | Value | Note |
| --- | --- | --- |
| Frame rate at 640 × 480 | 29.7 frames/s | reported as YUY2 by the driver although MJPG was asked for; steady over the whole run |
| Watchdog reopens | 0 in about 25 minutes | |
| Brightness (0-255) | 112-176 | room light, no exposure setting |
| Focal length (k1, k2 lens model) | 473 px | weakly determined: see below |
| Image center | (305, 251) px | |
| Radial distortion | k1 −0.36, k2 +0.11 | strong barrel distortion |
| Calibration residual | 1.34 px rms, 29 board views | the same 1.34 px with k3 or the rational model: the floor is the views (paper not flat), not the lens model |
| Tags seen per view | 5-29 of 30 | at 160-290 mm from the board |
| Pose noise, 10 frames averaged | 0.04-0.75 mm (median 0.13) | camera position, frame to frame |

**Focal length is not pinned down by board views at these tilts.** With the rational lens model the views fit
equally well (1.336 px) for any focal length from 420 to 700 px; the k1, k2 model prefers 473 px. The board was
seen tilted only 16-40° from the optical axis, too little perspective to separate the focal length from the
distortion. What this does to measurements: tilts read from the board come out about 0.83 × the commanded
change of θ2 + θ3 + θ4 (113 pose pairs), while turns about the board normal (base changes, insensitive to the
focal length) read 1.01 × the commanded change. Either the pitch joints turn about 17 % less than
`robot_config.h` says, or the lens calibration misjudges the field of view; the bench slope (11.3 µs/deg) and
the 2026-10-11 touch-test fit (1.7 mm rms) argue for the lens. The focal-length check below (448 px against 473) rules out a 17 % error in the field of view; the
joint-by-joint check (section 4c) is next.

**Focal-length check (2026-11-22, section 4b).** Board upright in front of the camera at `level_view`, the
tag nearest the middle (12-40 px off) read at three ruler distances 50 mm apart: 4.268, 2.932 and 2.186 px/mm
at 0, 50 and 100 mm. The straight-line fit gives f = 448 px (line fit 1.0 mm; the two halves alone give 468
and 430 px); section 4 gave 473 px. So the lens calibration's focal length is right to about 5 %: the field of
view is not what makes pitch read 0.83. Next: section 4c, one joint at a time against the camera.

### HBVCAM 3M1917 V22 on gripper_camera_bracket rev 2.1

From Demo 4 (2026-11-15) and this study (2026-11-22).

| Quantity | Value | Note |
| --- | --- | --- |
| Frame rate at 640 × 480 YUY2 | 9-10 frames/s, 6.0 on 2026-11-22 | limited by exposure in room light; MJPG not offered at this size |
| Black frames | needed a close-and-reopen to clear (2026-11-15) | the reason for the camera watchdog |
| Stall during a run | 2026-11-22: after 17 views, three poses saw 0 tags, then the camera would not open again although Windows still listed it | not fixed by a kernel restart; the camera was replaced by the ELP |
| Orientation | upside down on its bracket: rotate 180° in software | |

## Joints and servos

### Dead band and backlash (run 2026-11-22_elp)

Each of 4 poses visited 3 times from each of 4 arrival directions (approach offset 60 µs on every joint: all
from above in pulse, all from below, and two alternating patterns). Grasp point from the camera.

| Quantity | Value |
| --- | --- |
| Scatter when always arriving the same way | 1.05 mm rms (0.69-1.25 per pose) |
| Gap between arrival directions (hysteresis) | 8.1 mm mean, 10.0 mm worst |
| Scatter over all directions | 3.8 mm rms, 95 % within 5.3 mm, worst 6.2 mm |
| Rotation scatter of the gripper | 0.7-1.2° rms |

Half dead band per joint (backlash plus the servo's own dead band), fitted from the direction offsets through
the arm's Jacobian (`trials.deadband_fit`):

| Joint | µs | degrees |
| --- | --- | --- |
| Base (ch 0) | 3.7 | 0.34 |
| Shoulder (ch 1) | 7.3 | 0.69 |
| Elbow (ch 2) | 9.8 | 0.85 |
| Wrist pitch (ch 3) | 6.0 | 0.54 |

These four numbers take the scatter from 3.9 mm to 1.5 mm rms. The full gap between arriving from one side
and the other is twice these (7-20 µs); the bench servo's dead band alone was about 10 µs. Where the direction
shows at the grasp point: all-up against all-down arrivals differ mostly along the reach (±3.5-4.5 mm) and a
little in height; the alternating patterns differ mostly in height (±3-4 mm). Sideways (base) is ±1 mm.

What this means for picking: approaching every target from the same side in every joint gives about 1 mm
repeatability; mixing directions gives ±4 mm. Compensating the dead band in software (offsetting the command
by the half dead band toward the side of approach) is the other way.

### Elbow slope by the chord method (2026-11-22)

Elbow moved from 10° below to 10° above its `level_view` angle (both ends approached from below), the other
joints still; jaw tip marked on a card held beside it at each end. Tip 250 mm from the elbow axis at both
stops, chord 92 mm: θ = 2·asin(92 / 500) = 21.21° (±0.3° for ±1 mm on the chord or ±3 mm on the radius)
against 20° commanded. **The elbow turns 1.060 × what `robot_config.h` said** (-11.587 µs/deg, from a 2-point
fit on 2026-10-11). New slope -10.928 µs/deg, with US0 moved from 332.1 to 391.1 so the pulse at -90° is
unchanged (`configs/rot3u_sir_pinch_a_lot_revB/robot_config.h`).

Run 2026-11-22_elp refitted with the new elbow slope: calibration residual 5.84 → 4.07 mm rms; camera mount
(32.9, -15.0, -76.3) → (30.1, -2.7, -59.5) mm in frame 5, now near the bracket's design value (35, 0, -55);
optical axis 7.2° → 2.8° off the tool axis; elbow offset -7.3° → +1.1°; pitch angle check 0.83 → 0.94. Still
left: a shoulder offset of -8.2° and a pitch check of 0.94, so the shoulder (and the wrist) want the same chord
check.

### One joint at a time against the camera (2026-11-22, section 4c)

Board upright in front of the camera at `level_view` (about 150-250 mm away), each joint moved from 6° below to
6° above its `level_view` angle, both ends approached from below, 10 frames averaged at each end:

| Joint | Commanded | Camera turned | Ratio |
| --- | --- | --- | --- |
| Base | 12.0° | 10.46° | 0.872 |
| Shoulder | 12.0° | 11.79° | 0.983 |
| Elbow | 12.0° | 13.08° | 1.090 |
| Wrist pitch | 12.0° | 11.63° | 0.969 |

The base, whose turn about the vertical read 1.01 against the camera on the table board (in-plane there), reads
0.87 here, where its turn is across the line of sight. So the camera's readings of rotations across the line of
sight, with the board nearly square to it, are not good to better than about 10-15 %: the pitch joints'
ratios above carry that uncertainty. Taken at face value, the elbow turns about 9 % more than `robot_config.h`
says and the shoulder and wrist within 3 %; an elbow gain alone of 1.07 explains a good part of the section 5
pitch reading of 0.83 (the calibration moves turn the shoulder and wrist one way and the elbow the other, by
15-20° each, for a net 10°: a few percent on the elbow shows as a large fraction of the net). Not settled
until checked without the camera (chord method on the elbow).

### Joint calibration against the camera (run 2026-11-22_elp)

- Base: the camera turned 1.014 × the commanded base change (2 pose pairs).
- Pitch: 0.832 × the commanded change of θ2 + θ3 + θ4 (113 pairs); fitted per joint, shoulder 0.85, elbow 0.83,
  wrist 0.77. See the ELP focal-length note: not yet known whether this is the joints or the lens.
- The kinematic calibration (camera mount, board place, shoulder and elbow offsets) leaves 5.8 mm rms with the
  board taken flat on the table, 5.5 mm with the board free (which put it 38 mm above the table: not
  physical). Joint gains fitted as well bring it to 3.5 mm. What is left is about the size of the dead-band
  effect above: the calibration poses were all approached from below in pulse, but which side of the dead
  band a loaded joint settles on depends on the direction gravity pulls at that pose.

### Joint sweeps from one board placement (2026-11-27, section 4d)

Board: the AprilTag 5 x 6 board (30 mm tags) on 9.25 mm plexiglass lying on the robot's plywood, center about
(300, 0) mm. ELP lens recalibrated on the flat board: f 465.6 px, rms 0.83 px. Each joint swept alone, 7 stops
up and 7 down, the camera's pose against the board at every stop.

| Joint | Sweep | Slope against config (rotation / path) | Full dead band | Fit |
| --- | --- | --- | --- | --- |
| base | 24° | 0.995 / 1.000 | 17.8 µs (1.6°) | 0.29° rms |
| shoulder | 20° | 0.975 / 0.977 | 16.1 µs (1.5°) | 0.24° rms |
| elbow | 16° | 0.933 / 0.927 | 21.5 µs (1.8°) | 0.24° rms |
| wrist | 18° | 0.907 / 0.910 | 17.0 µs (1.4°) | 0.28° rms |

- A first run the same evening, from another pose with shorter sweeps (elbow and wrist 10°), gave the same
  slopes within 1.5 % (base 0.997, shoulder 0.970, elbow 0.934, wrist 0.891). The sweeps were short in that
  run because the planner assumed a 720 px lens; fixed in 0.5.2.
- The elbow slope disagrees with the chord check of 11-22 (which said 1.060 x the 10-11 slope; the sweeps say
  0.99 x it). The chord's two ends were most likely reached from opposite directions, which adds the elbow's
  full dead band (1.8°) to a 20° chord: 19.8° + 1.8° is close to the 21.2° measured. The sweeps measure both
  directions and separate the dead band, so their value is the one now in robot_config.h.
- Shoulder-to-wrist geometry from the axes: d1 107.8, r2 109.9, r3 101.7 mm (config 113, 104, 97; 108.4,
  109.5, 102.7 in the first run). Putting these in the model does not change the fit, so the config keeps its
  lengths.
- Fit over all 56 stops (camera mount and board place fitted, board flat): 6.5 mm rms with the old config,
  6.2 mm with the new slopes and zeros, 4.3 mm with the old slopes and the dead band taken into account, 3.8 mm
  with both. The dead band is the largest single source of position error; the slopes come second. What is
  left (3.8 mm) is about what the unswept joints' dead bands can do, since their last approach direction is
  not known.
- Base axis 2.1° from the board's normal (2.9° in the first run), shoulder axis 2.7° from level: either the base
  plate or the tower leans, or the board does. Not yet separated.
- The ruler check agreed with the camera: from the 14 cm mark on the x axis to the outer corner of tag 100,
  286 mm by ruler and 282 mm from the camera; 271 / 266 mm and 90 / 92 mm for the two legs. Scale is right
  to about 2 %.
- The ELP's PnP pose has little effect on these slopes: offline, a 10 % focal-length error changes a measured
  tilt change by about 2 %.

### Sections 5 and 6 with the swept values (2026-11-27, evening)

- Section 5 (40 poses, heights 30-130 mm, pitch -30 to -60°): 10.7 mm rms, worst 37 mm. The fit put the camera
  at (2.9, -3.5, -32.5) mm in frame 5 (bracket design about (35, 0, -55)) and the elbow offset at +7.9°: the
  camera's position on the gripper and the joint offsets trade against each other, so this fit is not usable
  as it stands. The board's origin came out 23 mm from where the sweeps' fit put it in the same session
  (400, 103 against 412, 83 mm). Per-joint pitch ratios from this section: shoulder 0.985, elbow 1.092,
  wrist 1.161, against 1.00 expected after the sweeps; the poses move several joints at once and were
  approached from below in pulse only, so the dead band is in these numbers.
- Section 6 (4 poses x 4 approach patterns x 3): scatter 5.7 mm rms; gap between arrival directions 11.9 mm
  (worst 14.1); always arriving the same way 2.0 mm; error against the model 7.9 mm. Half dead bands fitted
  from these visits: base 5.3, shoulder 8.4, elbow 11.8, wrist 9.7 µs (sweeps: 8.9, 8.0, 10.7, 8.5). With the
  dead bands taken out the scatter is 2.9 mm.
- For placing pieces: arriving from one direction every time is worth about a factor of 5 (12 mm down to 2 mm).

### Camera position on the gripper, measured (2026-11-28)

Ruler and calipers, arm assembled. Expected values from Addison Sears-Collins' gripper meshes as placed for
Rev B, and from the elp_camera_bracket drawing.

| Measured | mm | Expected |
| --- | --- | --- |
| Gripper servo ear thickness | 2.38 | 2.5 |
| Spacer, palm top to ear underside | 9.80 | 10.0 |
| Palm top to ear top | 12.20 | 12.5 |
| Ear top to the far end of the servo case | 27.80 | 27.0 (CAD); 31 in the bracket drawing's servo |
| Lens barrel top to board bottom edge | 26.7 | 27.3 with a 16.5 barrel |
| Board top edge to lens barrel bottom | 27.7 | 27.2 |
| Lens barrel diameter | 14.93 | 16.5 (estimated) |
| Lens rim to board front, top, bottom and both sides | 16.16 each | 16.16 |

- The lens is square to the board (four equal readings).
- The board measures 38.00 mm tall, so the two lens readings (sum 54.4 against 38.00 + 14.93) were taken at a
  slight angle; their difference still places the lens centre 0.5 mm below the board's centre, 20.4 mm above
  the ear top (21.0 in the bracket drawing). Lens height above the frame-5 origin (palm top at x5 = 1.5 in the
  CAD): 1.5 + 12.2 + 20.4 = 34.1 mm; 35.0 expected.
- Camera position used from now on: pos_5 = (34.1, -0.8, -52.0) mm. The distance along the gripper (-52) is the
  model's: the jaw tips have too much play for a ruler reading.
- Refit of the 11-27 sweep stops (dead band in) with this position held and only the camera's direction, the
  board and the shoulder and elbow offsets fitted: 3.82 mm rms, the same as with the position free (3.77 mm,
  where it wandered to 15, 0, -36). The fitted camera axis comes out 0.6 deg from the gripper axis, which
  agrees with the square lens. Offsets against the 11-27 config: shoulder -0.8 deg, elbow -3.5 deg. Moving
  the position 5 mm along the gripper changes the shoulder offset by 2.4 deg and the elbow by 0.5 deg: the
  elbow offset is the firm one.

### Section 5 with the camera position held (2026-11-28)

40 poses over the work area, camera held at (34.1, -0.8, -52.0) mm; run file in `runs/2026-11-28_section5/`.

- With the 11-27 config: 11.4 mm rms, worst 47.9 mm. One pose, x168_y-40_z50_p-40 (elbow -144 deg, near its
  folded end, wrist -4 deg, near its low end), is 31 to 36 mm off under every model tried; it is left out
  below. The next worst poses also have the elbow folded past -125 deg or the wrist pulse under 700 us.
- Refits over the other 39 poses, camera position and direction held (lens square to the board, measured),
  turn about the lens axis, board place, and shoulder, elbow and wrist offsets fitted:

| Slopes | Offsets only | Offsets and gains | Gains needed (shoulder, elbow, wrist) |
| --- | --- | --- | --- |
| 11-27 sweeps | 9.6 mm | 5.8 mm | +2.7 %, +7.5 %, +15.1 % |
| 11-22 (elbow from the chord check) | 7.3 mm | 5.8 mm | +0.3 %, +0.4 %, +4.5 % |

- Over the work area the 11-22 slopes hold for the shoulder and elbow, and the wrist turns 4.5 % more than
  -11.111 us/deg says. The 11-27 sweeps measured slopes 2.5 to 9 % lower over 16 to 24 deg about one pose:
  those are local, and do not hold over the work area. The likely reason is load: as a joint sweeps, the
  torque on it and on the joints below changes, and the servos give a little under it. The 11-22 chord check
  of the elbow, which was doubted on 11-27, agrees with the wide fit.
- Config from 2026-11-28: shoulder 432.2 / 10.593, elbow 350.1 / -10.884, wrist 539.4 / -10.633 (US0 / USPD);
  base kept from the sweeps. With it, notebook fit over the 39 poses: 5.7 mm rms, worst 15 mm, offsets
  within 0.3 deg. Not yet checked on a fresh run.
- Tried and not helping: fitting d1, r2, r3 or d5, a tilt of the base axis, or the camera's position along the
  gripper (each 0.1 mm or less of residual). A dead band on the side gravity loads it does not apply here:
  the gravity torque on shoulder, elbow and wrist has the same sign in all 40 poses.
- What is left (about 5.7 mm rms) is still twice the 2-3 mm that section 6's dead-band-corrected scatter
  allows. Not yet explained.

### Section 5 and 6 again with the 11-28 config (2026-11-28, evening)

- Section 5 (40 new poses, board re-found at about (299, -16) mm): 8.0 mm rms, worst 22.4 mm. The 5.7 mm the
  config was fitted to did not carry over to a new run.
- Refit of both evening runs the same way (camera position held, wrist offset fitted too, armprec 0.5.5):
  first run 6.8 mm rms with offsets shoulder -0.7, elbow +2.8, wrist -4.7 deg; second run 7.9 mm with +1.6,
  -0.7, -2.0 deg. The offsets move 2 to 4 deg between runs and the fitted gains moved 5 % the other way, so
  this method does not pin the joint zeros better than a few degrees or the slopes better than about 5 %.
- Section 6: scatter 4.1 mm rms, gap between arrival directions 9.0 mm (worst 10.1), same-direction scatter
  1.1 mm, error against the model 7.6 mm. Half dead bands: base 5.6, shoulder 6.1, elbow 7.9, wrist 7.1 us.
  With the dead bands taken out the scatter is 2.0 mm.
- The arm keeps swaying after the servos stop, often into the next move (Tico). Before 0.5.5 each
  measurement started 1.5 s after arriving, whatever the sway. From 0.5.5 the last leg of each approach is
  slower, and the measurement waits until the camera stops moving (or 5 s).
- So far: the arm returns to a pose within about 1 mm when it always arrives from the same direction, but
  its position from the joint model is off by 6 to 8 mm rms over the work area, and refitting the model does
  not bring that down in a way that holds from one run to the next.

### Sway, run-to-run repeat and a correction map (2026-11-28, late)

- With armprec 0.5.5 the arm was still (camera within 0.4 mm over 12 frames) within 0.4-0.5 s of the 1.5 s
  settle time at 36 of 40 poses, which is the shortest the check can take; 0.6-0.9 s more at three, 1.7 and
  3.3 s more at two of the farthest-reaching (x208_y50_z130, x228_y20_z130). Most of the sway is over 2 s
  after arrival.
- Section 5 on the same 40 poses and pulses as the run before: 6.7 mm rms (8.0 before), worst 15.8 (22.4).
  Section 6: same-direction scatter 1.4 mm, gap between arrival directions 11.0 mm, error against the
  model 6.0 mm; half dead bands base 7.2, shoulder 8.6, elbow 9.4, wrist 9.3 us.
- The two runs repeat the same pulses, each approached the same way, about 1.5 h apart, with the last leg
  slower in the second. After taking out the board's 4 mm move between the runs, the grasp point differs by
  3.1 mm rms (worst 6.0) between them: more than the 1.1-1.4 mm within a run. Approach speed and drift over
  time both change where a pose ends up by a few mm.
- At the grasp point (frame 5 origin) the joint model is off by 5.1 mm rms in both runs (camera held, board
  place fitted); the mean error is about 1.2 mm toward the base and 2.3 mm down. A correction that is linear
  in x, y, z, fitted on one run, leaves 3.8 mm rms on the other (3.6-3.7 mm on its own run); a quadratic one
  does no better on the other run. So the model error is mostly systematic and smooth, and a measured
  correction map brings it to about the run-to-run floor of 3 mm.

### Block following, first run on the arm (2026-11-29, armprec 0.6.0)

Green wooden block, hand-held, about 100 mm from the lens; living room at night under overhead lights.

- Color sampled with the gripper camera, 8 directions: hue 44 to 59, saturation 110 to 159, brightness 62 to 95
  between the directions; pooled range H 36-64, S 90-186, V 53-113. Block found in 100 % of the frames afterwards.
- All four stages followed the block (seen 89 to 96 % of the time). On-target time was low (0 to 12 %) and the
  median error 47 to 85 px: the block was moving in the hand for most of each minute, and at 100 mm the 6 px
  hold band is about 1.3 mm at the block.
- With the block held on the gripper's axis (the 0.6.0 goal in the distance stages) it sat at the bottom edge
  of the picture and was often lost, and a block low in the picture drew a weak reaction. 0.6.1 holds it in
  the middle of the picture and corrects the center of a block cut off by an edge.
- Stage 4: tips to block 35 mm while held (40 wanted), spread 2.3 mm. `BLOCK_MM` and `TIP_AHEAD_MM` were still
  the placeholders.
- Sway measurement with the block hand-held at 100 mm did not work: the 40 µs step moved the block 110 to
  330 px, and fits of 0.5 and 0.86 Hz with errors of 16 to 86 px were accepted (one stage ran with them as
  input shaping). 0.6.1 accepts only 1.2 to 12 Hz with a fit error under a quarter of the swing, and uses a
  25 µs step. Input shaping has therefore not had a fair run on the arm yet.

## Set-up observations

- **Board placement (2026-11-22).** A board centered 19 cm from the waist axis leaves no safe intrinsics
  views; 22 cm leaves 8; 25-30 cm is right. On 2026-11-22 a board pose with the grasp point 9 cm from the axis
  and a wrist roll swung the gripper into the waist bracket (no collision checks then; added in 0.3.0).
- **Approach points near the base.** With a 60 µs approach offset, 8 of 21 measurement poses had an approach
  point within 10 mm of the base cylinder; repeatability poses are now chosen among the other 13.
- **Paper flatness.** Printed on plain paper and taped down, the board was not flat; this limits the lens
  calibration to about 1.3 px. A board glued to a flat panel would do better.

### Gripper jaws and S40 piece, measured (2026-12-07)

Sir Pinch-a-lot, calipers and ruler, gripper commanded from the Serial Monitor (`TC 5 <pulse>`). The finger tips are
not those of the reference model: each tip is a rounded end with a screw through it (nut on the camera side, head
underneath), two plates with the links between them, and a thin soft rubber pad on the inner edge.

| Quantity | Value |
| --- | --- |
| Top of the upper plate to bottom of the lower plate, at the tip | 6.13 mm |
| Top of the upper plate to bottom of the screw head | 8.25 mm (head 2.12 mm below the lower plate) |
| Rubber pad along the inner edge | 11 mm |
| Tip width, rubber face to outer edge | 10.8 mm on one jaw, 12 on the other (the rubber is very compressible); 10.8 used |
| Gap between the rubber faces, jaws pushed apart | 48 mm at 1150 µs, about 34 at 1400 |
| On a 25 mm S40 piece, closing | barely touching at 1540 µs (the piece falls out), firm at 1560, very firm at 1570 |
| Opening again | still holding at 1540, the piece slips out at an angle at 1530 |
| Play | at 1520 the jaws clear the piece pushed apart but not pushed together; pushed together they barely touch it at 1430 and clear it at 1410: about 7 mm between the two ends of the play |

- A first reading of about 29 mm at 1580 µs does not fit the others (a piece is held firmly from 1560) and is not used.
- In use from `armprec` 0.9.0: gaps 48 / 34 / 25 mm at 1150 / 1400 / 1540 µs, play 7 mm, hold 1570 µs, release at the
  smallest opening that clears the piece with the play (about 1390 µs).
- Not measured: where a held piece sits along the pads (a photograph: its axis about 4 mm behind the tips, its front
  about 9 mm past them; the code aims at the middle of the pad, 5.5 mm), where the plate stack sits against the
  gripper's axis, and how far the tips move back as the jaws open.
- Pieces: two red S40 pieces printed so far (the red of the 25 mm ball). Mat taped with the board's near edge 124 mm
  from the waist axis.

## 2026-12-07: first run of `pick_place.ipynb` on the arm (0.9.1)

- Connect: on Tico's laptop the board took no data for 20 s after its HELLO (Mega on a hub, `LOCATION=1-6.2`); it connected on a later try. Cause not found.
- Section 2 (run folder `20261207_174050_pickplace`): 12 to 29 tags per pose at 0.9 to 1.3 px; fit over six poses 15.3 mm rms; mat reported -13.7 mm toward the far edge, +2.4 mm left, turned +2.99 deg. By ruler the board's near edge was at 124 mm and not turned. No calibration file for the 20 deg bracket existed: drawing's camera, joint zeros 0.
- Section 3: stopped at the first look, "an upright single piece does not explain the outline (rms 7.8 px, area ratio 0.72)". Piece on square 22, found at X -39.3, Y +37.5 mm (center -37.5, +37.5). In the saved frame the piece's middle has hue 175 to 179 and its rim 3 to 6; the red ball's profile (hue 176 +- 2.2) covers the middle only.

## 2026-12-07 (evening): `pick_place.ipynb` 0.9.2 on the arm

- Section R with `MAT_FIT = "check"` (camera direction only, joint zeros 0), 40 poses, 5 to 23 tags each at 0.8 to 2.5 px, still after 1.4 to 6.0 s with 0.05 to 0.6 mm frame noise: residual 7.58 mm rms, worst 20.4 mm; camera 16.4 deg down from the gripper axis (drawing: 20.0), -1.6 deg sideways; grasp point 9.8 mm rms from the model with the drawing's camera (mean +7.4 mm toward the far edge), 7.5 mm with the fitted one. Nothing saved. Tico: the moves are jerky and the arm wobbles after each stop; no pose looks at the far corner tags.
- Section 2 (run folder `20261207_224202_pickplace`): fit 13.1 mm rms; mat reported -9.1 mm toward the far edge, -4.1 mm left, +0.71 deg.
- Section 4: color sampled by the tags from 110, 88 and 138 mm: H 175.4 +- 2.0, S 152 +- 13, V 104 +- 16. Piece 0.5 mm from the center of square 22; outline fit 3.8 px, area ratio 0.90, "standing: False". Section 3 stopped on the same look.
- Section R again with `MAT_FIT = "camera+zeros"`, about 45 minutes after the first run and with the arm powered throughout: the gripper's tips touched the table in a few poses and Tico stopped the cell after the second touch (`sq6_approach_p-45`: board not seen; `sq12_approach_p-50`: 3 tags, 5.1 mm frame noise). The serial log (`20261207_224202_link.csv`) has the same pulses for these poses in both runs. Not explained.

## 2026-12-08: clearance sweep, mat fit with zeros, and the shoulder letting go (0.9.4)

- Section C with the arm cool, joint zeros 0, drawing's camera: at 100 mm the jaws measured 90 to 107 mm at 30 squares (sq4 114 mm from one tag; sq2 no tags); at 50 mm 38 to 60 mm at all 32. Neighbouring squares differ by up to 10 mm either way; no slope toward the far edge. At sq1 (measured 38 mm) Tico's ruler put the two jaw tips at 33 and 37 mm.
- Section R with `MAT_FIT = "camera+zeros"` (run folder `20261208_002500_pickplace`, samples in `mat_fit_samples.json`), 39 poses: residual 6.51 mm rms; joint offsets base -0.39, shoulder -5.70, elbow +9.15, wrist -4.67 deg; camera 16.2 deg down from the gripper axis, -1.6 deg sideways; grasp point 9.7 mm rms from the model before, 4.8 mm with the fit. Not saved by the notebook (limit 5 mm). The straight bracket's fit of 2026-11-30 had shoulder -4.4, elbow +8.5, wrist -4.8.
- In that run the gripper touched the table once, at `sq7_approach` ("board not seen"). At the 39 measured poses the jaws were 44 to 72 mm above the mat, and by the arm model every pose and the straight joint path between poses stays above 45 mm. Tico's phone video: the arm pivots down about 25 deg at the shoulder in under 0.3 s, rests on the mat for about 3 s, and lifts again with the next command; the shoulder had been sent 2 deg. The shoulder servo (MG996R) was hot after the earlier runs. Supply 5.6 V 20 A with a capacitor at the PCA9685. The shoulder servo is to be replaced (`docs/robots/servos.md`).

## 2026-12-08: shoulder servo replaced (DS3235MG)

- The shoulder MG996R was replaced by a DS3235MG (red case, 4.8-6.8 V printed). The horn went on the tooth nearest the old 1386 us pose.
- Phone level on the gripper, angle from level, with base 1476, then the pulses named (shoulder / elbow / wrist): 1386 / 677 / 1177: 7 deg; 1386 / 568 / 1177: 15; 1386 / 568 / 539: 75; 909 / 568 / 539: 30; 1386 / 568 / 539: 75; 1386 / 1330 / 539: 6-7; 1386 / 1330 / 1177: 52; 1862 / 1330 / 1177: 8. With the elbow and wrist rows of the robot file, shoulder 391.0 / 10.360 us/deg puts all eight within 2 deg (shoulder 50, 96 and 142 deg at 909, 1386 and 1862 us).
- Shoulder 591 us, elbow 568, wrist 539 (arm stretched out level): jaw tips about 14 cm above the mat; the gripper droops a little, which Tico puts down to play at the wrist roll. Held there 30 min or more: the servo stayed cool to the touch (lab at 72 F, still air).
- Shoulder 2286 us, elbow 1330, wrist 1177: the upper arm comes within a few mm of the board mount behind the base (Arduino and PCA9685) and could pinch wires. Shoulder limit set to 2170 us (172 deg).

## 2026-12-08: elbow servo replaced (DS3235SG coreless)

- The elbow MG996R was replaced by a DS3235SG coreless (blue case, no voltage printed). Gripper angle from level with the shoulder at 1386 us and the wrist at 539, at elbow 900 / 1330 / 1700 us: first fit 31 up / 13 down / 43 down (horn one tooth more folded: the gripper pointed down more than before); after moving the horn one tooth: 44 up / 2 up / 34 down, so elbow 366.5 / -10.256 us/deg.
- Elbow 530 us, shoulder 1386: forearm up, no contact, no buzzing, servo cool.
- Folded, with the shoulder at 1862 us and the wrist at 1177: the wrist servo's body comes within 25 mm of the elbow servo at elbow 1800 us, 2-3 mm at 1930, about 1 mm at 1940 (with the first horn position the two touched at 2020 and 1800 was the furthest with 3 mm left). Elbow limit set to 1900 us.

## 2026-12-08: joint sweeps after both servo swaps (precision_stage0 4d, play mat)

- Sweep pose [-0.6, 143.3, -103.3, -75.0, 0.0], 14 stops per joint. Slope against the robot file (rotation / positions): base x0.967 / 0.963, shoulder x1.055 / 1.056, elbow x0.974 / 0.964, wrist x0.897 / 0.902; fit 0.23 to 0.34 deg rms. Dead band: base 19.4 us (1.71 deg), shoulder 15.6 us (1.58 deg), elbow 19.4 us (1.84 deg), wrist 11.9 us (1.00 deg). On 2026-12-07 with the MG996Rs: shoulder 12.1 us, elbow 24.1 us, base 16.0, wrist 14.5: the new servos did not make the shoulder's play smaller, and the elbow's only a little; most of the play is in the horns, brackets and bearings, not the servos.
- At the sweep pose the shoulder was 3.1 deg below the model (140.2 against 143.3) and the elbow 2.4 deg less folded (-100.9 against -103.3). Lengths from the sweeps: d1 105.6, r2 106.4, r3 101.0 mm (robot file 113, 104, 97). Ruler check: waist axis 125.8 mm from the near edge (set 124), 0.4 mm right of the center line.
- Fit over all 56 stops: 8.13 mm rms with the robot file, 7.93 with the sweep slopes and zeros, 6.74 adding the dead band.
- Not put in the robot file: sweeps over 14-24 deg about one pose gave slopes on 2026-11-27 (0.975, 0.933, 0.907) that did not hold over the work area, and the base and wrist servos have not changed since the work-area fit of 2026-11-28.

## 2026-12-08 (evening): clearance sweep and work-area fit with the new shoulder and elbow

- pick_place section C, robot file with the phone-level numbers, no calibration file: at 100 mm 31 of 32 points, -0.4 mm on average, -8.7 (sq25) to +6.4 (sq12), slope +3.0 mm per 100 mm toward the far edge, 2.9 mm left over; at 50 mm 30 of 32, +0.3 mm on average, -5.8 (sq32) to +8.0 (sq6), +4.7 mm per 100 mm toward the far edge, +1.8 to the left, 2.0 mm left over. sq1 and sq2: no tags.
- precision_stage0 section 5 (play mat, 40 game poses, camera position held): residual 4.65 mm rms, worst 12.9; offsets shoulder +1.71, elbow -5.56, wrist +7.90 deg; optical axis 20.5 deg from z5; grasp point 13.2 mm rms with the robot file alone and the mat where it is set (mean +10.6 mm toward the far edge, -5.3 left), 3.7 mm rms with the fitted offsets and the mat where the fit found it (board center -2.7 mm in X, +7.4 in Y, turned +2.06 deg).
- Angle check: base turned 0.966 x commanded (4d: 0.967); pitch 0.891 x commanded, per joint shoulder 1.131, elbow 1.028, wrist 1.0. The phone level readings of the morning (shoulder 909 to 1386 us: 45 deg; 1386 to 1862: 44 deg) put the shoulder at about 10.6-10.8 us/deg, gain 0.97 against the robot file. The camera's pitch gains are not used until a level check between two poses tells the lens from the joints.

## 2026-12-09: clearance sweep with the saved zeros, hold test

- Section C with the zeros of section R (2026-12-08 18:00): 100 mm: 32 of 32 measured, -1.7 mm on average, -12.3 (sq3, 3 tags) to +6.1 (sq29), -2.6 mm per 100 mm toward the far edge, 3.2 mm left over. 50 mm: 32 of 32, +0.4 mm on average, -7.0 (sq6) to +7.3 (sq13), -0.2 mm per 100 mm, 2.9 mm left over. 20 mm: 24 of 32 measured, +2.3 mm on average, -4.3 (sq28) to +11.6 (sq4, 2 tags), +5.4 mm per 100 mm toward the far edge; not visited: sq1, 6, 8, 10, 12, 17, 29 (no clear pose 30 mm above to come down from) and sq23 (the guard refused the pose: camera 14 mm above the table).
- Hold test: open jaws held 50 mm over sq5 for 2 minutes: 47.3 mm at the start, 47.4 mm after (8 tags); the shoulder servo was not warm.
- Section 2 stopped at its third look pose: wrist sent to 1536 us, past its 1470 limit (fixed: `PickPlace.command`).
- Section 2 (run `20261209_130345_pickplace`): mat found from 6 poses, fit 6.1 mm rms, +2.4 mm toward the far edge, -1.2 mm left, -0.38 deg.
- Section 4: piece color sampled by the tags from 110, 88 and 138 mm (H 178.6 +- 2.0, S 154 +- 8, V 90 +- 13; profile `red-checker-s40__home.json`); piece 0.1 mm from the center of square 22, outline 2.2 px, standing.
- Section 3: no lift from 1450 to 1610 us; Tico: the jaws first came down too high and too wide, then nudged the piece away along the reach a little more at each try; stopped by the guard at 1620 us ("jaws 1.3 mm above the mat's face (needs 1.5)"). Afterwards (Tico's photo) the piece stood about one square farther along than the jaw tips. In the pictures (taken 25 mm up) the jaw tips sit where the jaw model puts them along the gripper; across, they are a few mm wider apart than the model at 1610 us (the jaws' play).
- From the clearance sweep pictures (`20261209_114210_pickplace`, tags read again with one tag allowed), where the jaw model's grasp point really was over each square: at 50 mm (9 squares) -1.6 +- 3.1 mm toward the far edge, +2.0 +- 3.9 mm left; at 20 mm (24 squares) +1.6 +- 2.6 and -0.2 +- 3.1 mm.

## 2026-12-09: grip height missed in section 3; limp leaves the new servos stiff (0.9.5)

- Section 3 (gripper calibration, square 22) stopped at grip height with the jaws open. Tico: pads 25 and 21 mm
  above the mat, the piece in front of the jaws and below them, not between them (photographs).
- Logged: target P (189.1, 35.9, 17.9) mm, pitch -55, grasp height 8.7 mm above the mat's face, tag correction
  (+1.3, +6.9, +6.9) mm.
- From the picture at the stop (5 tags, 2.1 px): the tags put the grasp point (+9.6, +3.8, +5.4) mm from the
  piece's middle (X out, Y, up), with the camera 67 mm above the mat. The piece in the picture is where the target
  projects (3 px across, 29 px along). The blue tape on the tips is 51 px lower in the picture than the model's
  tips; moving the model's tips about 5 mm brings them onto the tape (one picture, so depth along the view is weak).
- Reading: the camera and jaw model agree to about 5 mm, so most of the miss comes from the correction read on
  the way down (12 mm above the piece, few tags, lens edge) and from the arm moving the last 12 mm. Tico's ruler puts
  the jaws higher still than the tags at the stop do; not yet explained.
- Limp: base, wrist and gripper (MG996R) went limp; shoulder (DS3235MG) and elbow (DS3235SG) stayed stiff.
  OFF sets the PCA9685 channel full off; these digital servos hold their last position without pulses.
- Second stop at grip height (run 20261209_145216, only the approach reading): tag correction (+5.1, +1.4, +6.9) mm;
  the tags put the grasp point (+7.9, -0.3, +3.5) mm from the piece's middle, from 6 tags, and the lens 65 mm above
  the mat. Tico: pads 26 and 23 mm above the mat; the piece centered across, the cone's tip between the jaw tips.
- By the tags the gripper axis is 57 deg below level and the camera axis 78 deg (bracket 20 deg, fitted 21.3), and
  the lens sits right above the jaw tips (same distance from the base). In Tico's side photograph the lens is about
  14 mm farther from the base than the tips and about 44 mm above them. Put into frame 5, the jaws are about 15 mm
  farther back along the gripper axis from the lens than the drawing's lens position (29.2, -0.8, -45.2) says.
- The camera opened in YUY2 although MJPG was asked for; the lens file was made with MJPG asked for. Whether the
  two modes frame the picture alike on this camera is not known.
- Gripper against the arm CAD (Tico, ruler, about +-2 mm): palm plate front edge to the aluminium finger tips, jaws
  closed, 59 mm (CAD 62.5); palm plate front edge to below the lens front centre 19 mm (CAD 17.3); lens front centre
  above the palm plate 27 mm (CAD 26.2). Lens front to closed tips along the gripper: 40 mm against the CAD's 45:
  the real tips are about 5 mm nearer the lens than the CAD and the jaw model put them. The lens position fitted
  from the grasp stop (z5 -34.7, 10.5 mm nearer the tips than the drawing) is about twice that.
- With MJPG the ELP frames 640 x 480 12.7 % larger than with YUY2 (13 tags in both look pictures); every lens file
  and fit so far was made in YUY2, the format the camera gave when MJPG was asked for.

