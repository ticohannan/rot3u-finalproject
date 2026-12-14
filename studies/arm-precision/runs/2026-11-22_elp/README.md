# Run 2026-11-22, ELP camera: Stage 0 and Stage 1 on Sir Pinch-a-lot

`notebooks/precision_stage0.ipynb` with armprec 0.3.3, the ELP-USBFHD01M-L21 on elp_camera_bracket rev 1.4,
the 5 × 6 tag board (30 mm tags, 8 mm gaps, ids 100-129) on plain paper taped to the table, its near tag edge
130 mm from the waist axis. Camera settings: 640 × 480, rotate 180°, starting mount (35, 0, −55) mm.

## Files

| File | What |
| --- | --- |
| `20261122_192018_precision.json` | the notebook's summary: board found, intrinsics, kinematic calibration (free board), repeatability table |
| `20261122_192018_raw.json` | measurement poses, section 4's tag views (board and image points), section 5's camera poses |
| `20261122_192018_repeat.jsonl` | section 6, one line per visit: commanded and reported pulses, camera pose, frame noise |
| `20261122_192018_link.csv` | every line sent to and received from servo_bridge v0.3, with host time |
| `camera_elp_640x480.json` | the lens calibration (K, distortion) |

Reproduce the numbers below: `python tools/analyze_run.py runs/2026-11-22_elp --config
../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h`.

## Results

| Section | Result |
| --- | --- |
| 3. Board found | x 211, y 7 mm, turned −86° (26 tags; reprojection 11.5 px with the nominal lens); 21 measurement poses |
| 4. Lens | f 473 px, center (305, 251), k1 −0.36, k2 0.11; 1.34 px rms over 29 views (1 of 30 skipped, 5 tags) |
| 5. Calibration, board flat on the table | 5.84 mm rms, worst 11.3; camera at (32.9, −15.0, −76.3) mm in frame 5; shoulder −5.8°, elbow −7.3° |
| 5. As run (board free) | 5.54 mm rms; the board came out 38 mm above the table: rejected |
| 5. Angle check | base 1.014 ×, pitch 0.832 × the commanded change (not yet known: joints or lens) |
| 6. Same direction | 1.05 mm rms |
| 6. Between directions | 8.1 mm mean, 10.0 worst |
| 6. All visits | 3.8 mm rms, 95 % within 5.3 mm |
| 6. Half dead bands | base 3.7, shoulder 7.3, elbow 9.8, wrist 6.0 µs; they explain the scatter down to 1.5 mm rms |

Two of the four repeatability poses lost their "all from above" visits: the approach point came within 10 mm of
the base cylinder, so those poses have 9 visits instead of 12. Later versions choose repeatability poses whose
approach points are all clear.

## What it says

- Arriving from the same direction, the grasp point repeats to about 1 mm; the direction of arrival moves it by
  up to 10 mm. The dead bands of the four joints account for most of that.
- The kinematic calibration is not usable yet: either the pitch joints' µs/deg slopes or the lens's field of
  view is off by about 17 %. Next: settle that with a level on the gripper or a ruler in front of the camera,
  then recalibrate (lens views at more tilt, or the slopes in `robot_config.h`).
- Camera-measured distances along the line of sight carry the same uncertainty (up to about 20 %), so the mm
  figures above are good to about that; the ratios (same direction against between directions) are not affected.

**Refit after the elbow chord check (2026-11-22).** The elbow turned 1.060 × its configured slope; with the
corrected slope in `robot_config.h`, `tools/analyze_run.py` gives a calibration residual of 4.07 mm rms (was
5.84), the camera at (30.1, -2.7, -59.5) mm in frame 5 (bracket design (35, 0, -55)), elbow offset +1.1°,
shoulder offset -8.2°, pitch check 0.94, error against the model 4.05 mm, same-direction repeatability 1.02 mm.

Details and the other observations: `docs/observations.md`.
