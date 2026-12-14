# Joint sweeps, Sir Pinch-a-lot, 2026-11-27

Section 4d of `notebooks/precision_stage0.ipynb`, ELP camera (f 465.6 px), AprilTag 5 x 6 board on 9.25 mm
plexiglass, center about (300, 0) mm.

- `20261127_184035_sweeps.json`: armprec 0.5.1, sweep pose (-0.2, 119.7, -97.4, -67.3, 0); sweeps of 19, 16,
  10 and 10 degrees (base, shoulder, elbow, wrist).
- `20261127_202105_sweeps.json`: armprec 0.5.2, sweep pose (-1.6, 133.0, -108.5, -64.5, 0); sweeps of 24, 20,
  16 and 18 degrees. The values now in `configs/rot3u_sir_pinch_a_lot_revB/robot_config.h` come from this run.

Each file is a list of stops: joint, direction, commanded angle, the five pulses, the camera's pose against the
board (4 x 4, mm) and the reprojection error. Results: `docs/observations.md`, "Joint sweeps from one board
placement". To reproduce with the config as it was before this run, check out the commit before it and run
`armprec.cpa.analyze` on the file with the sweep pose above and `board_thickness_mm=9.25`.
