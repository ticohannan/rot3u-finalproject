# Arm precision study

How exactly a ROT3U arm with MG996R servos can put its gripper somewhere, measured with its own gripper camera
looking at a printed AprilTag board. The numbers decide what the checkers final project can promise (square size,
piece size, whether each move needs a camera correction before contact). Design, plan and requirements:
`docs/design.md` (DD-PREC).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause (see `LICENSE`).

| Folder | What it holds |
| --- | --- |
| `armprec/` | The study's package: printable targets and camera pose (`targets`), camera calibration (`intrinsics`), camera mount, board place, joint offsets and the angle check (`kinecal`), measurement poses (`ik`), runs, statistics and dead bands (`trials`), collision checks (`safety`), the notebook's session (`session`), simulated board camera (`simcam`), block and ball following (`follow`), its start / pause / stop panel (`followpanel`), object color from the gripper camera (`colorcal`), the checkers play mat as a target (`playmat`), the jaws as numbers (`gripper`), a checkers piece's place from one picture (`piecevision`), pick and place with measurement (`pickplace`), simulated pieces (`simpiece`) |
| `rot3u_demo4/` | Robot Demo 4's package (link to `servo_bridge`, camera, robot numbers from `robot_config.h`, geometry, simulator), copied from `rot3u-finalproject/demo4` 0.3.0 |
| `firmware/servo_bridge/` | The sketch the notebook drives (v0.3: the robot's limits come from the host) |
| `notebooks/precision_stage0.ipynb` | Stage 0 (camera calibration, board, mount and offsets) and a first repeatability run (Stage 1). `TARGET = "playmat"` measures against the checkers play mat at its game place, at the game's own poses, and reports the error in the game's board coordinates |
| `notebooks/block_follow.ipynb` | Block following: Robot Demo 4 with one joint more at a time (base; + wrist pitch; + shoulder; + elbow) and a set distance from the block; samples the block's color itself, measures the arm's sway and switches on input shaping. Not yet run on hardware |
| `notebooks/ball_follow.ipynb` | The same with a 25 mm red ball, a switch between the straight camera bracket and the 20° one (`CAMERA_TILT_DEG`), and a panel with Start / Pause / Resume / Stop and live sliders for the gains. Not yet run on hardware |
| `notebooks/pick_place.ipynb` | Picking up, carrying and releasing S40 checkers pieces on the play mat, measured by the gripper camera at every step: a clearance sweep above the mat, mat found again, gripper calibration on a piece, one move, a tour over all 32 dark squares, carry distance and tilt, kings; runs in the background with Start / Pause / Resume / Stop / Mark. First runs on the arm 2026-12-07 (sections 2, 4 and R; see `docs/observations.md`); the clearance sweep and the picks are not yet run on hardware |
| `runs/` | Saved hardware runs with their raw data and a short report each |
| `docs/observations.md` | What the cameras, servos and joints have been measured to do, run by run |
| `tools/` | `analyze_run.py` (re-analyze a saved run without the arm), `make_envelope.py` (collision boxes from the CAD), `make_precision_notebook.py`, `make_follow_notebook.py`, `make_ball_follow_notebook.py` and `make_pick_place_notebook.py` (write the notebooks: edit these, not the `.ipynb`) |
| `tests/` | `python tests/run_tests.py` |

**Status:** Stage 0 and Stage 1 run on Sir Pinch-a-lot with the ELP camera on 2026-11-22 (WinPython 3.12;
`runs/2026-11-22_elp`): repeatability measured; the kinematic calibration is not usable yet (pitch angles read
0.83 × commanded: joints or lens, see `docs/observations.md`). Tests on Linux, Python 3.13, OpenCV 5.0.

## Install (Windows, WinPython 3.12)

Wheels only; no Visual C++ build tools needed.

1. In the **WinPython Command Prompt**, go to this folder in your clone of the repository, for example:
   ```
   cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks\rot3u-robots\studies\arm-precision
   ```
2. `pip install -e .` (numpy, opencv-python, matplotlib, pyserial, ipywidgets).
3. Upload `firmware/servo_bridge/servo_bridge.ino` to the Mega; close the Serial Monitor.
4. Open `notebooks/precision_stage0.ipynb` in Jupyter and follow it from the top. Each section says what it does
   and whether to run it. `PORT = "SIM"` runs it on the simulator first.

Results (`notebooks/results/`) stay on the laptop; copy the ones worth keeping into `results/` deliberately.

