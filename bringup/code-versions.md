# Code versions and open gaps

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](README.md)

The stage pages were written for exactly the code listed here. When a program gets a new version,
its row and the stage pages that use it are updated together (see [maintaining.md](maintaining.md));
a test compares the version numbers in this table with the source files and fails when they differ.

## 1. The table

"Pinned commit" names one exact state of a repository. `this` means the repository this guide is in;
for it, `28efaeb` is the state of the code just before version 0.1.0 of the guide was added.

| Code | Repository | Path | Version | Pinned commit | Stages | What has been run |
| --- | --- | --- | --- | --- | --- | --- |
| `servo_tester` | this | `firmware/servo_tester/servo_tester.ino` | 3.0 | 28efaeb | 0, 3, 4 | Compiled for the Mega; PC tests with a simulated servo board. v3.0 NOT YET RUN ON HARDWARE. v2.3 (same `SCAN`, `START`, `GO`, `LIM`, `JOG`, `SWEEP`) run on a bench servo and on Sir Pinch-a-lot, 2026-09-20 |
| `ik_demo` | this | `firmware/ik_demo/ik_demo.ino` | 1.2.0 | 28efaeb | 5, 6 | Compiled for the Mega; PC tests against an independent model. v1.2.0 in full not yet run on hardware. v0.4 ran Robot Demo 3 on Sir Pinch-a-lot, 2026-10-11; v1.1's Python link ran with the arm, 2026-10-25 |
| `touch_refit.py` | this | `tools/touch_refit.py` | none | 28efaeb | 5 | PC tests. The 2026-10-11 touch test was fitted with an earlier script of the same method |
| `rot3u_kin.py` | this | `tools/rot3u_kin.py` | none | 28efaeb | 4 | PC tests; the repository's tests use it as the independent model |
| Config templates | this | `configs/templates/robot_config_template.h` | format 1 | 28efaeb | 2, 5 | Compile into `ik_demo` in the PC tests |
| `rot3u_host` and the Python console | this | `host/rot3u_host/__init__.py` | 0.2.2 | 28efaeb | 6 | Serial link run with the arm, 2026-10-25. Its simulator is not available |
| Calibrate Camera web page | this | `tools/calibrate-camera/index.html` | 1.0.0 | 28efaeb | 7 | PC tests with a sample photo. Not yet run with a real camera |
| AprilTag checkerboard | this | `tools/apriltag-checkerboard/v1.0.0/checkers_board.py` | 1.0.0 | 28efaeb | 7 | PC tests. Not yet printed and used |
| `servo_bridge` | this | `studies/arm-precision/firmware/servo_bridge/servo_bridge.ino` | 0.6 | 744e2f1 | 8, 9 | v0.1 ran the tracking of 2026-11-15. v0.3 drove the arm for the measurements of 2026-11-22; its input shaping not yet run on an arm. v0.4 (built-in limits 400-2600 us) runs on Sir Pinch-a-lot. v0.5 (`MAG`: electromagnet on channel 6) switched the magnet on the bench (Tico). v0.6 (magnet heat limit: 60 s on, 50 % duty) PC tests only, not yet run on an arm |
| `armprec` and `precision_stage0.ipynb` | this | `studies/arm-precision/armprec/__init__.py` | 0.9.23 | 44fa97a | 9 | Sections 3 to 6 ran on Sir Pinch-a-lot, 2026-11-22, with 0.3.3; checks 4b and 4c the same day; joint sweeps (4d) 2026-11-27 with 0.5.1. 23 tests on a simulated arm |
| `rot3u_demo4` (copy used by `armprec`) | this | `studies/arm-precision/rot3u_demo4/__init__.py` | 0.3.5 | 28efaeb | 9 | Used by the run above |
| `gravbacklash` | this | `studies/gravity-backlash/gravbacklash/__init__.py` | 0.1.0 | 28efaeb | 9 | Calculated only; backlash and stiffness are placeholders. NOT YET RUN ON HARDWARE |
| Tracking notebook and `rot3u_demo4` | `ticohannan/rot3u-finalproject` | `demo4/demo4_tracking.ipynb` | 0.3.0 | 32ee5df | 8 | v0.1 tracked with base and wrist on Sir Pinch-a-lot, 2026-11-15. v0.3 on the PC simulator only |
| Color picker | `ticohannan/camera-color-picker` | `notebooks/color_picker.ipynb` | 0.2.0 | 049873f | 7, 8 | Tests on Linux with a test pattern. Used on Windows with the gripper camera for the captures of 2026-11-15 |

## 2. Getting exactly these versions

To put a repository in the state a row names (WinPython Command Prompt, inside that repository's
folder):

```
git fetch
git checkout 28efaeb
```

with the row's pinned commit. `git checkout main` returns to the newest version. Your own files in
`configs\<your_robot>\` are new to git and are not touched by either command; if you edited a tracked
file, git will say so and refuse until you commit or set the change aside (`git stash`).

Normally you do **not** need this: the newest version of this repository carries a guide that matches
its own code. The pinned commit is for going back to what a page was written against when something
no longer matches.

## 3. Open gaps

Things the guide needs that do not exist, have not been run, or do not agree with each other.

| ID | Stage | Gap | Effect on a newcomer |
| --- | --- | --- | --- |
| G-1 | 3, 4 | `servo_tester` v3.0 has not been run on hardware. Its mapping commands (`JT`, `LO`, `HI`, `PT...`, `FIT`, `WIG`, `EXPORT`) are tested on a PC only | The first arm through stages 3 and 4 is also the first test of the program. Go slowly |
| G-2 | 3, 4 | Only MG996R servos have been used. The `FIT` warning for an "unusual slope" expects 10 to 11.5 µs per degree; a servo with a wider travel will trip it | A correct fit may print a warning. No other servo's limits or slope are on record |
| G-3 | 6 | No program reads the placement log and prints the summary | The summary is done by hand in a spreadsheet |
| G-4 | 8 | The tracking notebook lives only in `rot3u-finalproject`, a temporary repository, and was written for `rot3u_demo4` 0.3.0; this repository carries 0.3.3 without the notebook | Two downloads; the stage points at another repository that will go away |
| G-5 | 6 | The Python console's simulator (`PORT = "SIM"`) is not available | The console can only be tried with a real board |
| G-6 | 5 | `firmware/ik_demo/robot_config.h` (the file beside the sketch) still holds Sir Pinch-a-lot's elbow slope from before the 2026-11-22 correction; `configs/rot3u_sir_pinch_a_lot_revB/robot_config.h` has the new one | None for a new arm (you copy your own file in). For Sir Pinch-a-lot: copy the `configs` file before uploading |
| G-7 | 9 | Sag has not been measured; the gravity model's backlash and stiffness are placeholders; an arm file for the model can only be made from a CAD mass model | Stage 9.8 offers a rule of thumb only |
| G-8 | 9 | Sir Pinch-a-lot has not passed stage 9's checks: the shoulder shows an offset of about −8° in the camera fit and the pitch angle check reads 0.94 | The example at the end of stage 9 is of an unfinished stage |
| G-9 | 10 | Stage 10 is a plan | Nothing to run |
| G-10 | all | No arm has gone through the guide from stage 0. Sir Pinch-a-lot reached each stage by an earlier route; the second arm (Don Pinzas) is not mapped | Directions may have holes that only a first full pass will show |
| G-11 | 1, 2, 4 | The figures are drawings. There are no photos of where to put the ruler, the level, or the chord card on a real arm | Harder to match the page to the arm |
| G-12 | 7 | The color picker's own README says it has not been run on Windows with a real camera; it has been since | A reader of that README may be misled |
| G-13 | 4 | The chord check is worked by hand; no program takes the two numbers and prints the corrected `US0` and `USPD` | One formula to apply by hand |
| G-14 | 9 | The collision boxes used in stage 9 are from one arm's CAD | On another build the checks may pass a move that touches, or refuse one that is clear |
