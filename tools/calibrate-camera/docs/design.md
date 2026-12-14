# Calibrate Camera web tool — design (DD-CALCAM)

**Version:** 1.0.0
**Status:** ACTIVE — tested on the PC only (see §7)
**Updated:** 2026-11-16
**Applies to:** `tools/calibrate-camera` 1.0.0 (`index.html`, `src/`, `python/calcam.py`)

Self-contained: nothing outside `tools/calibrate-camera` is needed to build, test or use it.

## 1. Purpose

A camera calibration from one photo and hand-measured points, usable without MATLAB, on a laptop or a
tablet, with or without a camera attached; and the numbers a ROT3U gripper camera needs: focal length,
field of view, lens distortion, a pixel-to-table map, and the camera's place on the gripper.

It starts from *Calibrate Camera with one Photo (Linear Method)* v1.2.0 (Aaron T. Becker's Robot Swarm
Lab), whose three MATLAB files it reproduces, and adds what using that tool and the arm's camera showed
to be missing.

## 2. Where the additions come from

| Observation | Source | Answer in this tool |
| --- | --- | --- |
| A wrong click meant clicking all 60 points again | Use of `gather3Ddata.m` | Adjust mode: drag or nudge one point; edit one world line; clicks kept (CAL-5) |
| Nothing said which points fitted badly; found by hand that one group was 55 px off and the error grew toward the edges | Room photo, 60 points, RMSE 34 px | Checks and per-rectangle error table (CHK-2, CHK-3) |
| Many corners shared between rectangles; labels copied | Same data | Reported; repeated corners clicked once (CHK-2, CAL-6) |
| The linear method cannot model lens distortion and does not minimise pixel error | Same data, run through this tool's solver with the principal point taken as the centre of a 4000 × 3000 photo (the orthocenter was not available): refinement alone 34 → 23 px, with k1 21 px; the rest is measuring and clicking error | Refinement with k1, k2 (REF-1..3) |
| `calibrateCamera.m` loads `CameraCalP1Data.mat` for every photo; needs `plotCamera` (toolbox) | Reading and running the script | Files named after the photo; own 3D view; README §4 |
| `fxe`/`fye` drawn on the wrong axes | Synthetic camera with non-square pixels: 85 px error from the drawing alone | Original drawing kept as default, consistent pairing everywhere after step 5 (CAL-3) |
| Mixed unit labels (cm data, mm axis labels) | The scripts | One unit selector (mm, cm, in) |
| Gripper camera mounted upside down; picture flipped both ways in the color picker | Demo 4 capture files (`flip_h`, `flip_v` true) | Turn the picture, flips first then rotation; single flip refused as a mirror image (PHO-2, CHK-1) |
| Driver delivered YUY2 at 7.6 frames/s when MJPG 1280 × 720 at 30 was asked | Demo 4 capture files | Camera panel shows the size and measured rate that arrive (PHO-1) |
| Two cameras on the laptop; the wanted one is index 1 | Demo 4 notebook | Choose by name, remembered (PHO-1) |
| Focal length never measured (`f_px_measured: null`; 720 px at 640 wide is an estimate) | Demo 4 profile and `geometry.CameraMount` | Step 8: focal length, field of view, pixels per degree at any width (ROB-1) |
| "The camera's frame in DH frame 5" wanted for Stages B and C; values are from CAD | Demo 4 plan §12, §16 | Step 8: mount from a calibration and the pose (ROB-3, ROB-4) |
| "The camera can build the map itself from four marks (a homography)" | Demo 4 plan, decision 9; checkers on a board | Step 7: plane map, also at a piece's height (PLN-3, REF-4) |
| A printed AprilTag checkerboard exists; it is flat | `tools/apriltag-checkerboard` | Ready point list and a flat-target method (PLN-1, PLN-4..6) |
| Work happens in Python (Jupyter) and partly in MATLAB | Both courses' tools | MAT-files both ways, script, camera file, `calcam.py` (MAT, EXP, PY) |
| No laptop at hand; a tablet is | — | Touch use: finger aim, pinch, arrows, device camera app (UI-13) |

## 3. Camera model

World point **w**, camera position **C**, rotation **R** (world → camera; rows are the camera's x (down the
picture), y (left) and z (forward) axes in world coordinates):

```
c = R (w − C)        x = c_x / c_z      y = c_y / c_z      r² = x² + y²      s = 1 + k1 r² + k2 r⁴
row = o_r + f_r · x · s          column = o_c − f_c · y · s
```

Pixel centres are at 1..W and 1..H (MATLAB). The linear method gives `fxe` = f_r and `fye` = f_c. The
OpenCV form is K = [[f_c, 0, o_c − 1], [0, f_r, o_r − 1], [0, 0, 1]], R_cv = [−R₂; R₁; R₃] (rows), t = −R_cv C,
dist = [k1, k2, 0, 0, 0].

## 4. Requirements

### Original functions

| ID | Requirement |
| --- | --- |
| CAL-1 | The linear method is `calibrateCamera.m` line for line: same A matrix, smallest singular vector, sign rule for k, orthogonalisation, least squares for T_z and f, `T_est = −Rᵀ[T_x, T_y, T_z]`. On exact data it returns the camera exactly |
| CAL-2 | The orthocenter step is `findOrthocenter.m`: three pairs of lines, three vanishing points, orthocenter of their triangle; clicks kept on the photo |
| CAL-3 | Step 5 draws with the original formula by default; an option and everything after step 5 pair `fxe` with rows and `fye` with columns |
| CAL-4 | Sensitivity: calibrate on subsets from 8 points to all, at evenly spaced sizes; report RMSE of rows, columns and distance and the variance of distance over all points |
| CAL-5 | A single click or world line can be changed without redoing the others |
| CAL-6 | A world point with the coordinates of an earlier one takes that point's click (can be switched off); undo removes a click together with the fills after it |

### Photo

| ID | Requirement |
| --- | --- |
| PHO-1 | Photo from a file, from a connected camera chosen by name (choice remembered, size selectable, self-timer, actual size and measured frame rate shown), or from the device's camera app. Every camera failure is explained with what to do, and upload always remains |
| PHO-2 | The picture can be rotated in quarter turns and flipped; order "flips first, then rotation". A single flip is reported as a mirror image. Turning clears clicks |

### Check and refine

| ID | Requirement |
| --- | --- |
| CHK-1 | A mirrored photo or left-handed axes is reported (scene behind the camera, or camera under a flat target) |
| CHK-2 | Reported in words: repeated coordinates, repeated labels, coplanar or nearly flat points, small image coverage, focal lengths differing by more than 10%, error growing with distance from the principal point |
| CHK-3 | Rectangles whose mean error is over 2.5 times the median (and over 5 px) are named with their error |
| REF-1 | Levenberg-Marquardt on the pixel error from the linear start; options: square pixels, principal point, k1, k2. Recovers a known distorted camera |
| REF-2 | Refinement never returns a larger error than it started with |
| REF-3 | Refused when 2 × points < unknowns + 2 |
| REF-4 | Pixel → viewing ray and pixel → point on a plane z = h, with distortion removed |

### Planes

| ID | Requirement |
| --- | --- |
| PLN-1 | Point list for the printed AprilTag checkerboard v1.0.0 (20 cm board, tags centred in their borders or bare) |
| PLN-2 | Coplanar point sets are recognised |
| PLN-3 | Plane map from 4 or more clicked points on a plane: homography both ways, fit error; horizontal planes keep world x, y |
| PLN-4 | Flat-target calibration: focal length (square pixels, given principal point) and pose from one homography |
| PLN-5 | Planes of any orientation |
| PLN-6 | A flat target seen straight on is refused with the reason |
| PLN-7 | A flat-target result can be refined |

### Robot

| ID | Requirement |
| --- | --- |
| ROB-1 | Field of view (horizontal, vertical, diagonal), pixels per degree, scale at a distance, focal length at another width |
| ROB-2 | OpenCV K, dist, R, rvec, t reproduce the projection in 0-based pixels |
| ROB-3 | ROT3U forward kinematics with the conventions of `docs/robots/rot3u.md` |
| ROB-4 | Camera mount in DH frame 5 (`pos_5`, `up_5`, `right_5`, `f_px`, `ref_width`) from a calibration, the joint angles and the world frame's place in the base frame |

### Files

| ID | Requirement |
| --- | --- |
| MAT-1..3 | Read Level 5 MAT-files, compressed or not: numeric arrays of any stored type, char, cell; skip what is not supported; refuse `-v7.3` with the remedy |
| MAT-4..6 | Write `<photo>Data.mat` (rcVal, DataXYZ, DataW, imageFilename), `<photo>Ortho.mat` (orthoc 2 × 1, imageFilename), `<photo>Param.mat` (T_est, R_est, fxe, fye, oc, or, imageFilename), readable by another reader |
| EXP-1..3 | MATLAB script, `DataW` block, points CSV; unfinished data says what is missing |
| EXP-4 | Python text runs as written and reproduces the pixels |
| PY-1..5 | `calcam.py`: load camera file or session, project, pixel → plane, position, rvec, NumPy port of the linear method, scaling; agreement with `cv2.projectPoints` |
| SES-1 | A session file restores everything, photo included; the browser keeps everything but the photo between visits |

### Use

| ID | Requirement |
| --- | --- |
| UI-13 | Usable by touch: one-finger aim with an offset crosshair and magnifier, pinch zoom, two-finger move, arrow buttons; no sideways scrolling of the page at 390 px and 800 px widths |
| UI-14 | Each step carries its own directions; a Guide tab holds the whole procedure, the measuring advice, the fault table, the conventions |
| UI-15 | One self-contained file; no network access; nothing leaves the browser |

## 5. Decisions

| # | Decision | Why |
| --- | --- | --- |
| 1 | One page for desktop and tablet, not a separate tablet version | The steps and figures are the same; only pointing differs, and that is handled per pointer type. One file to keep correct |
| 2 | The MATLAB conventions are the page's own conventions; OpenCV's appear only in exports | Results can be compared with MATLAB number for number |
| 3 | The original linear result is always shown unchanged; refinement is separate and optional | The linear result is what the course material describes; the refined one is what a robot needs |
| 4 | Built file committed (`index.html`) | It can be downloaded and run with nothing installed; the tests fail if it is stale |
| 5 | No AprilTag detector in this version | Clicking 24 points takes a few minutes; a detector is a large dependency |
| 6 | MAT-files written uncompressed, Level 5 | Every MATLAB since R14 and SciPy read them; no compressor needed in the page |

## 6. Tests

`python tests/run_tests.py`. IDs in the output match the requirement IDs.

| Test file | Checks |
| --- | --- |
| `tests/core.test.js` | CAL-1..4, REF-1..4, PLN-1..7, CHK-1..3, ROB-1..4 on synthetic cameras with known answers |
| `tests/make_fixtures.py`, `tests/io.test.js` | MAT-1..5, EXP-1..3 (fixtures written by SciPy) |
| `tests/check_outputs.py` | MAT-6, PY-1..5, EXP-4 (SciPy, NumPy and OpenCV read what the JavaScript wrote) |
| `tests/ui_test.py` | The page in a headless browser: every step (UI-1..9), CAL-5, CAL-6 (UI-10, UI-11), PHO-2 (UI-12), SES-1 (UI-7, UI-8), UI-13; skipped without Playwright |
| `python build.py --check` | `index.html` equals the build of `src/` |

Not covered by a test: PHO-1 (needs a camera), UI-14 (text).

## 7. Status

Tested on the PC (Linux, Node 22, Python 3.13, headless Chrome 153): all 76 checks pass.
Not yet run: with a real camera, on a real tablet or phone, in MATLAB (the MAT-files and the script),
on WinPython 3.12, with a photo from the gripper camera. The mount calculation (ROB-4) has only been
checked against a simulated mount.
