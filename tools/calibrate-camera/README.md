# Calibrate Camera with One Photo (web tool)

**Version:** 1.0.0
**Updated:** 2026-11-16

Finds where a camera was, which way it pointed and its focal length, from **one photo** and points you
measured with a tape. It runs in a web browser from a single file, [`index.html`](index.html), with no
installation and no MATLAB. Nothing is uploaded: the photo stays in the browser.

It is a browser version of *Calibrate Camera with one Photo (Linear Method)* v1.2.0 by Aaron T. Becker's
Robot Swarm Lab ([MATLAB File Exchange 73079](https://www.mathworks.com/matlabcentral/fileexchange/73079)):
the same steps, the same numbers and the same figures, with additions for the gripper camera of a ROT3U arm.

| Version | Date | Change |
| --- | --- | --- |
| 1.0.0 | 2026-11-16 | First version in this repository: the three MATLAB steps (points, orthocenter, calibration) and the sensitivity plot; checks on the data; refinement with lens distortion; flat-target method; plane map; robot camera summary and mount; MATLAB and Python import and export; touch-screen use |

## 1. Run it

| Where | How | Camera button | Upload a photo |
| --- | --- | --- | --- |
| A computer | Download `index.html` (on GitHub: open the file, then **Download raw file**) and double-click it. Chrome, Edge or Firefox | works | works |
| A phone or tablet, file copied to it | Copy `index.html` to the device and open it with the browser | usually not (see below) | works; **Take a photo with this device** opens the device's camera app |
| A phone or tablet on the same Wi-Fi as a computer | On the computer, in this folder: `python -m http.server 8000`. On the tablet open `http://<computer's address>:8000/` | no (browsers allow cameras only on https or localhost) | works, and so does the device's camera app |
| GitHub Pages | Only if the repository is public (or the account has Pages for private repositories) and Pages is switched on: **Settings → Pages → Deploy from a branch → main, / (root)**. The page is then at `https://<user>.github.io/<repository>/tools/calibrate-camera/` | works (https) | works |

GitHub does not run a page straight from the file view of a repository, and `raw.githubusercontent.com`
serves it as text. While `rot3u-robots` is private without Pages, use one of the first three rows.

The page opens with the sample photo and its 52 points loaded, so every step can be tried before using
your own picture. The **Guide** tab inside the page repeats what follows in short form, and every step
has a fold-out with directions.

## 2. The steps

| # | Step | You do | You get |
| --- | --- | --- | --- |
| 1 | Photo | Upload a photo, take one with a connected camera (choose it by name, choose the size, self-timer), or use the device's camera app. Turn it if the camera is mounted upside down | The picture, its size, what the camera really delivers |
| 2 | World points | Type `x, y, z, label`, four lines per rectangle; or paste the `DataW` rows of `gather3Ddata.m`; or pick a ready list (sample, printed AprilTag checkerboard) | A 3D preview to check the entry |
| 3 | Click points | Click each point in the photo in list order. Zoom, magnifier, undo, drag to adjust, half-pixel arrows | `rcVal` |
| 4 | Orthocenter | Mark two lines in each of three directions at right angles | The principal point (o_r, o_c) and the triangle figure of `findOrthocenter.m` |
| 5 | Calibrate | Nothing | `T_est`, `R_est`, `fxe`, `fye`, the red and blue figure of `calibrateCamera.m`, a 3D view with the camera |
| 6 | Check and refine | Read the checks; press **Refine** if wanted | Which rectangles fit badly and why; a refined camera with lens distortion k1, k2 |
| 7 | Plane map | Choose a surface | Coordinates on that surface for any pixel, distances between two taps, a top-down view, the homography matrix |
| 8 | Robot camera | Enter the arm pose (optional) | Field of view, pixels per degree, the camera's place on the gripper as a `CameraMount(...)` block |
| 9 | Sensitivity | Press **Run** | Error against the number of points used (plot, table, CSV) |
| 10 | Import and export | Choose a format | MATLAB `.mat` files and script, camera file and Python text, CSV; MATLAB files and sessions read back in |

Work is kept in the browser between visits (everything except the photo). **Save session** writes one
`.json` file with everything, photo included; **Load session** opens it on any device.

### Measuring and clicking well

- The linear method needs 8 points that are **not all in one plane**; 28 or more is better. Use several
  heights, something tall, and spread the points to the edges of the picture.
- The world axes must follow the right-hand rule (z up: y is a quarter turn counter-clockwise from x, seen
  from above).
- Measure to the feature you will click. Keep one corner order for all rectangles.
- A corner listed twice is clicked once; the page fills in the repeat (this can be switched off).
- To fix one click: step 3, **Adjust**, drag the point or select it and use the arrows (0.5 pixel each;
  arrow keys also work, Shift for 5 pixels). To fix one measurement: edit the line in step 2. Clicks are kept.

### Step 6 in more detail

The checks run on their own and say, in words: points repeated or flat or bunched; the two focal
lengths disagreeing; the error growing toward the picture edges (lens distortion); rectangles that fit
much worse than the others (named, with their error); the scene coming out behind the camera (a mirrored
photo or left-handed axes).

**Refine** starts from the linear answer and minimises the distance between clicked and reconstructed
points (Levenberg-Marquardt). Options: square pixels (one focal length), principal point free, radial
distortion k1 and k2 (OpenCV's definition). It reports the error before and after. Use few options when
there are few points. The refined camera is used in steps 7, 8 and 10 when its box is ticked. Step 5
always shows the original method, unchanged.

### Flat targets

When all the points lie in one plane (a board on a table), the linear method cannot work. The page then
uses a flat-target method: a homography, square pixels and the principal point give the focal length and
the pose. Tick **Use the photo centre** in step 4 (a flat target has no third direction for an
orthocenter; the page does this by itself if you do not), and photograph the target from a slant of 20°
or more: seen straight on, a flat target says nothing about the focal length, and the page says so.

## 3. Use with a ROT3U gripper camera

1. **Same camera, same picture size** as the tracking code uses. In step 1 the camera panel shows the size
   and frame rate that actually arrive; on Windows a driver may deliver something other than what was asked.
2. **Upside-down mounting:** turn the picture in step 1 the same way as in the color picker (both flips
   are a half turn). A single flip is a mirror image; the page warns and the calibration would fail.
3. **World frame on the table.** Either mark a frame on paper and measure boxes of different heights, or
   use the printed board from [`tools/apriltag-checkerboard`](../apriltag-checkerboard): in step 2 choose
   *AprilTag checkerboard*. Its frame: origin at the board corner next to tag 3, x toward tag 2, y toward
   tag 1, z up; the list holds the board corners, the middle 4 x 4 squares and the outer corners of the four
   tags' black frames (24 points). Check a printed square with a ruler first (2.5 cm).
   Two or three boxes of known height standing on the board, added as rectangles, make the result firmer.
4. **Focal length and field of view:** step 8, first table. `f_px` at 640 pixels wide is what
   `rot3u_demo4.geometry.CameraMount` asks for. Pixels per degree is the number to compare with the image
   Jacobian the tracker measures.
5. **Board coordinates of a pixel:** step 7. For a piece of height h, set the surface to *from the camera*
   and the height to h; otherwise the position is off by h × tan(viewing angle).
6. **Camera position on the gripper:** step 8, right side. Enter the link lengths, the joint angles of the
   pose the photo was taken in (conventions of [`docs/robots/rot3u.md`](../../docs/robots/rot3u.md)) and
   where the world frame sits in the base frame. The block at the bottom is ready to paste:
   `geometry.CameraMount(pos_5=..., up_5=..., right_5=..., f_px=..., ref_width=...)`. Repeat in two or three
   poses; the answers should agree within a few millimetres.

The focal length scales with picture width only between sizes of the same shape. A 16:9 mode usually
crops the sensor differently from a 4:3 mode: calibrate each.

## 4. MATLAB

**From the page to MATLAB.** Step 10, **Download .mat files** writes `<photo>Data.mat`, `<photo>Ortho.mat`
and `<photo>Param.mat` with the same variables `gather3Ddata.m`, `findOrthocenter.m` and
`calibrateCamera.m` save. Put them in the folder with the photo; `calibrateCamera('<photo>.jpg')` then
runs without any clicking. Two things in `calibrateCamera.m` v1.2.0 to know about:

- line 59 loads `CameraCalP1Data.mat` whatever the photo is called. Change it to
  `load([imageFilename(1:end-4),'Data.mat'], 'rcVal','DataXYZ','DataW')`;
- `plotCamera` needs the Computer Vision Toolbox. Without it, comment that line out.

**Script (.m)** is the same data as text, plus the camera in use and four lines that project the world
points and print the error. **DataW block** is for pasting into `gather3Ddata.m`.

**From MATLAB to the page.** Step 10, **Import**: choose `...Data.mat` and `...Ortho.mat` (several files
at once is fine). Clicks, points, labels and the orthocenter appear; load the photo in step 1. Files saved
with `-v7.3` cannot be read; save with `-v7` (the default).

## 5. Python

`python/calcam.py` (NumPy only) reads the **Camera file (.json)** or a saved session:

```python
import calcam
cam = calcam.load("photo-camera.json")
uv  = cam.project([[10, 20, 0]])                 # world -> pixels, 0-based (u right, v down)
xyz = cam.pixel_to_plane([[320, 240]], z=0.0)    # pixels -> world points on the plane z = 0
cam.K, cam.dist, cam.rvec, cam.t                 # ready for cv2.projectPoints, cv2.undistort, ...
cam.fov_deg(); cam.scaled(640)                   # field of view; the same camera at another width
calcam.tsai(rcVal, DataXYZ, orthoc)              # the linear method itself, with MATLAB's conventions
```

**Python (.py)** in step 10 is a self-contained text with the same arrays and two functions, for pasting
into a notebook cell.

## 6. Conventions

| Item | The page and MATLAB | Python and OpenCV exports |
| --- | --- | --- |
| Pixels | first pixel centre at 1; points are [column, row] | first pixel centre at 0; (u, v) = (column − 1, row − 1) |
| Camera axes | x down the picture, y to the left, z forward | x right, y down, z forward |
| Pose | `R_est` world → camera, `T_est` camera position in the world | `R`, `tvec` with x_cam = R x_world + tvec |
| Focal lengths | `fxe` belongs to rows, `fye` to columns | `K[0,0]` columns, `K[1,1]` rows |
| Distortion | k1, k2 as OpenCV defines them | `dist = [k1, k2, 0, 0, 0]` |

`calibrateCamera.m` draws its blue lines with `fxe` on columns and `fye` on rows, the other way round from
how it solved them. With square pixels the two are equal and nothing shows. Step 5 reproduces the original
drawing by default; a box switches to the consistent pairing. Everything after step 5 uses the consistent
pairing.

## 7. Files

| File | What |
| --- | --- |
| `index.html` | The page, built from `src/` by `python build.py`. Do not edit it by hand |
| `src/core.js` | The maths: linear method, orthocenter, refinement, homography, flat target, checks, robot mount |
| `src/matfile.js` | MAT-file (Level 5) reader and writer |
| `src/io.js` | MATLAB and Python exports |
| `src/app.html` | The page's markup and behaviour |
| `python/calcam.py` | Reader for the page's files; NumPy port of the linear method |
| `sample/` | The sample photo and points of the MATLAB package, with its licence |
| `docs/design.md` | Design document DD-CALCAM: requirements and the tests that check them |
| `tests/` | `python tests/run_tests.py` |

## 8. Checks

Tested on the PC (Linux, Node 22, Python 3.13 with NumPy 2.5, SciPy 1.18, OpenCV 5.0, headless Chrome 153):
76 checks pass, among them

- the linear method, the orthocenter and the flat-target method recover a known camera exactly from
  exact data; refinement recovers focal length, principal point, k1, k2 and pose from distorted data;
- a camera on the gripper with a known mount is recovered through the arm's forward kinematics;
- MAT-files: the page reads files written by SciPy (compressed and not) and SciPy reads the page's files;
- `calcam.py`, the exported Python text and `cv2.projectPoints` give the page's pixels to 1e-8;
- the page itself, driven through every step in a headless browser, including an emulated touch screen
  and phone-width and tablet-width windows.

**Not yet done:** run with a real camera through the camera button; run on a real phone or tablet; the
`.mat` files and the script opened in MATLAB itself (only SciPy has read them); `calcam.py` on WinPython
3.12; a photo from the gripper camera; the camera-mount result compared with a measured mount.

## 9. Limits

- One photo, one camera. No averaging over several photos yet.
- AprilTags and board corners are not found automatically: every point is clicked.
- The camera button cannot choose the driver's pixel format, and browsers on tablets do not always list
  USB cameras. Use the device's own camera app there.
- The mount calculation assumes the world z axis and the robot base z axis are parallel.

## Licence

BSD 3-Clause, Copyright (c) 2026 Tico Hannan (the repository `LICENSE`). The linear method, the
orthocenter step and the sample photo and points come from *Calibrate Camera with one Photo (Linear
Method)*, Copyright (c) 2024 Aaron T. Becker's Robot Swarm Lab, BSD licence:
[`sample/LICENSE-original.txt`](sample/LICENSE-original.txt). That notice is also in the source of `index.html`.
