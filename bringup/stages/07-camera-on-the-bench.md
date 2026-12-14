# Stage 7: The camera on the desk: check it, pick colors, measure the lens

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 6](06-open-loop-stacking.md) · Next: [Stage 8](08-camera-tracking-2-axis.md)

## What this stage is for

A camera adds its own unknowns, and they are much easier to find with the camera lying on the desk
than bolted to a moving arm. This stage needs **no robot**. It answers:

1. **Does the camera work reliably on this laptop?** Which picture size and format, how many pictures
   per second really arrive, which way up is the picture.
2. **What do my blocks look like to it?** The range of color values that picks out a block and
   little else, in your room's light.
3. **What is the lens like?** Its **focal length in pixels** (how many pixels wide an object of a
   known size appears at a known distance) and, for a wide lens, how much it bends straight lines.

Do this stage at any time before stage 8.

## You start with

- A USB camera, the laptop from stage 0 (Git and WinPython installed).
- The blocks you will use, and the room and lighting you will work in.
- A ruler; a printer for the calibration board (optional but recommended).

## You finish with

- A **camera record**: name, USB id, picture size and format, measured frames per second, rotation.
- **Color captures** of each block (picture plus a file of numbers) and the color range for each.
- The **focal length in pixels** at your picture size, and the lens distortion if you measured it.

## Flow chart

```mermaid
flowchart TD
    A["Install the color picker"] --> B["Open the camera in the picker"]
    B --> C{"Steady picture, right way up,<br/>10 or more frames per second?"}
    C -- "no" --> D["Try another size or format,<br/>rotate or flip, close other camera programs,<br/>or try another camera"] --> B
    C -- "yes" --> E["Write the camera record"]
    E --> F["Colors: sample each block with the cluster tool,<br/>save 6 to 10 captures per block"]
    F --> G["Focal length: two crosshair points<br/>on an object of known size and distance"]
    G --> H{"Wide lens, or will the camera<br/>measure positions later?"}
    H -- "yes" --> I["Print a board, one photo,<br/>calibrate-camera web page"]
    H -- "no" --> J["Keep the focal length only"]
    I --> K(["Stage 8"])
    J --> K
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| Color picker | Repository `ticohannan/camera-color-picker` (its own repository) | 0.2.0 | Tests pass on Linux with a built-in test pattern. Used on Windows with the gripper camera to take the color captures for the tracking session of 2026-11-15 |
| Calibrate Camera web page | `tools/calibrate-camera/index.html` in this repository | 1.0.0 | Tested on a PC with a sample photo. Not yet run with a real camera |
| AprilTag checkerboard | `tools/apriltag-checkerboard/v1.0.0/checkers_board.py` in this repository | 1.0.0 | Tested on a PC. Not yet printed and used with the web page |

## Step by step

### 7.1 Install and start the color picker

1. In the WinPython Command Prompt:
   ```
   pip install opencv-python numpy ipywidgets ipyevents cv2_enumerate_cameras imageio-ffmpeg
   cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks
   git clone https://github.com/ticohannan/camera-color-picker.git
   ```
   Use `opencv-python`, not `opencv-python-headless`.
2. Close Jupyter Lab completely if it was open, and start it again from the WinPython folder (one of
   the packages adds a browser part that only loads at start).
3. Close every other program that may use the camera (the Windows Camera app, Teams, Zoom).
4. In Jupyter open `camera-color-picker\notebooks\color_picker.ipynb` and run its one cell. A panel
   appears with a camera list, live video and readouts. The source **Test pattern** lets you try
   everything with no camera.

### 7.2 Check the camera

1. In the picker's camera list choose your camera **by name**. Windows numbers cameras in an order
   that can change; the name and the USB id (shown as VID:PID) do not.
2. Choose a picture size. 640 × 480 is enough for tracking and keeps the frame rate up.
3. Read the three frame rates the picker shows: requested, reported by the driver, and **measured**.
   Only the measured one counts.
4. If the scene appears upside down or mirrored, use the picker's rotate and flip controls until it
   looks the way your eye sees it. Write down what you chose: every later program must be given the
   same setting. (A camera mounted upside down needs "rotate 180", which is the same as both flips.)
5. Leave it running for a few minutes and watch for black pictures, stripes, or freezing.

A camera that delivers under about 10 frames per second, or goes black now and then, will make
stage 8 hard. A different picture format (MJPG instead of YUY2) often raises the frame rate. If the
camera is unreliable on the desk it will be worse on the arm: change it now.

### 7.3 Colors

A camera picture stores each pixel as red, green and blue. For finding a colored object it is easier
to use **HSV**: hue (which color, as an angle around the color wheel), saturation (how strong) and
value (how bright). A block is then "every pixel whose hue, saturation and value fall inside a box".
The art is choosing a box wide enough to take in the block's shaded side, glare and wood grain, and
narrow enough to leave out the table, your hand and the wall.

1. Put a block where the arm will see blocks: same table, same light.
2. In the picker choose **cluster** mode: a circle of sample points instead of one pixel. Drag the
   crosshair onto the block so the whole circle is on its colored face.
3. Read the cluster statistics: mean and spread (σ) of hue, saturation and value, and the ready-made
   OpenCV range (`inRange` lower and upper). For red, the hue wraps through 0, and the picker gives
   two ranges.
4. Press the capture button. It saves a plain picture, a picture with the markings, and a JSON file
   with every setting and readout, in the picker's `captures` folder.
5. Take **6 to 10 captures of the same block**: turned to show different faces, at different places
   in the picture, near and far, in its own shadow. Stage 8 pools them into one range.
6. Repeat for each block color. Green and blue are the easiest; red is close to skin and wood.

### 7.4 Focal length in pixels

1. Stand an object of known width `W` (a ruler, a box, the block) square to the camera at a measured
   distance `Z` from the lens. Use the same picture size as in 7.2.
2. In the picker's focal-length tool, put the two crosshair points on the two ends of the known
   width and type `W` and `Z`.
3. It shows the focal length `f` in pixels and the field of view. By hand, with `s` the width in
   pixels: **f = s × Z / W**.
4. Repeat at a second distance. The two answers should agree within a few percent.

The focal length belongs to one picture size: at twice the width in pixels, `f` is twice as large.
Sizes of a different shape (16:9 against 4:3) often use a different part of the sensor and need
their own measurement.

### 7.5 Lens distortion and camera position from one photo (optional here, needed for stage 9)

A wide lens bends straight lines near the picture's edges (**distortion**). For centering a block
(stage 8) this does not matter. For measuring positions with the camera (stage 9) it does. Stage 9
calibrates the lens with the arm itself; the web page below is the desk method, and is also the way
to find where a camera is from a single photo.

1. Print a target with known dimensions. Make the AprilTag checkerboard (WinPython Command Prompt,
   from the `rot3u-robots` folder):
   ```
   pip install numpy opencv-python reportlab
   python tools\apriltag-checkerboard\v1.0.0\checkers_board.py
   ```
   It writes `checkers_board.pdf`: an 8 × 8 board of 2.5 cm squares with a coded marker at each
   corner, over several pages with fold lines.
2. **Print at true size.** In the print dialog choose "actual size" or "100 %", never "fit to page".
   Then measure a printed square with a ruler: it must be 25.0 mm. On Tico's Windows laptop only
   Adobe Acrobat Reader at Scale 100 % printed true size; the default Windows viewer shrank 100 mm
   to 96 mm even with "actual size" chosen.
3. Tape the board flat (glued to a stiff panel is better: paper that is not flat limits the result).
   Stand two or three boxes of known height on it: the page's main method needs points that are
   **not all in one plane**.
4. Open `rot3u-robots\tools\calibrate-camera\index.html` in Chrome, Edge or Firefox (double-click
   it). Nothing is uploaded; the photo stays in the browser. It opens with a sample photo loaded, so
   every step can be tried first.
5. Follow its numbered steps: take or load the photo (turn it the same way as in the picker), choose
   the ready point list *AprilTag checkerboard* and add the boxes' corners, click each point in the
   photo, mark the three sets of parallel lines, calibrate, then **Check and refine** with distortion
   k1, k2 ticked.
6. Read the results: the camera's position and direction, the focal length, the distortion numbers,
   and the fit error in pixels. Step 10 of the page saves them as a camera file.

The page's own directions: [tools/calibrate-camera/README.md](../../tools/calibrate-camera/README.md).

## Record

Section 7 of `RECORD.md`: camera name and USB id; picture size, format and measured frame rate;
rotation and flip; for each block the capture file names and the HSV range; `f` in pixels with `W`,
`Z` and `s` for each distance; distortion numbers and fit error if measured.

## Check before moving on

- [ ] The camera ran for several minutes at your chosen size with a steady, upright picture, and its measured frame rate is written down.
- [ ] Each block color has 6 or more captures taken in the working light.
- [ ] The focal length was measured at two distances that agree within a few percent.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| The crosshair cannot be dragged, only typed | Jupyter was not fully restarted after installing `ipyevents` (7.1 step 2) |
| Black picture, or "camera did not open" | Another program holds the camera. Close it, or unplug the camera, wait 5 s and plug it in again |
| The wrong camera opens (the laptop's own) | Choose by name, not by number |
| Stripes or a torn picture after forcing a format | Go back to the driver's default format at that size |
| The frame rate is far below what the camera's box says | In room light a cheap camera lengthens its exposure. More light, a smaller picture, or MJPG format |
| The color range picks up the table or your hand | Narrow the saturation and value limits first; if that fails, choose a block color farther from the background's |
| The two focal lengths disagree by 10 % or more | The object was not square to the camera, or `Z` was not measured from the lens |

## Example: the two cameras tried on Sir Pinch-a-lot

| | HBVCAM 3M1917 V22 | ELP-USBFHD01M-L21 (2.1 mm lens) |
| --- | --- | --- |
| USB id | 058F:3861 | 05A3:9230, reported as "HD USB Camera" |
| At 640 × 480 | 9 to 10 frames per second (YUY2), 6 on a later day | 29.7 frames per second |
| Reliability | Went black and needed reopening; later stopped opening at all although Windows still listed it | No dropouts in about 25 minutes |
| Lens | | f about 448 to 473 px at 640 wide; strong barrel distortion (k1 −0.36, k2 +0.11) |
| Outcome | Replaced | In use |

Block colors: a red block could not be separated from skin and a leather couch; a green painted
wooden block worked. Its range was built from several captures as mean ± k × σ, so that wood grain
showing through the paint and the block's shaded faces stay inside it.
