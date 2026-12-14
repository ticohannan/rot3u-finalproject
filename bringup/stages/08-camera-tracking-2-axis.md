# Stage 8: The camera on the gripper: blob detection and tracking with two joints

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 7](07-camera-on-the-bench.md) · Next: [Stage 9](09-camera-mount-and-error-capture.md)

## What this stage is for

Until now the arm has been **open loop**: it goes where the arithmetic says and never looks. Here it
gets its first **closed loop**: the camera on the gripper watches a colored block, and two joints are
moved, many times a second, to keep the block in the middle of the picture. If you move the block,
the arm follows.

It is the simplest useful camera task, on purpose:

- Only **two joints** move: the base (turns the camera left and right) and the wrist pitch (tips it
  up and down). Shoulder and elbow just hold a pose.
- The arm needs to know almost nothing about the camera. A short routine nudges each joint and
  watches how the block moves in the picture. That measured relation is all the control needs.
- The block is found with the simplest method, the one taught in class: **blob detection**.

Along the way the camera gives the first measurements of the arm's play and wobble, which stage 9
then does properly.

## You start with

- `configs/<your_robot>/robot_config.h` from stages 2 to 5.
- The camera record and color captures from stage 7.
- A way to fix the camera to the gripper, looking the way the jaws point.

## You finish with

- The camera mounted, with rough mount numbers (lens position on the gripper).
- A **color profile** for your block and room.
- The measured **image Jacobian**: pixels moved per microsecond, for the base and the wrist.
- A tracking run that ends centered without hunting, and its saved session file.

## How the block is found: blob detection

```mermaid
flowchart LR
    A["Camera picture<br/>(blue, green, red per pixel)"] --> B["Convert to HSV<br/>(hue, saturation, value)"]
    B --> C["Threshold: keep pixels<br/>inside the block's HSV range"]
    C --> D["Mask: a black-and-white picture,<br/>white where the color matched"]
    D --> E["Connected components:<br/>group touching white pixels<br/>into blobs"]
    E --> F["Take the blob with<br/>the largest area"]
    F --> G["Its centroid (the average<br/>position of its pixels)<br/>is the aim point"]
```

This is the class method (MATLAB `rgb2hsv`, a threshold, `bwconncomp`, `regionprops`, largest area);
the notebook does the same steps with OpenCV. It is steady when the mask is clean, because thousands
of pixels are averaged. It goes wrong when part of the block falls outside the color range (the
centroid shifts toward the part that was found) or when another object of the same color touches the
block. The notebook also runs a second detector that uses the block's edges, and can compare them.

## How the arm follows: the control loop

```mermaid
flowchart TD
    A["New picture"] --> B["Blob detection: aim point (u, v) in pixels"]
    B --> C["Error = aim point minus picture center"]
    C --> D{"Error inside<br/>the dead band?"}
    D -- "yes" --> E["Do nothing: CENTERED"]
    D -- "no" --> F["Image Jacobian turns the pixel error into<br/>a pulse change for base and wrist"]
    F --> G["PID controller sets how much<br/>of that change to send now"]
    G --> H["servo_bridge moves the two servos<br/>smoothly toward the new pulses"]
    H --> A
    E --> A
```

- The **image Jacobian** is a small table: "one microsecond more on the base moves the block this
  many pixels this way; one microsecond more on the wrist moves it that many pixels that way". It is
  **measured** (section C.1 of the notebook), so it takes in the camera's position, an upside-down
  picture, the lens and the distance to the block without you having to know them.
- The **PID controller** decides how hard to correct: in proportion to the error (P), more if the
  error has persisted (I), less if it is already shrinking fast (D).
- The **dead band** is an error small enough to leave alone. Without it the arm would hunt back and
  forth forever, because its joints cannot make moves smaller than their own play.

## Flow chart of the stage

```mermaid
flowchart TD
    A["Get the tracking code, install its packages"] --> B["Copy your robot_config.h into its robots folder"]
    B --> C["Mount the camera, measure the rough mount numbers"]
    C --> D["Upload servo_bridge"]
    D --> E["Run the whole notebook on the simulator: PORT = SIM"]
    E --> F{"Runs to the end?"}
    F -- "no" --> G["Fix the installation first"] --> E
    F -- "yes" --> H["Part A: color profile from captures, color check"]
    H --> I["Part B: connect, start-pose pictures, power up"]
    I --> J["Part C: noise, image Jacobian, slop, ringing"]
    J --> K["Part D: track with the base only, then base and wrist"]
    K --> L{"Ends CENTERED,<br/>no hunting?"}
    L -- "no" --> M["Widen the dead band (C.3), turn on shaping (C.4),<br/>or fix the colors (A.7)"] --> J
    L -- "yes" --> N["D.5 saves the session"]
    N --> O(["Stage 9"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| Tracking notebook and its package `rot3u_demo4` | Repository `ticohannan/rot3u-finalproject`, folder `demo4/` (`demo4_tracking.ipynb`) | 0.3.0 | v0.1 tracked a green block with base and wrist on Sir Pinch-a-lot on 2026-11-15. v0.3 (any arm, from its `robot_config.h`) is tested on the PC simulator only |
| `servo_bridge` | `studies/arm-precision/firmware/servo_bridge/` in this repository (an earlier version is in `ticohannan/rot3u-finalproject` at `firmware/servo_bridge/`) | 0.6 | v0.1 ran the 2026-11-15 tracking. v0.3 drove the arm for the stage 9 measurements on 2026-11-22; its input shaping is not yet run on an arm. v0.4 widens the built-in limits to 400-2600 us; v0.5 adds `MAG` (an electromagnet on channel 6, run by Tico on the bench); v0.6 limits it to 60 s on and 50 % duty, not yet run on an arm; none changes the tracking |
| Color picker | Repository `ticohannan/camera-color-picker` | 0.2.0 | As in stage 7 |

`rot3u-finalproject` is a temporary repository for a class project. Moving the tracking notebook
into this repository is gap G-4 in [code-versions.md](../code-versions.md); until then this stage
points at a fixed version of the temporary one.

## Step by step

### 8.1 Get the code

In the WinPython Command Prompt:

```
pip install pyserial opencv-python numpy ipywidgets matplotlib
pip install git+https://github.com/ticohannan/camera-color-picker
cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks
git clone https://github.com/ticohannan/rot3u-finalproject.git
cd rot3u-finalproject
git checkout 32ee5df
```

The last line selects the exact version this page was written for (`git checkout main` returns to
the newest). Then copy your robot file in:

```
mkdir robots\my_robot
copy ..\rot3u-robots\configs\my_robot\robot_config.h robots\my_robot\robot_config.h
```

### 8.2 Mount the camera and describe where it is

1. Fix the camera to the gripper (the part that turns with the wrist roll), looking the way the jaws
   point, with a clear view past them.
2. With the servo power off, move every joint by hand through its whole range and watch the USB
   cable: it must stay slack everywhere.
3. Put the gripper **level, pointing forward, roll at 0**. In that position the gripper's own frame
   ("frame 5") is: **z5 forward** along the gripper, **x5 up**, **y5 to the robot's right**, with its
   origin at the **grasp point** between the closed jaws.

   ![The gripper's frame and the camera's position in it](../figures/camera-on-gripper.svg)

4. With a ruler, from the grasp point to the center of the lens, in mm: how far **up** (x5), to the
   **right** (y5) and **forward** (z5; negative when the lens is behind the grasp point, which is
   usual). These three are `pos_5`. A millimeter or two is good enough here: tracking does not use
   them, only the pictures drawn over the video. Stage 9 measures them properly.

### 8.3 Upload servo_bridge

`servo_bridge` is a small program for the Mega that only moves servos smoothly to pulses the laptop
sends. All the thinking happens in the notebook.

1. Close any Serial Monitor. Arduino IDE: open
   `rot3u-finalproject\firmware\servo_bridge\servo_bridge.ino`, **Upload**.
2. Open the Serial Monitor (115200, Newline). You should see `# READY servo_bridge v0.3` and then
   `HELLO,servo_bridge,0.3,2`.
3. **Close the Serial Monitor**: the notebook needs the port.

`servo_bridge` does not hold your arm's limits itself; the notebook sends them from your
`robot_config.h` each time it connects. So move the arm through the notebook, not by typing into the
Serial Monitor.

### 8.4 Run it all on the simulator first

1. Start **Jupyter Lab** from the WinPython folder. Open
   `rot3u-finalproject\demo4\demo4_tracking.ipynb`.
2. In the first code cell (0.1 Settings) set `PORT = "SIM"`.
3. **Run > Run All Cells**. It takes about 4 minutes and needs no arm and no camera.
4. At the end, section D.3 should print counts of `CENTERED` and `TRACK`, and D.5 should print
   `saved logs/..._session.json`.

If a cell fails here, fix that before touching the arm.

### 8.5 Settings for your arm

In cell 0.1 set, then run the cell (and run it again after every change):

| Setting | Value |
| --- | --- |
| `PORT` | Your COM port (stage 0.4) |
| `ROBOT_CONFIG` | `"../robots/my_robot/robot_config.h"` |
| `OBJECT`, `ROOM` | Names for your block and where you are, for example `"green cube #1"`, `"lab"` |
| `BLOCK_MM` | Your block's side in mm |
| `DEFAULT_CAMERA` | Your camera's index, size and rotation, as found in stage 7 (section A.5a lists the cameras) |
| `MOUNT` | `pos_5` from 8.2; `up_5 = (1, 0, 0)` and `right_5 = (0, 1, 0)` when the picture shows the scene upright; `f_px` from stage 7.4 |

Cell 0.2 loads your robot file and prints one line per joint: check the limits in degrees against
the arm.

### 8.6 The notebook, part by part

Every section starts with a box saying what it does, whether to run it (**REQUIRED**, **ONCE**,
**OPTIONAL**, **SKIP IF**), what you should see and what to do if it fails. Run them in order.

| Part | What you do | What it gives |
| --- | --- | --- |
| **A. Camera and colors** | A.2 opens the color picker for a set of captures (or use stage 7's: copy them into `demo4\captures\`). A.3 pools them into a **profile** and prints a block to paste into cell 0.1. A.4 opens the camera. **A.6** shows the mask: your block, and almost nothing else, should be white | The color profile, saved in `demo4\profiles\` |
| **B. The arm** | B.1 connects and sends your limits. B.2 **draws the start pose**: hold the arm near it and put the block 25 to 35 cm in front of the camera, at camera height. B.3 powers the joints one at a time; type `yes` when asked | The arm holding the start pose |
| **C. Measurements** (leave the block still) | **C.1** noise and the image Jacobian (required). C.3 the **slop staircase**: single small steps up and down, showing how many steps do nothing. C.4 **ringing**: one quick step, to measure how the arm's frame swings afterwards, and input shaping to cancel it. C.5 step response | px per µs for base and wrist; play in µs; swing frequency and damping |
| **D. Tracking** | D.1 builds the tracker. D.2 tracks with the base only. **D.3 tracks with base and wrist**: move the block, hold it, wait for `CENTERED`. Press **q** in the video window to stop. D.5 saves the session | The tracking log and a session summary in `demo4\logs\` |

### 8.7 What good looks like

- In A.6 the mask is clean: one white blob the shape of the block.
- C.1's Jacobian shows the base moving the block mostly sideways in the picture and the wrist mostly
  up and down.
- In D.3 the block returns to the center within a second or two after you move it, the state shows
  `CENTERED`, and the arm then stays still.

## Record

Section 8 of `RECORD.md`: camera mount numbers and how measured; profile file name; the Jacobian
(px per µs and direction for each joint); slop in µs for each joint; swing frequency and damping;
frames per second during tracking; the tracking result (frames centered, mean and largest error in
pixels); the session file name.

## Check before moving on

- [ ] The notebook runs end to end on the simulator.
- [ ] A.6 shows a clean mask for your block in your room.
- [ ] C.1 gives a Jacobian whose directions make sense (base sideways, wrist up and down).
- [ ] D.3 follows the block and ends `CENTERED` without hunting, several times in a row.
- [ ] The session file is saved and its name is in the record.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| `no HELLO` in B.1 | Close the Arduino Serial Monitor; check `PORT`; replug the USB cable; upload `servo_bridge` again |
| `ValueError ... robot_config.h` in 0.2 | The message names what is missing (a joint row, the `GRIP` line, an `ARM_*` length, `CAL_VALID`) |
| `... would need ... us, outside its limits` in B.2 | The start pose is outside a joint's range. Check that joint's stage 4 line, or try `POSE = "TABLE"` |
| A joint moves the wrong way, or the start pose looks nothing like the pictures | That joint's angles were entered with the wrong sign in stage 4 |
| Black picture, or the wrong camera | Section A.5; close the color picker (second A.2 cell) and other camera programs |
| Tracking hunts around the center | Run C.3, then D.1 again: the dead band is widened to fit your joints |
| The arm keeps swinging after each move | Run C.4: it measures the swing and turns on input shaping |
| The aim point jumps between objects | The color range is too wide (A.7), or something of the same color is in view |

## Example: Sir Pinch-a-lot, 2026-11-15

Base (channel 0) and wrist pitch (channel 3), green wooden block, HBVCAM camera at 640 × 480 and
about 9 frames per second. Two-joint run: 753 frames `CENTERED`, 482 tracking; error while centered
6.7 px on average, 27.4 px at most; no hunting. The motion was slightly jerky, and the arm's frame
kept swinging for a moment after each move, at about 2.3 Hz with a damping ratio of about 0.3. The
wrist showed play too, although gravity had been expected to keep it pressed to one side.
