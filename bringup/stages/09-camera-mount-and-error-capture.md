# Stage 9: The camera as the ruler: camera mount, dead bands, backlash, sag and the rest

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 8](08-camera-tracking-2-axis.md) · Next: [Stage 10](10-closing-the-loop.md)

## What this stage is for

Stage 8 only needed the camera to say "the block is left of center". To **pick things up by camera**,
two more things must be known, and known in millimeters:

1. **Where the camera is on the gripper** (the **mount**): the lens's position and direction relative
   to the grasp point. A ruler gives this to a millimeter or two (stage 8.2); this stage measures it.
2. **How far the arm really is from where it was sent**, and why. Each cause has a name:

   | Cause | In one line |
   | --- | --- |
   | **Dead band** | The servo ignores errors smaller than a few microseconds |
   | **Backlash** | Slack in the gears: the joint can sit anywhere inside a small gap |
   | **Stiction** | A joint at rest needs a bigger push to start than to keep moving, so small commands do nothing, then it jumps |
   | **Sag** | Gears and brackets give a little under the arm's own weight, more the farther it reaches |
   | **Slope and offset errors** | The pulse-to-angle line from stage 4 is slightly wrong |
   | **Wobble** | The arm's frame swings for a moment after a move |

   The full list, with sizes, is in [error-sources.md](../error-sources.md).

The trick of this stage: a printed board of coded markers (**AprilTags**) lies on the table. From one
picture of it, software can work out exactly where the camera is relative to the board, to a fraction
of a millimeter. The camera becomes a ruler that reads its own position, hundreds of times, without
anyone holding a ruler.

## You start with

- Stage 8 done: camera mounted and working through `servo_bridge`.
- `configs/<your_robot>/robot_config.h`.
- A printer.

## You finish with

- The **lens calibration** file for your camera (focal length, center, distortion).
- The **camera mount**, fitted from many poses.
- **Repeatability**: how closely the arm returns to the same point (a) arriving the same way and
  (b) arriving from different directions.
- The **half dead band** of each joint, in microseconds.
- A check of each joint's **slope** against the camera, and a chord check where they disagree.
- An **observations** page for your arm with all of the above.

## Flow chart

```mermaid
flowchart TD
    A["Install the arm-precision package, settings in my_settings.py"] --> B["Print the tag board at true size, tape it flat<br/>25 to 30 cm in front of the base axis"]
    B --> C["Run on the simulator first: PORT = SIM"]
    C --> D["Section 3: power up, find the board"]
    D --> E["Section 4: lens calibration, taken by the arm"]
    E --> F["Section 5: camera mount, board position, joint offsets"]
    F --> G{"Angle check: do base and pitch<br/>both read close to 1.00?"}
    G -- "no" --> H["4b: focal-length check with a ruler<br/>4c: one joint at a time against the camera"]
    H --> I["Chord check on the joint that stands out (stage 4.9),<br/>correct its slope in robot_config.h"]
    I --> F
    G -- "yes" --> J["Section 6: repeatability and direction effect"]
    J --> K["Section 7: save. Then analyze_run.py for the dead bands"]
    K --> L["Write the observations page,<br/>put the numbers in the record"]
    L --> M(["Stage 10"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| Arm-precision package `armprec` and its notebook | `studies/arm-precision/` in this repository (`notebooks/precision_stage0.ipynb`) | 0.9.23 | Sections 3 to 6 ran on Sir Pinch-a-lot on 2026-11-22 with version 0.3.3; the later checks 4b and 4c ran the same day; the joint sweeps (4d) ran on 2026-11-27 with 0.5.1. 23 tests pass on a simulated arm |
| `rot3u_demo4` (camera, link, robot numbers) | `studies/arm-precision/rot3u_demo4/` in this repository | 0.3.5 | Used by the run above |
| `servo_bridge` | `studies/arm-precision/firmware/servo_bridge/servo_bridge.ino` in this repository | 0.6 | Drove the arm for the run above (as v0.3; v0.4 widens the built-in limits to 400-2600 us, v0.5 adds `MAG` for an electromagnet on channel 6, v0.6 limits the magnet to 60 s on and 50 % duty; not yet run on an arm) |
| `analyze_run.py` | `studies/arm-precision/tools/analyze_run.py` in this repository | (with `armprec` 0.9.23) | Reproduces the numbers of the saved run `runs/2026-11-22_elp` |
| Gravity and backlash model `gravbacklash` | `studies/gravity-backlash/` in this repository | 0.1.0 | Calculated only. Its backlash and stiffness numbers are placeholders. NOT YET RUN ON HARDWARE |

## Step by step

### 9.1 Install

In the WinPython Command Prompt:

```
cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks\rot3u-robots\studies\arm-precision
pip install -e .
```

This installs numpy, opencv-python, matplotlib, pyserial and ipywidgets if they are missing; no
compiler is needed. `servo_bridge` v0.3 should still be on the Mega from stage 8 (if not, upload
`firmware\servo_bridge\servo_bridge.ino` from this folder). Close the Serial Monitor.

### 9.2 Your settings, in a file that updates never touch

Next to the notebook, create `notebooks\my_settings.py` with only the lines that differ for you. Git
does not track this file, so `git pull` never overwrites it. For example:

```python
PORT = "COM3"
ROBOT_CONFIG = "../../../configs/my_robot/robot_config.h"
CAMERA = dict(name="HD USB Camera", vid=0x05A3, pid=0x9230, index=1, width=640, height=480,
              fmt="MJPG", orientation=(180, False, False))
CAMERA_FILE = "results/camera_mycam_640x480.json"
F_PX_GUESS = 470.0
MOUNT = dict(pos_5=(35.0, 0.0, -55.0), up_5=(1.0, 0.0, 0.0), right_5=(0.0, 1.0, 0.0))
BOARD_CENTER_XY = (290.0, 0.0)
```

| Setting | Take it from |
| --- | --- |
| `CAMERA` | Stage 7's camera record: name or USB id (`vid`, `pid`), size, format, rotation |
| `F_PX_GUESS` | Stage 7.4's focal length in pixels |
| `MOUNT` | Stage 8.2's ruler numbers |
| `BOARD_CENTER_XY` | Roughly where the board's center is, in mm from the base axis: x forward, y to the left |

### 9.3 Print and place the board

1. Open `notebooks\precision_stage0.ipynb` in Jupyter Lab. Run 0.1 and 0.2, then section 1: it
   writes the tag board to `notebooks\results\apriltag_board.pdf` (5 × 6 tags of 30 mm, with a 100 mm
   scale bar).
2. Print at **true size** (see stage 7.5 step 2). Measure the scale bar and put the result in
   `SCALE_BAR_MM` in `my_settings.py` if it is not 100.0.
3. Tape the board **flat** on the table in front of the robot, its center **25 to 30 cm** from the
   base axis. Closer than about 22 cm leaves too few safe camera poses. Paper that bulges limits the
   lens calibration; a board glued to a stiff panel is better.

### 9.4 Rehearse on the simulator

Set `PORT = "SIM"` in `my_settings.py`, run the notebook top to bottom, read what each section
prints, then set the real port back.

### 9.5 The notebook, section by section

Each section says what it does, whether to run it, what you should see and what to do if it fails.
After 0.1 and 0.2 the sections open the camera and the port themselves.

| Section | What happens | What you get |
| --- | --- | --- |
| **3. Power up and find the board** | Hold the arm near the first pose and type `yes`. The arm looks at the board, works out where it lies, and chooses measurement poses that are clear of the arm's own parts and the table | The board's place; the list of poses. A warning if the board is too close |
| **4. Camera intrinsics** | The arm looks at the board from about 10 poses at 3 wrist rolls | The lens file `CAMERA_FILE`: focal length, picture center, distortion, and the fit error in pixels |
| **5. Mount, board, offsets** | About 40 poses, a few seconds each. A fit finds the camera mount, the board's place and the shoulder and elbow offsets together. An **angle check** compares how far the camera really turned between poses with how far the joints were told to turn | The mount in mm; the offsets in degrees; the residual in mm; two ratios (base, pitch) that should be near 1.00 |
| **4b, 4c** (only if the angle check is off) | 4b: the board stands upright and is read at three ruler distances, to test the focal length. 4c: each joint is moved ±6° alone and the camera's turn is compared | Whether the lens or a joint's slope is at fault, and which joint |
| **6. Repeatability and direction** | 4 poses, each visited 3 times from each of 4 directions (about 7 minutes) | Scatter arriving the same way; the gap between directions; one line per visit saved as it happens |
| **7. Save and finish** | Writes the results; parks the arm | `notebooks\results\<stamp>_*.json` |

Every move is checked against boxes around the arm's parts before it starts; a move that would pass
too close is routed over a high pose or refused with the reason. The stop button (■) in Jupyter
stops the arm where it is. The boxes come from the CAD of one arm (Sir Pinch-a-lot); on a different
build, watch the first run closely with a hand on the power switch.

### 9.6 Analyze a saved run without the arm

Copy the run's files from `notebooks\results\` into a new folder `runs\<date>_<camera>\`, then:

```
python tools\analyze_run.py runs\<date>_<camera> --config ..\..\configs\my_robot\robot_config.h
```

It reprints the calibration, the angle check and the repeatability, and fits each joint's **half
dead band** from the direction offsets. After changing a slope or offset in `robot_config.h`, run it
again on the same data to see what the change does, without touching the arm.

### 9.7 Read the results

| Result | What it tells you | What to do with it |
| --- | --- | --- |
| Lens fit error about 1 px or less | The lens model fits | Above about 1.5 px: flatten the board, repeat section 4 |
| Angle check: base and pitch near 1.00 | The joints turn as far as `robot_config.h` says | A ratio off by more than a few percent: 4b and 4c, then a chord check (stage 4.9) on the joint that stands out, then correct its `USPD` |
| Calibration residual of a few mm | The mount and offsets explain the pictures | A mount far from your ruler numbers, or an offset of many degrees, means a slope is still wrong: fix that first |
| Scatter arriving the same way | The best the arm can repeat | This is the floor for any open-loop task |
| Gap between directions | The play of all joints, seen at the gripper | If it is larger than the task tolerates: always arrive from the same side, or compensate (stage 10) |
| Half dead band per joint | The play of each joint, in µs | Write it in a comment in `robot_config.h`; stage 10 uses it |

What the camera cannot tell: a constant wrist-pitch offset looks exactly like a slightly different
mount, and a base offset looks like a turned board. Both are harmless as long as positions are taken
relative to the board. The check that is independent of the camera is a touch test (stage 5) or a
chord check (stage 4.9).

### 9.8 Sag and the side each joint rests on

Gravity decides which side of its play a loaded joint rests on, and bends the arm slightly. Two
things are available today:

1. **A rule of thumb, for any arm.** For each loaded joint ask: if this servo went limp, which way
   would the link fall? That is the side the joint rests on. It flips when the weight beyond the
   joint passes over the joint's axis (the upper arm leaning back past vertical; the gripper pointing
   straight down). Near a flip the joint can rest on either side: avoid working poses there, or
   arrive from a fixed side.
2. **A calculation, for an arm with a mass model.** `studies/gravity-backlash` computes the holding
   torque of every joint in any pose and where each flip happens, from the mass and center of mass
   of each link. Install and run it as its [README](../../studies/gravity-backlash/README.md) says
   (`pip install -e .`, then `python -m gravbacklash`). It needs an arm file with link masses; making
   one without a CAD model is not yet described (gap G-7).

Measuring sag itself (how many degrees a joint gives per unit of load) with the camera is planned
and not yet done: the method is in `studies/gravity-backlash/docs/method.md`.

### 9.9 Write it down

Start an observations page for your arm, in the style of
[studies/arm-precision/docs/observations.md](../../studies/arm-precision/docs/observations.md): one
table per quantity, each number with the run it came from. Commit the run folder with its raw files,
so the numbers can be recalculated later.

## Record

Section 9 of `RECORD.md`: board print scale and position; lens file and fit error; mount; offsets;
angle-check ratios; repeatability (same direction, between directions, all); half dead bands; any
slope corrected and the chord numbers behind it; the run folder's name.

## Check before moving on

- [ ] The lens calibration's fit error is about 1.5 px or less.
- [ ] The angle check reads within a few percent of 1.00 for base and pitch, or the reason it does not is written down with the next step.
- [ ] The fitted mount is within a few millimeters of the ruler numbers from stage 8.2.
- [ ] Repeatability and the direction gap are measured, and the half dead band of each joint is in the record.
- [ ] The run's raw files are committed, and `analyze_run.py` reproduces the numbers from them.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| Section 3 warns that the board is too close, or finds few poses | Move the board to 25 to 30 cm from the base axis and run section 3 again |
| "0 tags" in some views | The board is out of view or the picture is too dark. More light; check the camera's rotation setting |
| The camera will not open | Run `S.reset()` or press **release all** in the panel. If it still fails, another program holds it, or its driver is stuck: unplug it, wait 5 s, plug it in |
| `this kernel still has armprec ... loaded` | The code was updated after Jupyter started: **Kernel > Restart**, then run 0.1 and 0.2 |
| The fit puts the board above or below the table | Slopes are wrong enough that the fit is trading one unknown for another: do 4c and the chord check first |
| A move is refused | Read the reason: the pose would bring the gripper or camera too close to the arm or the table. `S.check(pose)` tests a pose without moving |

## Example: Sir Pinch-a-lot, run of 2026-11-22 (ELP camera)

| Quantity | Value |
| --- | --- |
| Lens | f 473 px (a ruler check gave 448), center (305, 251), k1 −0.36, k2 +0.11; fit error 1.34 px over 29 views, limited by paper that was not flat |
| Scatter, always arriving the same way | 1.05 mm rms |
| Gap between arrival directions | 8.1 mm on average, 10.0 mm at worst |
| All directions mixed | 3.8 mm rms; 95 % within 5.3 mm |
| Half dead band: base, shoulder, elbow, wrist | 3.7, 7.3, 9.8, 6.0 µs (0.34°, 0.69°, 0.85°, 0.54°) |
| Scatter left after allowing for the dead bands | 1.5 mm rms |
| Angle check, first pass | base 1.01, pitch 0.83 |
| After a chord check corrected the elbow slope by 6 % | pitch 0.94; calibration residual 5.84 → 4.07 mm rms; fitted mount (30.1, −2.7, −59.5) mm against the bracket's design (35, 0, −55) |

What it showed: arriving every time from the same side, this arm repeats to about a millimeter;
letting the direction vary costs up to a centimeter. A two-point calibration of the elbow had been
6 % off since stage 4 and was only found here. The shoulder still shows an offset of about −8° in
the fit and is next for a chord check, so this arm has **not yet passed** this stage's checks.

One early pose swung the gripper into the waist bracket (the board was only 19 cm out, and there were
no collision checks yet). The checks described in 9.5 were added because of it.
