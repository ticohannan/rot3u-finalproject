# Stage 5: Table frame, moves by coordinates, and the touch test

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 4](04-pulse-to-angle.md) · Next: [Stage 6](06-open-loop-stacking.md)

## What this stage is for

With lengths (stage 2) and pulse-to-angle lines (stage 4), a program can do **inverse kinematics**:
work out the joint angles that put the gripper at a point you name. This stage is the first time the
whole chain is tested together:

1. You give the table a coordinate system (grid paper) and tell the program where the robot stands on it.
2. You command the jaw tips to points on the grid and **measure where they really land**.
3. A small program turns those misses into corrections of the joint offsets.

Joint-by-joint readings from stage 4 are each good to a degree or two. At the end of a 30 cm arm
that adds up to a centimeter. The touch test measures the end result directly and removes most of it.

This is **open-loop** control: the arm is sent to a computed pose and nothing checks where it ended
up. Only you, with the grid paper, close the loop.

## You start with

- `configs/<your_robot>/robot_config.h` with `CAL_VALID true` (stage 4).
- 1 cm grid paper, tape, a ruler.
- A laptop with Python (WinPython from stage 0) for the refit.

## You finish with

- A `task_config.h` holding the paper frame (where the base axis is on the paper).
- Corrected `US0` values in `robot_config.h`.
- The touch-test table: commanded point, measured point, miss, before and after.

## Flow chart

```mermaid
flowchart TD
    A["Tape the grid paper down, mark the base axis on it"] --> B["Put the frame in task_config.h,<br/>copy both config files beside the sketch"]
    B --> C["Upload ik_demo, type CAL, check the ranges"]
    C --> D["Support the arm: HOME"]
    D --> E["Rehearse: DRY 1, then AIR 40"]
    E --> F["For 6 points over the work area:<br/>M x y 0.5, then W"]
    F --> G["Read where the jaw tips really are,<br/>write one CSV line per point"]
    G --> H["python tools/touch_refit.py ..."]
    H --> I{"Residual about the size of<br/>your reading precision?"}
    I -- "no: one joint stands out" --> J(["Back to stage 4<br/>for that joint"])
    I -- "yes" --> K["Paste the new rows, upload,<br/>repeat two points"]
    K --> L{"Jaw tips within about<br/>3 mm of the command?"}
    L -- "no" --> F
    L -- "yes" --> M(["Stage 6"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| `ik_demo` | `firmware/ik_demo/ik_demo.ino` in this repository | 1.2.0 | Compiled for the Mega and tested on a PC against an independent model. v1.2.0 in full is not yet run on hardware. v0.4 ran Robot Demo 3 on Sir Pinch-a-lot (2026-10-11); the `M` and `J` commands were used on the arm for that touch test; v1.1's link to Python was run with the arm on 2026-10-25 |
| `touch_refit.py` | `tools/touch_refit.py` in this repository | (no version number) | Tested on a PC. The 2026-10-11 touch test was fitted with an earlier script of the same method |
| Task file template | `configs/templates/task_config_template.h` in this repository | config format 1 | Compiles into `ik_demo` in the PC tests |

Full reference for `ik_demo`: [docs/guides/ik_demo-guide.md](../../docs/guides/ik_demo-guide.md).

## Step by step

### 5.1 Lay out the table frame

![Top view of the grid paper, the robot's base axis and a block](../figures/table-frame.svg)

1. Tape 1 cm grid paper flat on the table in front of the robot. Fix the robot so it cannot slide
   (tape, clamps or screws): if either moves, this stage's frame is lost.
2. Choose a grid crossing as the **paper origin** and mark +x (pointing away from the robot,
   "forward") and +y (to the robot's left, a quarter turn counter-clockwise from +x seen from above).
3. Find where the **base axis** is on the paper, in cm: `(bx, by)`.
   - Best: the `FRAME` line that stage 4's `EXPORT` suggested from the base's `PTXY` points (a circle
     fit through the jaw-tip positions).
   - Otherwise: measure from the paper origin to the center of the base servo's horn screw, seen
     from straight above.
4. Decide where the paper's surface is relative to the level `ARM_D1` was measured from. If `ARM_D1`
   was measured from the table and the paper lies on the table, the height `z0` is 0.

### 5.2 Write the task file and install both files

`ik_demo` reads two files that sit beside the sketch:

| File | Describes | Comes from |
| --- | --- | --- |
| `robot_config.h` | Your arm | Stages 2 and 4 |
| `task_config.h` | The job: paper frame, block size, where blocks go | You, now |

1. Copy the task template to your robot's folder and edit it:
   ```
   cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks\rot3u-robots
   copy configs\templates\task_config_template.h configs\my_robot\task_config.h
   ```
   Set `FRAME_BX_CM` and `FRAME_BY_CM` to `(bx, by)`, `FRAME_ROT_DEG` to 0 (paper +x is the robot's
   forward), `FRAME_Z0_MM` to `z0`, and the three `BLOCK_*_MM` values to your block's size.
2. Copy both files beside the sketch, replacing the ones there:
   ```
   copy /Y configs\my_robot\robot_config.h firmware\ik_demo\robot_config.h
   copy /Y configs\my_robot\task_config.h firmware\ik_demo\task_config.h
   ```
   The copies in `configs\my_robot\` are the ones you keep and commit.

### 5.3 Upload and look before moving

1. Arduino IDE: open `firmware\ik_demo\ik_demo.ino`, **Upload**. Serial Monitor at 115200, Newline.
2. You should see `# READY ik_demo v1.2.0` and your robot's name.
3. `CAL` prints every joint's range in degrees and the ready pose. Check each range against the arm:
   for example the shoulder's range should include 90 (upper arm straight up).
4. Servo power on. **Support the arm.** `HOME`. Joints that have no pulse yet get their first one,
   one at a time, base outward; then the arm moves to its ready pose.

Any key stops a move; the arm holds.

### 5.4 Rehearse

| Command | Effect |
| --- | --- |
| `DRY 1` | Commands only print what they would do. `DRY 0` turns motion back on |
| `AIR 40` | Every height is raised 40 mm, so a wrong move happens in the air. `AIR 0` for real heights |
| `W` | "Where": prints the pulses, the joint angles and where the program thinks the jaw tips are |
| `J a b c d e` | Go to joint angles θ1 to θ5 in degrees |
| `M x y z` | Put the **jaw tips** over paper point (x, y) cm at height z cm |

1. `DRY 1`, then `M 10 0 0.5`. Read what it prints. If it rejects the point as `out of reach` or
   `inside the base keep-out`, pick one nearer or farther.
2. `DRY 0`, `AIR 40`, `M 10 0 0.5`. The jaw tips should hang about 4.5 cm above grid point (10, 0).
3. `AIR 0`, `M 10 0 0.5`. The tips should be about 5 mm above the paper near (10, 0).

### 5.5 The touch test

1. Choose 6 points spread over the area you will work in: near and far, left and right. Write them
   down first.
2. For each point: `M x y 0.5`, wait for it to finish, then `W`.
3. Look straight down at the jaw tips. Read where they are on the grid to the nearest quarter
   centimeter, and measure the height of the tips above the paper with a ruler, in mm.
4. Add one line to a CSV file (a plain text file; copy
   [worksheets/touches-example.csv](../worksheets/touches-example.csv) to `configs\my_robot\touches.csv`
   and replace its lines): the **first five** pulses from the `W` line, then the measured X (cm),
   Y (cm) and tip height (mm):
   ```
   # us0, us1, us2, us3, us4, X_cm, Y_cm, tip_mm
   1812,1693,1451,1457,500, 9.0,-5.0, 6
   ```

### 5.6 Refit

In the WinPython Command Prompt, from the `rot3u-robots` folder:

```
python tools\touch_refit.py firmware\ik_demo\robot_config.h firmware\ik_demo\task_config.h configs\my_robot\touches.csv --joints 0,3
```

It prints:

- the fitted offset of each chosen joint in degrees ("actual = commanded + d");
- the miss left at each point after the correction, and the residual (rms and worst) in mm;
- **replacement rows** for `JOINTS[]`, in which only `US0` has changed.

`--joints 0,3` fits the base and the wrist pitch, a good first choice with six points. Other choices
(`--joints 1,2`, shoulder and elbow) often fit the same data equally well; any of them corrects the
area you measured. Add `--base-xy` to let it also move the base axis position; it then prints a new
`FRAME` line.

How to read the result:

| Result | Meaning |
| --- | --- |
| Residual about 2 to 3 mm rms | As good as grid-paper readings allow. Use the rows |
| Offsets of a few degrees | Normal: this is what stage 4's readings left |
| An offset near 14° | A horn is one tooth off, or an angle reference was wrong. Go back to stage 4 for that joint |
| Residual of 5 mm or more, misses pointing different ways at different points | A slope (`USPD`) or a length is wrong, not an offset. Chord-check the joints (stage 4.9) and recheck stage 2 |

### 5.7 Apply and confirm

1. Paste the replacement rows over the matching rows in `configs\my_robot\robot_config.h`. Add a
   comment line saying what was done ("touch-test refit, 6 points, <date>, residual ... mm").
2. Copy the file beside the sketch again (5.2 step 2), upload, `HOME`.
3. Repeat two or three of the points. The tips should now be within about 3 mm of the command.
4. Commit the config files and `touches.csv`.

## Record

Section 5 of `RECORD.md`: the paper frame (`bx`, `by`, rotation, `z0`) and how it was found; the
touch table before and after; the fitted offsets; the residual.

## Check before moving on

- [ ] `CAL` shows ranges that match the arm.
- [ ] A touch test of 6 points has been taken and refitted, and the residual is at the level of your reading precision.
- [ ] After the refit, repeated points land within about 3 mm (or you have written down what they do land within).
- [ ] `robot_config.h`, `task_config.h` and `touches.csv` are committed under `configs/<your_robot>/`.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| The sketch prints but the arm never moves | `CAL_VALID` is still `false` in the `robot_config.h` beside the sketch |
| `arm not holding - use HOME first` | Some channel has no pulse yet: `HOME` |
| `0 solutions` or out of reach for a point that looks reachable | A joint range in `CAL` is narrower than the arm's real range (stage 3 limits), or the frame is wrong by a lot |
| Every miss is the same distance in the same paper direction | The frame is off, not the joints: rerun with `--base-xy`, or remeasure `(bx, by)` |
| Every miss is outward (or inward) along the arm | A pitch offset: the default `--joints 0,3` handles it |
| The tips land well on one side of the paper and badly on the other | The paper +x direction is not the robot's forward: `FRAME_ROT_DEG` is not 0, or the base's zero is off |

## Example: Sir Pinch-a-lot, touch test of 2026-10-11

Six points with `M x y 0.5`, read to ±0.25 cm:

| Commanded (cm) | Measured (cm) | Tip height | Miss along the reach | Miss in direction |
| --- | --- | --- | --- | --- |
| (8, −4) | (9, −5) | 6 mm | +12 mm | −3.0° |
| (0, 12) | (1.2, 12.7) | 6 mm | +11 mm | −3.2° |
| (10, 2) | (11, 1.2) | 7 mm | +9 mm | −3.4° |
| (6, −10) | (6.5, −11) | 7 mm | +10 mm | −1.8° |
| (−2, −14) | (−2.5, −15) | 5 mm | +9 mm | −2.9° |
| (5, 5) | (6, 4.7) | 5 mm | +7 mm | −3.5° |

Every point missed by about a centimeter outward and 3° clockwise: joint offsets, not the frame. The
fit gave base −2.9° and wrist pitch +3.3°, which changed `US0` of the base from 1444.1 to 1475.6 and
of the wrist from 483.3 to 519.5. Residual after the fit: 1.7 mm rms, worst 3.1 mm. A shoulder and
elbow fit explained the data equally well.
