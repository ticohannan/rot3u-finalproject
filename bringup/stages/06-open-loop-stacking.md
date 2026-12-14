# Stage 6: Open-loop block stacking and the error log

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 5](05-table-frame-and-touch-test.md) · Next: [Stage 7](07-camera-on-the-bench.md)

## What this stage is for

Stage 5 showed the jaw tips go where they are told, within a few millimeters. A real job asks for
more: grip a block, carry it without hitting anything, set it down on another block, and do that
again and again. This stage runs that job **open loop** (no camera, no sensor) at places you choose
in advance, and keeps a simple **log of every placement**, so that misses can be sorted into three
kinds, each with its own cure:

| Kind of miss | Looks like | Cure |
| --- | --- | --- |
| **The same every time** (bias) | Every block lands 3 mm to the left | Correct the calibration or the frame (back to stage 5) |
| **Depends on where the arm came from** (direction effect) | Lands short after a move outward, long after a move inward | The joints' play: measure it and compensate, or always arrive from the same side |
| **Different every time** (scatter) | A spread of a millimeter or so around the same spot | The hardware's limit. Choose blocks and tolerances that live with it |

The numbers this stage produces (how often a stack succeeds, and the size of each kind of miss) are
what later decides whether a camera is needed to finish each move.

## You start with

- Stage 5 done: touch-test residual at the level of your reading precision.
- Three or more blocks of the same size, and the grid paper still in place.

## You finish with

- A sequence of commands (a "program") that builds a tower from blocks at set places.
- A placement log (CSV) of 20 or more placements, and its summary: success rate, bias, direction
  effect, scatter.
- If needed, corrected calibration or task settings, and the log repeated after the correction.

## Flow chart

```mermaid
flowchart TD
    A["Set block size, grip depth and destination in task_config.h"] --> B["Find the gripper's open and hold pulses on a real block"]
    B --> C["One pick by coordinates: P x y 0"]
    C --> D["Rehearse: DRY 1, AIR 40, then real"]
    D --> E["GO: pick and place on the stack at DEST"]
    E --> F["Log the placement: where it landed, did it stay"]
    F --> G{"20 or more placements logged?"}
    G -- "no" --> C
    G -- "yes" --> H["Sort the misses: same every time,<br/>depends on direction, or random"]
    H --> I{"Bias larger than<br/>the scatter?"}
    I -- "yes" --> J(["Stage 5: refit or move the frame,<br/>then log again"])
    I -- "no" --> K{"Direction effect<br/>larger than the<br/>block tolerates?"}
    K -- "yes" --> L["Measure the play (stage 4.4),<br/>try LASH ON, or approach<br/>from one side; log again"] --> F
    K -- "no" --> M["Write the result in the record"]
    M --> N(["Stage 7 and 8"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| `ik_demo` | `firmware/ik_demo/ik_demo.ino` in this repository | 1.2.0 | Compiled for the Mega and tested on a PC against an independent model. v1.2.0 in full is not yet run on hardware. v0.4 picked five blocks and built a 3-block tower on Sir Pinch-a-lot (Robot Demo 3, 2026-10-11) |
| Python console | `notebooks/robot_console.ipynb` with `host/rot3u_host` in this repository | 0.2.2 | The serial link was run with the arm on 2026-10-25 with `ik_demo` v1.1. Its simulator (`PORT = "SIM"`) is not available |

There is no program yet that reads the placement log and prints the summary; the log is a
spreadsheet file and the summary is three averages (step 6.6). This is gap G-3 in
[code-versions.md](../code-versions.md).

## Step by step

### 6.1 Settings for the job

In `configs\<your_robot>\task_config.h`:

| Setting | Meaning |
| --- | --- |
| `BLOCK_X_MM`, `BLOCK_Y_MM`, `BLOCK_Z_MM` | Your block's size. Measure it |
| `GRIP_DEPTH_MM` | Distance from the jaw tips back to the middle of the surface that grips |
| `DEST_X_CM`, `DEST_Y_CM` | Where `GO` builds the stack |
| `KEEPOUT_R_MM` | The gripper never comes closer than this to the base axis. Measure from the base axis to the outermost part of the base, and add a margin |

Copy both config files beside the sketch and upload `ik_demo` (stage 5.2 and 5.3).

Check the gripper on a real block: `G O` opens to the `OPEN` pulse, `G C` closes to the `HOLD`
pulse, `G 1600` goes to a pulse. The block must be held firmly without the servo buzzing, and must
drop cleanly at `OPEN`. If not, change the two pulses in the `GRIP` line of `robot_config.h`.

### 6.2 One pick, rehearsed

Blocks are named by the **center** of their footprint on the paper, in cm, and the height of the
**bottom** of the block: a block on the paper is z = 0; the top block of a stack of two 2.5 cm
blocks is z = 2.5.

Put one block at (10, 3) with one face pointing at the robot's base axis.

```
HOME
DRY 1
P 10 3 0
DRY 0
AIR 40
P 10 3 0
GO
AIR 0
```

1. `P 10 3 0` plans the pick. It lists the possible arm poses as `SOL 1`, `SOL 2` ... and ends with
   `>>> N solutions detected`. `T 1` previews solution 1 by hovering over the block without
   gripping; `S 2` selects solution 2.
2. With `AIR 40`, `GO` plays the whole pick and place 40 mm too high: watch that the path is clear.
3. With `AIR 0`, `P 10 3 0` and `GO` do it for real: pick the block and place it at `DEST`.
4. After lifting a finished stack off the destination by hand: `STACK 0` tells the program the
   destination is empty again.

### 6.3 A tower from set places

Tell the program what is on the paper; it then keeps clear of those stacks while moving:

```
STK 10 3 1
STK 12 -8 1
STK 14 6 1
WORLD
TOWER 5 5 3
```

`STK x y n` declares a stack of n blocks at (x, y). `WORLD` lists them. `TOWER 5 5 3` builds a tower
3 high at (5, 5) from the declared stacks.

### 6.4 Save the sequence as a program

```
PROG
ECHO three-block tower
HOME
P 10 3 0
GO
P 12 -8 0
GO
P 14 6 0
GO
END
RUN
```

`LIST` shows the stored program, `PCLR` clears it. To keep it across resets, put the same lines in
`START_PROGRAM` in `task_config.h` (the Demo 3 file `configs/tasks/demo3_task_config.h` shows the
format). `RUN` stops at the first command that fails, or when you press a key.

### 6.5 Log every placement

Mark the outline of the destination square on the paper (the block's footprint centered on `DEST`).
After every `GO`, before touching anything:

1. Read where the placed block's center is, relative to where it should be: `dx` and `dy` in mm
   (+x and +y as on the paper). A ruler laid against the block and the drawn outline is enough; for a
   block on top of a stack, measure against the block below.
2. Note whether it stayed in place (`ok` = 1 or 0), and the turn of the block if it is visibly
   twisted.
3. Add a line to the log. Copy
   [worksheets/placement-log-template.csv](../worksheets/placement-log-template.csv) to
   `configs\my_robot\placements_<date>.csv`. Its columns:

   | Column | Meaning |
   | --- | --- |
   | `n` | Placement number |
   | `pick_x_cm`, `pick_y_cm`, `pick_z_cm` | Where the block was picked from |
   | `dest_x_cm`, `dest_y_cm`, `level` | Where it was placed; `level` 1 = on the paper, 2 = on one block ... |
   | `dx_mm`, `dy_mm` | Where it landed minus where it should be |
   | `ok` | 1 = stayed, 0 = fell or was knocked off |
   | `came_from` | Which way the arm traveled to the destination: `left`, `right`, `near`, `far` (seen from the robot) |
   | `note` | Anything odd: slipped in the jaws, touched the stack, twisted |

Vary the pick places so that the arm reaches the destination from different sides; that is what
shows the direction effect.

**Recording the commands too.** The Arduino Serial Monitor cannot save to a file. To keep a
time-stamped record of every command and reply, drive `ik_demo` from the Python console instead:

1. Once: `pip install pyserial ipywidgets` in the WinPython Command Prompt.
2. Close the Serial Monitor (only one program can hold the COM port).
3. Start **Jupyter Lab** from the WinPython folder, open `rot3u-robots\notebooks\robot_console.ipynb`.
4. In the settings cell set `PORT` to your COM port (it lists the ports it sees). Leave it on the
   real port: `"SIM"` does not work at present.
5. Run the cells in order. The panel has buttons for the usual commands; any other command is sent
   from a cell with `link.command("P 10 3 0")`, as section 4 of the notebook shows. Everything sent
   and received goes to a CSV file in `rot3u-robots\logs\`.
6. Run the last cell (`link.close()`) before opening the Serial Monitor again.

### 6.6 Sort the misses

Open the placement log in a spreadsheet.

1. **Success rate:** the average of `ok`.
2. **Bias:** the average of `dx_mm` and the average of `dy_mm` over all rows.
3. **Direction effect:** the average `dx_mm`, `dy_mm` for each value of `came_from`. The largest
   difference between two of those averages is the direction effect.
4. **Scatter:** within one `came_from` group, how far the rows spread around that group's average
   (the standard deviation, `STDEV` in a spreadsheet).

Then follow the flow chart:

- Bias larger than the scatter: it can be removed. If it is the same over the whole paper, it is the
  frame (`FRAME bx by rot z0` changes the frame at once, for a test; make it permanent in
  `task_config.h`). If it grows with reach, repeat the touch test (stage 5).
- Direction effect larger than your block tolerates: measure each joint's play (stage 4.4) so the
  `LASH` column of `robot_config.h` is filled in. `P` then prints what compensation would change,
  for example `# backlash: compensation would change the grasp pulses by 0 21 -14 9 0 us; without
  it the grasp point lands about 4.2 mm off.` `LASH ON` applies it; `LASH OFF` is the default. Log
  again in both modes and keep the better one.
- What is left is scatter. Stage 9 measures it properly with the camera.

## Record

Section 6 of `RECORD.md`: the block, the settings, the program, the log's file name, and the summary
(success rate, bias, direction effect, scatter), before and after each correction.

## Check before moving on

- [ ] A stored program builds a 3-block tower from set places.
- [ ] 20 or more placements are logged in a CSV file that is committed.
- [ ] The summary is in the record, and any bias larger than the scatter has been corrected and re-logged.
- [ ] Suggested target, to be tuned with experience: 19 of 20 placements stay in place.

## If it goes wrong

| Message or symptom | What to do |
| --- | --- |
| `0 solutions detected` | Out of reach, outside a joint's range, or no complete place exists. Read the reason printed for each `SOL`. `MAP 0` prints a map of where picks at table height work |
| `transfer refused before moving` | The plan could not be completed. Nothing moved. Try another pick place or `STACK 0` |
| `path check: ... not moving` | A joint move would hit the paper or a declared stack. `HOME` first |
| `jump guard` | The arm is not where the program expected (moved by hand, or a joint slipped). `HOME` |
| The block slips out during the carry | The `HOLD` pulse is too loose, or the jaws need a friction surface (rubber or latex pads) |
| The block is pushed aside as the jaws close | It was not square to the jaws: the jaws close sideways, so a block must sit with one face toward the base axis. Or `GRIP_DEPTH_MM` is off |
| The placed block knocks the stack over | The carry height is too low for the real stack (`STACK n` out of step with reality), or the bias is large: log and correct |

## Example: Sir Pinch-a-lot

- **Hard-coded tower, before any calibration (2026-09-20).** A 49-step list of single-joint moves,
  taught by jogging, built a 3-block tower. Lessons: too few in-between poses made the gripper's path
  rough; moving one joint at a time is slow; typing taught pulses by hand invites mistakes; bare jaws
  dropped small blocks until friction pads were added.
- **By coordinates (2026-10-11).** After the stage 5 refit, `ik_demo` v0.4 picked five single blocks
  from all four quadrants of the paper and built a 3-block tower at (5, 5). The wrist cannot fold far
  enough for a straight-down grip on this arm, so picks use a gripper tilted outward by up to 35°.
- **No placement log exists yet for this arm**: its direction effect was first measured with the
  camera in stage 9 (about 1 mm when always arriving the same way, up to 10 mm between directions).
