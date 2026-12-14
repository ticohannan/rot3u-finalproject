# Robot record: <arm name>

Copy this file to `configs/<your_robot>/RECORD.md` at stage 0 and fill in one section per stage of
the [bring-up guide](../README.md). Write every number with **how** it was measured and **how good**
it is. Never erase an old value: strike it through and add the new one with its date.

## 0. Bench set-up

| Item | Value |
| --- | --- |
| Arm name | |
| Date started | |
| Controller board | |
| Servo board and address | |
| Servo supply voltage (measured at the board, with what) | |
| Wire gauge, supply to servo board | |
| Capacitor at the servo board | |
| COM port | |
| `# READY` line of `servo_tester` | |

## 1. Joints

Forward direction chosen (what the base's 0° points at):

Angle conventions used (page):

| Joint | Type (ROT / LIN / GRIP) | Axis (vertical / level across the arm / along the gripper) | Channel | Servo model and travel | Servo body faces | Horn | Loaded by gravity |
| --- | --- | --- | --- | --- | --- | --- | --- |
| base | | | 0 | | | | |
| shoulder | | | 1 | | | | |
| elbow | | | 2 | | | | |
| wrist pitch | | | 3 | | | | |
| wrist roll | | | 4 | | | | |
| gripper | | | 5 | | | | |

Horn paint marks made on (date): Photos:

## 2. Lengths

Measured with: Precision: Date:

| Length | Reading 1 (mm) | Reading 2 (mm) | Value used (mm) |
| --- | --- | --- | --- |
| `ARM_D1` table top to shoulder axis | | | |
| `ARM_R2` shoulder axis to elbow axis | | | |
| `ARM_R3` elbow axis to wrist-pitch axis | | | |
| `ARM_TIP` wrist-pitch axis to jaw tips | | | |

Reach check: measured shoulder axis to jaw tips ____ mm; `ARM_R2 + ARM_R3 + ARM_TIP` = ____ mm; difference ____ mm.

## 3. Limits and direction

Program and version: Supply voltage: Date:

| Channel | Joint | `LO` (µs) | What stops it there | `HI` (µs) | What stops it there | Bigger pulse makes the angle (+ / −) |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | base | | | | | |
| 1 | shoulder | | | | | |
| 2 | elbow | | | | | |
| 3 | wrist pitch | | | | | |
| 4 | wrist roll | | | | | |
| 5 | gripper | | | | | |

Rest pose (µs, channels 0 to 5):

## 4. Pulse-to-angle

Program and version: Supply voltage: Date:

One block per joint:

**Joint:** ____ **Reading method:** ____ **Reading precision:** ____°

| Point | Pulse (µs) | Reading | Angle entered (°) | Side arrived from |
| --- | --- | --- | --- | --- |
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |

`US0` ____ `USPD` ____ scatter ____° worst ____° Play: `WIG a` ____ `b` ____ `R` ____ → ____°

Gripper: open ____ µs, hold ____ µs (on which block: ____)

Chord check: joint ____, pulses ____ → ____, commanded ____°, `R` ____ mm, chord ____ mm, turned ____°; slope changed from ____ to ____.

## 5. Table frame and touch test

Paper frame: `bx` ____ cm, `by` ____ cm, rotation ____°, `z0` ____ mm. How found:

| Point | Commanded (x, y) cm | Measured (x, y) cm | Tip height (mm) | Miss (mm) |
| --- | --- | --- | --- | --- |
| 1 | | | | |
| 2 | | | | |
| 3 | | | | |
| 4 | | | | |
| 5 | | | | |
| 6 | | | | |

Refit: joints fitted ____; offsets ____°; residual ____ mm rms, ____ mm worst. CSV file:

After the refit, repeated points land within ____ mm.

## 6. Open-loop stacking

Block: Settings changed in `task_config.h`: Program:

| Log file | Placements | Stayed in place | Bias dx, dy (mm) | Direction effect (mm) | Scatter (mm) | Change made afterwards |
| --- | --- | --- | --- | --- | --- | --- |
| | | | | | | |

## 7. Camera

| Item | Value |
| --- | --- |
| Camera name and USB id | |
| Picture size and format | |
| Frames per second: requested / reported / measured | |
| Rotation and flips | |
| Focal length: `W` ____ mm at `Z` ____ mm is ____ px → `f` ____ px | |
| Second distance: `W` ____ mm at `Z` ____ mm is ____ px → `f` ____ px | |
| Distortion (k1, k2) and fit error, if measured | |

| Block | Room and light | Capture files | H range | S range | V range |
| --- | --- | --- | --- | --- | --- |
| | | | | | |

## 8. Tracking

Camera mount, by ruler: up ____ mm, right ____ mm, forward ____ mm. Profile file:

| Joint | Pixels per µs | Direction in the picture | Slop (µs) |
| --- | --- | --- | --- |
| base | | | |
| wrist pitch | | | |

Swing: ____ Hz, damping ____. Frames per second while tracking: ____.

Tracking result: frames centered ____, mean error ____ px, largest ____ px, hunting (yes / no). Session file:

## 9. Camera mount and errors

Board print scale (100 mm bar measured): ____ mm. Board center from the base axis: ____ mm.

| Quantity | Value | Run folder |
| --- | --- | --- |
| Lens: f, center, k1, k2, fit error | | |
| Mount (up, right, forward) mm | | |
| Shoulder and elbow offsets (°) | | |
| Angle check: base, pitch | | |
| Scatter arriving the same way (mm rms) | | |
| Gap between directions (mm) | | |
| Half dead band: base, shoulder, elbow, wrist (µs) | | |

## 10. Task

Target: Steps used: Result:

## Changes to the arm

| Date | What changed | Stages repeated |
| --- | --- | --- |
| | | |
