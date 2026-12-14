# Stage 2: Measure the link lengths with a ruler

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 1](01-describe-the-robot.md) · Next: [Stage 3](03-first-motion-limits.md)

## What this stage is for

To work out where the gripper is from the joint angles, a program needs the arm's **geometry**: the
distances between the joint axes. Robotics courses write this as a **DH table** (Denavit-Hartenberg
parameters), a standard way of listing how each joint's axis sits relative to the one before. For a
ROT3U-shaped arm the table has only **four numbers you must measure**; the rest are fixed by the
shape.

A hand ruler is enough at this stage: about ±1 mm. Later stages correct what the ruler gets wrong.

## You start with

- The joint table from stage 1.
- A ruler with millimeter marks. Servo power **off**.

## You finish with

- Four lengths in millimeters, each measured twice, with a stated precision.
- A first `robot_config.h` for your arm with those lengths in it and `CAL_VALID false`.

## Flow chart

```mermaid
flowchart TD
    A["Arm unpowered, laid so the links are easy to reach"] --> B["Find the center of each joint axis"]
    B --> C["Measure ARM_D1, ARM_R2, ARM_R3, ARM_TIP<br/>ruler touching both axis centers"]
    C --> D["Measure each a second time"]
    D --> E{"Both readings within 1 mm?"}
    E -- "no" --> C
    E -- "yes" --> F["Reach check: straighten the arm, measure<br/>shoulder axis to jaw tips in one go"]
    F --> G{"Within 3 mm of<br/>R2 + R3 + TIP?"}
    G -- "no" --> B
    G -- "yes" --> H["Copy the template robot_config.h,<br/>type in the four lengths"]
    H --> I(["Stage 3"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| Robot file template | `configs/templates/robot_config_template.h` in this repository | config format 1 | Compiles into `ik_demo` in the PC tests |

## Step by step

### 2.1 The four lengths

![Where to put the ruler for the four lengths](../figures/link-lengths.svg)

| Name in `robot_config.h` | From | To | DH symbol |
| --- | --- | --- | --- |
| `ARM_D1` | The surface the robot stands on | The shoulder axis, straight up | d1 |
| `ARM_R2` | The shoulder axis | The elbow axis | r2 |
| `ARM_R3` | The elbow axis | The wrist-pitch axis | r3 |
| `ARM_TIP` | The wrist-pitch axis | The jaw tips, along the gripper, jaws closed | d5, before the grip depth is taken off |

### 2.2 How to measure

1. The **center of an axis** is the center of the horn screw on the servo side of the joint, and the
   center of the pivot bolt on the other side.
2. Lay the ruler **against the arm**, touching both centers. Read both ends with your eye square to
   the ruler.
3. `ARM_D1`: stand the ruler on the table beside the shoulder joint and read the height of the axis
   center. If the robot will stand on something (a board, a book), measure from the surface the
   blocks will sit on.
4. `ARM_TIP`: close the jaws by hand. Measure from the wrist-pitch axis center to the very tips,
   along the gripper's center line.
5. Measure every length twice, the second time from the other side of the arm if you can.

**Do not measure from photographs.** A hand-held ruler in a photo is never in the same plane as the
joints, and the picture scale changes across the frame. On Sir Pinch-a-lot four rounds of ruler
photos failed; in the last one the ruler's own centimeter marks were 6.4 % larger at one end of the
picture than at the other, which put a 113 mm length at 93 mm. Ten minutes with a ruler by hand gave
numbers that passed the reach check.

### 2.3 Reach check

1. Straighten the elbow and wrist by hand so the upper arm, forearm and gripper make one line.
2. Measure from the shoulder axis center to the jaw tips in one reading.
3. It should equal `ARM_R2 + ARM_R3 + ARM_TIP` within about 3 mm. If not, one of the three is wrong
   (often an axis center was misjudged): measure again.

### 2.4 The DH table for a ROT3U-shaped arm

Each row describes one joint with four values: θ (the joint's turn), d (a shift along the joint's
axis), r (a shift across it) and α (the tilt between this axis and the next). This repository uses
the Spong textbook convention: A = Rot(z, θ) · Trans(z, d) · Trans(x, r) · Rot(x, α).

| Link | α | r | d | θ |
| --- | --- | --- | --- | --- |
| 1 base | +90° | 0 | `ARM_D1` | θ1 |
| 2 shoulder | 0 | `ARM_R2` | 0 | θ2 |
| 3 elbow | 0 | `ARM_R3` | 0 | θ3 |
| 4 wrist pitch | +90° | 0 | 0 | θ4 + 90° |
| 5 wrist roll | 0 | 0 | `ARM_TIP` − grip depth | θ5 |

You do not need to do anything with this table by hand: the programs build it from the four lengths.
It is here so the numbers can be compared with course material. (Column order differs between
sources: this table is α, r, d, θ; some list r, α, d, θ.) The full description is in
[docs/robots/rot3u.md](../../docs/robots/rot3u.md).

"Grip depth" is how far back from the jaw tips the middle of the gripping surface is. It belongs to
the job, not the arm, and is set in stage 5.

### 2.5 Start your robot file

1. Copy the template into your robot's folder (WinPython Command Prompt):
   ```
   cd /d C:\Users\<you>\Desktop\WPy64-312101\notebooks\rot3u-robots
   copy configs\templates\robot_config_template.h configs\my_robot\robot_config.h
   ```
2. Open `configs\my_robot\robot_config.h` in a text editor (Notepad works). Change:
   - `#define ROBOT_NAME "..."` to your arm's name;
   - the four lines `const float ARM_D1 = ...;`, `ARM_R2`, `ARM_R3`, `ARM_TIP` to your lengths in mm.
     Change the comment at the end of each to say how you measured ("hand ruler, ±1 mm, <date>").
3. **Leave `#define CAL_VALID false`.** With `false`, programs that read this file will calculate and
   print but never move the arm. It becomes `true` at the end of stage 4.
4. Leave the `JOINTS[]` rows alone: they are placeholders that stage 4 replaces.

## Record

Section 2 of `RECORD.md`: both readings of each length, the value you settled on, the precision, the
reach check (measured, sum, difference), and the date.

## Check before moving on

- [ ] Each of the four lengths was measured twice and the two readings agree within 1 mm.
- [ ] The reach check agrees within 3 mm.
- [ ] `configs/<your_robot>/robot_config.h` exists, holds your four lengths, and still says `CAL_VALID false`.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| The two readings of a length differ by several millimeters | The axis center is probably being judged differently each time. Mark the centers with a fine pen dot and measure dot to dot |
| The reach check is off by 5 mm or more | Check that the arm is really straight (sight along it), then remeasure `ARM_TIP`: the jaw tips are the easiest end to misjudge |
| The wrist-pitch and wrist-roll axes do not meet in one point | The DH table above assumes they do. Note the offset in the record; the stage 5 touch test will show whether it matters |

## Example: Sir Pinch-a-lot

Measured by hand on 2026-10-10, ±1 mm: `ARM_D1` 113, `ARM_R2` 104, `ARM_R3` 97, `ARM_TIP` 174 mm
(the grasp surface, on the rubber pads, is 4 mm back from the tips). The reach check closed within
3 mm. A rebuild with different horns moved two of the lengths by 1 mm each.
