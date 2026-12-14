# Stage 4: The pulse-to-angle map for every joint

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 3](03-first-motion-limits.md) · Next: [Stage 5](05-table-frame-and-touch-test.md)

## What this stage is for

Stage 3 found how far each joint may go, in pulses. To send a joint to an **angle**, a program needs
the rule that turns an angle into a pulse. For a hobby servo that rule is very nearly a straight
line:

**pulse = US0 + USPD × angle**

- **USPD** ("µs per degree") is the slope: how many microseconds turn the joint by one degree. About
  10 to 11.5 for an MG996R. A minus sign means the joint turns the other way.
- **US0** is the pulse at which the joint is at 0° in your conventions.

![The pulse-to-angle line of one joint, with its measured points and limits](../figures/pulse-to-angle.svg)

You find the line for each joint by sending it to a few pulses, measuring the angle at each, and
letting `servo_tester` fit the line. This is the joint's **calibration**. You also measure the
joint's **play**: the small range it can rest in without the servo noticing.

## You start with

- Stage 3's limits (in `servo_tester`'s saved session, and in your record).
- Stage 1's angle conventions.
- A ruler; a phone with a level app helps (iPhone: Measure > Level; Android: any bubble level that
  shows degrees). Grid paper for the base.

## You finish with

- `robot_config.h` with a measured line and limits for every joint, the gripper's open and hold
  pulses, and `CAL_VALID true`.
- Per joint in the record: the points, the fit, its scatter, and the play.

## Flow chart

```mermaid
flowchart TD
    A["For each joint, base outward"] --> B["Define it: JT, LOAD, PREC"]
    B --> C["Go to a pulse: GO us"]
    C --> D["Measure the angle<br/>(level app, ruler, or grid paper)"]
    D --> E["Enter the point: PT, PTD, PTH or PTXY"]
    E --> F{"3 to 5 points spread<br/>over the whole range?"}
    F -- "no" --> C
    F -- "yes" --> G["Measure the play: WIG,<br/>or points from both sides"]
    G --> H["FIT"]
    H --> I{"Scatter within your<br/>reading precision,<br/>slope plausible?"}
    I -- "no" --> J["PTS, delete the worst point,<br/>measure it again"] --> H
    I -- "yes" --> K{"More joints?"}
    K -- "yes" --> A
    K -- "no" --> L["Gripper: SETP OPEN, SETP HOLD"]
    L --> M["EXPORT, paste into robot_config.h,<br/>CAL_VALID true"]
    M --> N["Cross-check one slope<br/>by the chord method"]
    N --> O(["Stage 5"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| `servo_tester` | `firmware/servo_tester/servo_tester.ino` in this repository | 3.0 | Compiled for the Mega and tested on a PC with a simulated servo board. The mapping commands of this stage (`JT`, `PT...`, `FIT`, `WIG`, `EXPORT`) are NOT YET RUN ON HARDWARE. Sir Pinch-a-lot's calibration of 2026-10-11 was taken with v2.3 and fitted by hand |
| `rot3u_kin.py` | `tools/rot3u_kin.py` in this repository | (no version number) | Tested on a PC; used by the repository's tests |

The full reference for the mapping commands is
[docs/guides/joint-mapping.md](../../docs/guides/joint-mapping.md). What follows is enough to map a
ROT3U arm.

## Step by step

### 4.1 Connect

As in stage 3.1. After the `# READY` line, start every joint at a pulse inside its range (`SEL c`,
`START us`, holding the arm), then type `LIMRESTORE` to apply the ends you saved in stage 3. A joint
that is still holding from before answers `channel already holding`: it needs no `START`; move it
with `GO us`.

### 4.2 One joint: define it

```
SEL 1
JT ROT shoulder
LOAD 1
PREC 2
```

| Command | Meaning |
| --- | --- |
| `JT ROT name` | Joint type (rotary) and a name of up to 8 characters: `base`, `shoulder`, `elbow`, `wrist`, `roll` |
| `LOAD 1` or `LOAD 0` | 1 if gravity loads the joint (shoulder, elbow, wrist pitch), 0 if not (base, roll). From stage 1's table |
| `PREC 2` | How well you can read an angle, in degrees. 2 is honest for a level app or a hand ruler |

### 4.3 One joint: take the points

Take **3 to 5 points spread over the whole range**: one near each end and the rest between. Two
points always fit a line perfectly and hide a bad reading; see the example at the end of this page.

At each point:

1. `GO us`, for example `GO 900`. Wait for `# at 900 us`.
2. Measure the angle (table below).
3. Enter it.

| Joint | How to measure | Enter |
| --- | --- | --- |
| Base | Tape grid paper under the gripper. Lower the jaw tips close to the paper and read their (x, y) on the grid in cm, at 3 or more pulses. The program fits a circle: it finds the angles **and** where the base axis is on the paper | `PTXY x y` |
| Shoulder | Level app along the upper arm, in the arm's vertical plane. Level pointing outward is 0, straight up is 90, leaning back is 180 minus the reading | `PT angle` |
| Shoulder, with a ruler only | Horizontal offset `dx` (outward +) and vertical offset `dz` (up +) from the shoulder axis to the elbow axis, in mm. Works at any angle | `PTD dx dz` |
| Elbow | Keep the shoulder still. Measure the upper arm's angle once and type `REF that_angle`. Then measure the **forearm's** angle above level at every point; the program subtracts | `REF a`, then `PT angle` or `PTD dx dz` along the forearm |
| Wrist pitch | Keep shoulder and elbow still. `REF` = the forearm's angle above level. Then measure the **gripper's** angle above level at every point | `REF a`, then `PT angle` or `PTD dx dz` along the gripper |
| Wrist roll | 0 with the jaws closing sideways, ±90 a quarter turn either way. A square against the jaws is enough | `PT 0`, `PT 90`, `PT -90` |

Type `REF 0` again before measuring a joint whose angle is taken against level (the shoulder).

Signs: a link pointing up and outward has a positive angle above level; pointing down and outward,
negative. The level app shows no sign: you supply it.

**Reading tips.** Tape a straight stick or a 30 cm ruler along a short link and measure the stick:
1 mm of reading error on a 300 mm lever is 0.2°, on a 50 mm link it is 1.1°. Heights read from a
ruler standing on the table are better than diagonal measurements. Put your eye level with the mark.

### 4.4 One joint: the play

Every joint has some **play**: the gears have a little slack (**backlash**) and the servo ignores
very small errors (its **dead band**). Inside the play the joint can rest anywhere, so where it
stops depends on which side it arrived from, or on which way gravity pulls it.

![Where a joint rests depends on the side it arrived from](../figures/play-and-direction.svg)

Measure it directly:

1. Hold the joint at a pulse in the middle of its range.
2. Put a ruler against the link at a known distance `R` (mm) from the joint's axis, the farther the
   better.
3. Push the link gently one way until it resists; read the position `a` (mm). Push gently the other
   way; read `b`.
4. `WIG a b R`.

For a joint that gravity loads, do this where the link is roughly balanced, or note which way the
load pushes. The reference guide's section 2.3 explains the finer method (`SIDE`, `APPR`), which
takes points from both sides of the play.

### 4.5 One joint: fit and check

`FIT` prints the line (`US0`, `USPD`), the play, the error at every point, and warnings.

| Warning | What to do |
| --- | --- |
| only 2 points | Add a third |
| unusual slope | Check that the right link was measured and the units are degrees. MG996R joints come out at about 10 to 11.5 µs per degree; a servo with wider travel (for example a 270° type) will be near 7.4, which is right for that servo |
| scatter larger than your precision | `PTS` lists the points; delete the worst with `PTDEL n`, measure it again, `FIT` again |
| extrapolating | Add a point near that end of the range |
| lash not identifiable | Use `WIG`, or take points from both sides |

Compare the sign of `USPD` with the sign you noted in stage 3.4. If they disagree, an angle was
entered with the wrong sign.

### 4.6 The gripper

```
SEL 5
JT GRIP gripper
```

1. `JOG` until the jaws are open well wider than a block; `q`; `SETP OPEN`.
2. Put a block between the jaws. `JOG` until they hold it firmly **without the servo buzzing**; `q`;
   `SETP HOLD`.

### 4.7 Export into your robot file

1. `EXPORT`. It prints a block between `// ---- BEGIN SERVO_TESTER EXPORT` and
   `// ---- END SERVO_TESTER EXPORT ----`.
2. Select the block in the Serial Monitor and copy it.
3. Open `configs\<your_robot>\robot_config.h` (made in stage 2). Replace the lines from
   `const JointCal JOINTS[] = {` to the closing `};` and the `const GripCal GRIP = ...;` line with the
   copied ones. Keep the `// ch...` comment lines: they record how each joint was measured.
4. Check the rows are in order: channel `0` base, `1` shoulder, `2` elbow, `3` wrist, `4` roll.
5. If the export suggests a `FRAME` line (from the base's `PTXY` points), copy it into your record:
   stage 5 uses it.
6. Set `#define CAL_VALID  true`.
7. Save. Commit the file to git so today's calibration can be found again:
   ```
   git add configs\my_robot
   git commit -m "my_robot: first joint calibration"
   ```

Each row reads: channel, type, `US0`, `USPD`, lowest pulse, highest pulse, play in degrees (`LASH`),
loaded or not, name.

### 4.8 Check the file with a pose you can see

Read the six pulses of the pose the arm is holding (`SEL c` and `STAT` for each channel), then in the
WinPython Command Prompt, from the `rot3u-robots` folder:

```
pip install numpy
python tools\rot3u_kin.py configs\my_robot\robot_config.h 1812 1693 1451 1457 500
```

with your five arm pulses (channels 0 to 4) in place of the example numbers. It prints the joint
angles and where the jaw tips should be, in mm from the base axis (x forward, y to the left, z up
from the table). Compare with the arm: are the angles what you see, and is the tip height within a
centimeter or so of a ruler reading? Large disagreement means a row was pasted in the wrong order or
an angle was measured against the wrong reference.

### 4.9 Cross-check a slope by the chord method

This check needs no angle reading at all, so it catches mistakes the level app cannot.

![The chord method: the angle from a ruler measurement between two marks](../figures/chord-method.svg)

1. Choose a joint and two pulses that should be 20° apart according to your new line
   (20 × USPD microseconds apart).
2. Hold a card beside the tip of the link (or of a stick taped to it). `GO` to the first pulse and
   mark where the tip is. `GO` to the second and mark again. Arrive at both from the same side.
3. Measure the straight distance between the marks (the chord, `c`) and the distance from the joint
   axis to the tip (`R`).
4. The angle really turned is θ = 2 × asin(c / (2 × R)). For small angles θ ≈ 57.3 × c / R degrees.
5. If it differs from 20° by more than about half a degree, correct the slope:
   new USPD = old USPD × 20 / θ, and move `US0` so that the pulse at a well-known pose stays the same.

## Record

Section 4 of `RECORD.md`: per joint, the points (pulse, reading, method), `US0`, `USPD`, scatter,
the play (`WIG` numbers), and the chord check. The date and the supply voltage.

## Check before moving on

- [ ] Every arm joint has 3 or more points and a `FIT` with no warnings left unexplained.
- [ ] The sign of every `USPD` matches stage 3's direction note.
- [ ] `rot3u_kin.py` on a pose you can see gives angles and a tip position that match the arm.
- [ ] At least one gravity-loaded joint passed a chord check.
- [ ] `robot_config.h` is saved under `configs/<your_robot>/`, says `CAL_VALID true`, and is committed.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| `FIT` gives a slope near 0 or a huge one | Points were entered for the wrong channel (`SEL`), or the same angle was typed for every pulse |
| The elbow's or wrist's line is offset by tens of degrees | `REF` was not set, or was left over from the previous joint |
| The fit is good but `rot3u_kin.py` disagrees with the arm | The rows are not in base-to-roll order, or `ARM_*` lengths are still the template's |
| A row in the `EXPORT` block is a comment marked `INVALID` | That joint's lowest pulse is not below its highest (ends swapped, or the margins overlap): redo its `LO` and `HI` (stage 3.3) |
| A joint is missing from the `EXPORT` block | It has no points yet: `EXPORT` only fits channels that have data |
| Angles drift between sessions | Check the supply voltage; check the horn's paint mark (stage 1.5); a loose horn screw lets the horn slip on its teeth |

## Example: Sir Pinch-a-lot

Calibration of 2026-10-11 (level app and ruler, pulses jogged with `servo_tester` v2.3, lines fitted
by hand):

| Joint | US0 | USPD (µs/deg) | Points | Note |
| --- | --- | --- | --- | --- |
| base | 1475.6 | 10.901 | 3 grid points, circle fit | base axis found at (−5.2, −1.1) cm on the paper |
| shoulder | 408.8 | 10.625 | 3 (725 → 30°, 1380 → 90°, 1480 → 102°) | worst error 1.4° |
| elbow | 332.1, later 391.1 | −11.587, later −10.928 | **2** | see below |
| wrist pitch | 519.5 | −11.111 | 3 | after moving the bracket 90° on its horn |
| wrist roll | 500.0 | 11.111 | 2 | 90° per 1000 µs |

**Why two points are not enough.** The elbow's line came from two readings. Six weeks later a chord
check (tip 250 mm from the elbow axis, 20° commanded, chord 92 mm, so 21.2° turned, ±0.3°) showed
the elbow turns 6 % more than the line said. Nothing in the two-point fit could have shown that. The
slope was corrected to −10.928 on 2026-11-22.

A loose MG996R on the bench, measured by the chord method with a 324 mm pointer: 11.3 µs per degree,
straight within 0.8° over 1000 to 2000 µs, dead band 10 µs (about 0.9°).
