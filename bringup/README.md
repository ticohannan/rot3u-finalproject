# From a kit to a camera-guided arm: the ROT3U bring-up guide

**Version:** 0.1.0
**Status:** DRAFT. First version; no arm has been taken through it from start to finish yet
**Updated:** 2026-11-22
**Applies to:** ROT3U-type 6-servo arms on an Arduino Mega 2560 and a PCA9685 servo board; the code versions listed in [code-versions.md](code-versions.md)

"Bring-up" means taking a machine from *just assembled, nothing known about it* to *doing a job
reliably*, in small steps that are each checked before the next one starts. This guide is the map of
those steps for a ROT3U arm, and the directions for each one.

It is written for someone who has just bought a kit and has not done this before. Words that may be
new are explained in the [glossary](glossary.md).

**The one rule.** Every stage uses only what earlier stages measured **on your own arm**. Arms sold
under the same name differ: bracket holes, servo models, the tooth a servo horn was pushed onto. A
number copied from another arm, a drawing or a data sheet is a guess until you have measured it.
Where this guide shows numbers from the arm "Sir Pinch-a-lot", they are examples of what a result
looks like, not values to use.

## 1. The master flow chart

Two tracks run side by side: the **arm track** (stages 0 to 6, no camera) and the **camera track**
(stage 7, camera on the desk, no arm). They join at stage 8. Solid arrows are the normal order and
are labeled with what one stage hands to the next. Dashed arrows are the ways back: a later stage
finds that an earlier number was wrong, and the earlier stage is repeated for that joint.

```mermaid
flowchart TD
    START(["A built kit, nothing known"]) --> S0

    subgraph ARM["Arm track: no camera"]
        S0["<b>Stage 0</b><br/>Bench and safety set-up"]
        S1["<b>Stage 1</b><br/>Describe the robot on paper:<br/>joints, axes, servos, directions"]
        S2["<b>Stage 2</b><br/>Measure the link lengths<br/>with a ruler"]
        S3["<b>Stage 3</b><br/>First motion, one joint at a time:<br/>safe limits, direction of travel"]
        S4["<b>Stage 4</b><br/>Pulse-to-angle map<br/>for every joint"]
        S5["<b>Stage 5</b><br/>Table frame, moves by coordinates,<br/>touch test"]
        S6["<b>Stage 6</b><br/>Open-loop block stacking<br/>and the error log"]
        S0 -- "board answers,<br/>record started" --> S1
        S1 -- "joint table" --> S2
        S2 -- "four lengths,<br/>rough DH table" --> S3
        S3 -- "limits and direction<br/>per joint" --> S4
        S4 -- "robot_config.h" --> S5
        S5 -- "corrected offsets,<br/>paper frame" --> S6
    end

    subgraph CAM["Camera track: camera on the desk"]
        S7["<b>Stage 7</b><br/>Camera check, colors,<br/>focal length and lens"]
    end

    START --> S7
    S6 -- "placement log" --> S8
    S7 -- "camera record,<br/>color ranges" --> S8
    S8["<b>Stage 8</b><br/>Camera on the gripper:<br/>blob detection, 2-axis tracking"]
    S9["<b>Stage 9</b><br/>Camera as the ruler: camera mount,<br/>dead bands, backlash, sag, the rest"]
    S10["<b>Stage 10</b> (planned)<br/>Closing the loop on a task"]
    S8 -- "tracking that centers<br/>without hunting" --> S9
    S9 -- "error table for this arm" --> S10

    S5 -. "joint offsets" .-> S4
    S6 -. "misses that repeat" .-> S5
    S9 -. "slopes, offsets,<br/>dead bands" .-> S4
    S9 -. "camera mount" .-> S8

    classDef planned stroke-dasharray: 6 4
    class S10 planned
```

## 2. The stages

| # | Stage | The question it answers | Main tool | Tool status |
| --- | --- | --- | --- | --- |
| 0 | [Bench and safety set-up](stages/00-bench-setup.md) | Is everything wired, powered and installed so that nothing moves until I say so? | `servo_tester` (`SCAN` only) | v2.3 run on the arm; v3.0 not yet |
| 1 | [Describe the robot on paper](stages/01-describe-the-robot.md) | What joints does it have, which servo drives each, and which way is "positive"? | pencil, the record sheet | no code |
| 2 | [Measure the link lengths](stages/02-measure-geometry.md) | How long is each link, to about a millimeter? | ruler | no code |
| 3 | [First motion: limits and direction](stages/03-first-motion-limits.md) | How far can each joint travel safely, and which way does a bigger pulse turn it? | `servo_tester` | jog, sweep and limits run on the arm with v2.3; v3.0 not yet |
| 4 | [Pulse-to-angle map](stages/04-pulse-to-angle.md) | What pulse puts each joint at a given angle? | `servo_tester` | v3.0 mapping commands NOT YET RUN ON HARDWARE |
| 5 | [Table frame and touch test](stages/05-table-frame-and-touch-test.md) | Where is the arm on the table, and how far off does the gripper land? | `ik_demo`, `touch_refit.py` | `ik_demo` v0.4 run on the arm; v1.2.0 not yet in full |
| 6 | [Open-loop stacking](stages/06-open-loop-stacking.md) | Can it stack blocks at set places, how often, and with what error? | `ik_demo` | `ik_demo` v0.4 run on the arm; v1.2.0 not yet in full |
| 7 | [Camera on the desk](stages/07-camera-on-the-bench.md) | Does the camera work, what colors are my blocks, what is the lens like? | color picker, `calibrate-camera` | picker used with a camera; web tool not yet |
| 8 | [Camera tracking with two joints](stages/08-camera-tracking-2-axis.md) | Can the arm keep a block centered in its camera? | Demo 4 notebook, `servo_bridge` | notebook v0.1 run on the arm; v0.3 on the simulator |
| 9 | [Camera mount and error capture](stages/09-camera-mount-and-error-capture.md) | Where exactly is the camera, and how big is each source of error? | arm-precision notebook | run on the arm once (2026-11-22) |
| 10 | [Closing the loop](stages/10-closing-the-loop.md) | How are the measured errors used to do a task better? | planned | nothing to run yet |

"Tool status" is a summary. The exact version, where it lives and what has really been run are in
[code-versions.md](code-versions.md), and each stage page repeats the rows it uses.

## 3. How to use the guide

1. **Go in order.** Stage 7 is the one exception: it needs no arm, so do it whenever you like before
   stage 8.
2. **Keep one record per arm.** Copy [worksheets/robot-record-template.md](worksheets/robot-record-template.md)
   to `configs/<your_robot>/RECORD.md` at stage 0 and fill in a section at every stage. Each number
   goes in with **how** it was measured and **how good** it is (for example "ruler, ±1 mm").
3. **Pass the check at the end of a stage before starting the next.** Every stage page ends with
   "Check before moving on". If a check fails, the page says which earlier stage to go back to.
4. **Stop when the arm does what you need.** A hard-coded demo needs stages 0 to 3. Picking blocks by
   coordinates needs 0 to 6. Camera work needs all of it.

Every stage page has the same parts, in the same order:

| Part | What it tells you |
| --- | --- |
| What this stage is for | The idea, in plain words |
| You start with | What must already exist (from earlier stages) |
| You finish with | The files and numbers this stage produces |
| Flow chart | The steps and decisions of the stage |
| Code used | Program, where it lives, its version, and what has been run |
| Step by step | What to do and type, and what you should see |
| Record | What to write in your robot record |
| Check before moving on | The test for leaving the stage |
| If it goes wrong | Symptoms and fixes |
| Example | What Sir Pinch-a-lot measured at this stage |

## 4. What an arm collects along the way

```mermaid
flowchart LR
    R["RECORD.md<br/>(every stage adds to it)"]
    C["robot_config.h<br/>(this arm: lengths, limits,<br/>pulse-to-angle lines)"]
    T["task_config.h<br/>(this job: paper frame,<br/>block size, destination)"]
    K["camera file and color profile<br/>(this camera, this room)"]
    M["camera mount<br/>(where the lens is on the gripper)"]
    O["observations<br/>(measured errors of this arm)"]
    S2x["Stages 1-2"] --> C
    S34["Stages 3-4"] --> C
    S5x["Stage 5"] --> C
    S5x --> T
    S7x["Stage 7"] --> K
    S8x["Stage 8"] --> M
    S9x["Stage 9"] --> M
    S9x --> O
    S9x --> C
    C --> USE["Every program that moves the arm reads robot_config.h"]
```

`robot_config.h` is the one file that describes your arm to every program. It starts as a copy of
`configs/templates/robot_config_template.h` with made-up numbers and `CAL_VALID false` (programs that
read it then refuse to move the arm), and each stage replaces made-up numbers with measured ones.

## 5. When something changes, go back to here

| What changed | Go back to | Why |
| --- | --- | --- |
| A servo was replaced, or its horn was taken off and put back | Stage 3 for that joint, then stage 4 for that joint, then the stage 5 touch test | The horn may sit on a different tooth (one tooth of an MG996R is 14.4°, about 160 µs), and a different servo model has a different range and slope |
| A bracket was moved to other holes, or a link was rebuilt | Stage 2, then stage 3 for the joints on that link | Lengths and collision points changed |
| The gripper pads or jaws changed | Stage 2 (`ARM_TIP`), stage 4 gripper pulses | The grasp point moved |
| The servo supply voltage or the wiring changed | Stage 3 quick check of every joint; stage 9 repeat | Speed and holding strength depend on voltage; calibrate at the voltage you run |
| A different PCA9685 board | Stage 4 for every joint (a quick 2-point check may show nothing moved) | Boards differ by a few percent in their pulse timing |
| The paper or the robot moved on the table | Stage 5, frame only | The arm's place in the table frame changed |
| A different camera, lens, picture size or orientation | Stage 7, then stage 9 from the lens calibration | The picture's geometry changed |
| The camera or its bracket was touched | Stage 9 from the mount fit | The mount changed |
| The room lighting or the blocks changed | Stage 7, colors only | The color ranges changed |

## 6. More in this folder

| Page | What |
| --- | --- |
| [glossary.md](glossary.md) | Every term the stage pages use |
| [error-sources.md](error-sources.md) | Every source of error met so far: what it looks like, how big it was, which stage measures it, what is done about it |
| [code-versions.md](code-versions.md) | The exact code each stage uses, how to get that version, and the list of open gaps |
| [worksheets/](worksheets/) | The robot record template and the CSV files for the touch test and the placement log |
| [figures/](figures/) | The drawings, and the script that draws them |
| [maintaining.md](maintaining.md) | How this guide is versioned, changed and checked |
| [CHANGELOG.md](CHANGELOG.md) | What changed in each version of the guide |

## 7. Safety, for every stage

These arms are small, but a servo at full speed can pinch a finger, throw a block or tear its own
cable out.

- The servo power supply has a **switch you can reach** without leaning over the arm. Switching it
  off is always the right first reaction.
- Servo power **never** comes from the Arduino's 5 V pin.
- A joint whose position is unknown gets its first pulse with **your hand supporting the arm**: the
  servo jumps to that pulse at full speed.
- **One joint at a time** until stage 5.
- When a servo **buzzes or gets hot**, it is pushing against something. Move it back or switch off.
- Before a servo is released (goes limp), **hold the arm**: a limp arm falls.
- Rehearse every new motion slowly and in the air before doing it at table height.

## 8. License

BSD 3-Clause. Copyright (c) 2026 Tico Hannan. See [LICENSE](LICENSE).
