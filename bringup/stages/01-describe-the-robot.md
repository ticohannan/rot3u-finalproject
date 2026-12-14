# Stage 1: Describe the robot on paper

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 0](00-bench-setup.md) · Next: [Stage 2](02-measure-geometry.md)

## What this stage is for

Before measuring anything you need agreed **names and directions**: which joint is which, what each
one does, which servo drives it, where "zero" is and which way counts as positive. Every later
number refers to these choices. A measurement of "+30°" is useless if nobody wrote down what 0° and
"+" mean.

No power is needed. Nothing moves except by hand.

## You start with

- The wired arm from stage 0, servo power **off**.
- Your robot record (`configs/<your_robot>/RECORD.md`).

## You finish with

- A **joint table**: one row per joint with its type, axis, channel, servo, and whether gravity loads it.
- The **zero and positive direction** of every joint, written down.
- A paint mark on every servo horn, so a later rebuild can be compared with today.

## Flow chart

```mermaid
flowchart TD
    A["Arm unpowered on the table"] --> B["Find every joint: move each by hand"]
    B --> C["For each joint: rotary, linear or gripper?"]
    C --> D["For each joint: where is its axis and which way does it point?"]
    D --> E["Note the servo model, the channel<br/>and which way the servo body faces"]
    E --> F{"Is the arm ROT3U-shaped?<br/>(vertical base axis, then three<br/>parallel level axes, then a roll)"}
    F -- "yes" --> G["Use the angle conventions<br/>of docs/robots/rot3u.md"]
    F -- "no" --> H["Write your own conventions page<br/>docs/robots/your_robot.md"]
    G --> I["Mark each horn against its bracket with a paint pen"]
    H --> I
    I --> J(["Stage 2"])
```

## Code used

None.

## Step by step

### 1.1 Find and name the joints

A **joint** is a place where one part of the arm moves against the next. A **link** is the rigid
part between two joints. Move each joint gently by hand (unpowered servos turn stiffly; do not force
them) and find all six.

![The six joints of a ROT3U arm in a side view](../figures/arm-joints.svg)

For each joint, decide its **type**:

| Type | Means | On a ROT3U |
| --- | --- | --- |
| Rotary (`ROT`) | One part turns about a line, the **axis** | Base, shoulder, elbow, wrist pitch, wrist roll |
| Linear (`LIN`) | One part slides along a line | None |
| Gripper (`GRIP`) | Jaws open and close; only "open" and "holding" matter | The gripper |

### 1.2 Find each axis

The axis of a rotary joint runs through the center of the servo's output shaft (under the horn
screw). On the far side of the bracket there is usually a pivot bolt or bearing on the same line.

| Joint | Its axis on a ROT3U | Loaded by gravity? |
| --- | --- | --- |
| 1 base | Vertical, through the base | No: the weight does not try to turn it |
| 2 shoulder | Level, across the arm | Yes: carries everything beyond it |
| 3 elbow | Level, across the arm, parallel to the shoulder's | Yes |
| 4 wrist pitch | Level, across the arm, parallel to the elbow's | Yes |
| 5 wrist roll | Along the gripper, through the wrist-pitch axis | No, or hardly |

"Loaded by gravity" matters from stage 4 on: a loaded joint always leans on one side of the small
looseness in its gears, an unloaded one can rest anywhere inside it.

### 1.3 Write down the servos

For every joint note:

1. The **channel** it is plugged into (stage 0 set these: 0 to 5, base outward).
2. The **servo model** printed on its label (for example MG996R or DS3235) and, if the label says,
   its travel (180° or 270°). Servos of different models turn by different amounts for the same
   change of pulse, so a joint with a different servo will have a different slope in stage 4.
3. **Which way the servo body faces**: for example "shoulder servo: label toward the robot's left,
   cable leaves toward the back". After a rebuild this is how you tell whether a servo went back the
   same way round. A servo fitted the other way round turns the joint the opposite way for the same
   pulse.
4. The **horn**: plastic or metal, and how the bracket is screwed to it.

### 1.4 Agree on zero and positive

For a ROT3U-shaped arm, use the conventions this repository's programs already use
([docs/robots/rot3u.md](../../docs/robots/rot3u.md)). All angles are in degrees.

First choose the robot's **forward**: the direction the arm will mostly work in. Looking down on the
robot, forward is the base frame's x axis.

![How the shoulder, elbow and wrist angles are defined](../figures/angle-conventions.svg)

| Joint | Zero is | Positive is |
| --- | --- | --- |
| θ1 base | The arm pointing forward | Turning counter-clockwise seen from above (toward the robot's left) |
| θ2 shoulder | The upper arm level, pointing outward | Raising it. Straight up is +90, leaning back is more than 90 |
| θ3 elbow | The forearm in line with the upper arm | Folding the forearm upward. Folding it **down** is negative, which is the usual working side |
| θ4 wrist pitch | The gripper in line with the forearm | Tipping the jaws up. Tipping them **down** is negative |
| θ5 wrist roll | The jaws closing sideways (the jaw faces parallel to the arm's vertical plane) | Clockwise seen from behind the gripper, looking the way it points |

The shoulder angle is measured against **level**. The elbow and wrist angles are each measured
against the **previous link's line**. That is why, in the figure, the elbow is −75° although the
forearm points only 10° below level: 65° − 75° = −10°.

Signs check, with the arm in front of the robot: raising the upper arm makes θ2 bigger; bending the
elbow down makes θ3 more negative; tipping the jaws down makes θ4 more negative.

If your arm is **not** ROT3U-shaped, write its conventions in a page `docs/robots/<your_robot>.md`
before measuring anything. `servo_tester` (stages 3 and 4) works for any servo-driven joints;
`ik_demo` (stages 5 and 6) only knows the ROT3U shape.

### 1.5 Mark the horns

A servo horn pushes onto a toothed shaft and can sit on any tooth. On an MG996R one tooth is 14.4°.
If a horn is ever taken off and put back one tooth over, every angle of that joint shifts by 14.4°
and nothing else looks different.

1. Put the arm in a pose you can repeat by eye, for example folded at rest.
2. With a paint pen draw a short line across each horn and onto the bracket or servo case beside it.
3. Take a photo of each joint for the record.

## Record

Section 1 of `RECORD.md`: the joint table (joint, type, axis, channel, servo model, body
orientation, horn, loaded or not), the forward direction you chose, the conventions used, and the
photos' file names.

## Check before moving on

- [ ] Someone else can read your joint table, point at each joint, and say which way is positive.
- [ ] Every joint has a channel and a servo model written down.
- [ ] Every horn carries a paint mark, and there is a photo of each joint.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| A joint will not turn by hand | Do not force it. Some gear trains are stiff unpowered; leave it for stage 3, where the servo moves it |
| Two arms of the same kit look different | Expected: brackets can be mounted through different holes. Describe the arm you have |
| You cannot tell where the wrist roll's zero is | Hold a square or a ruler against the jaws: at zero the jaws close across the arm's width, so their flat faces are vertical and parallel to the arm's plane |

## Example: Sir Pinch-a-lot

| Joint | Type | Channel | Servo | Loaded | Note |
| --- | --- | --- | --- | --- | --- |
| base | ROT | 0 | MG996R | no | The base axis is not under the center of the platform |
| shoulder | ROT | 1 | MG996R | yes | Close to the servo's strength limit with the arm stretched out; it let go when hot on 2026-12-08 and is due to be replaced (`docs/robots/servos.md`) |
| elbow | ROT | 2 | MG996R | yes | |
| wrist pitch | ROT | 3 | MG996R | yes | Bracket moved 90° on its horn; the brackets collide past about −86° |
| wrist roll | ROT | 4 | MG996R | no | |
| gripper | GRIP | 5 | MG996R | no | Rubber pads on the jaws |

Aluminum horns on every joint ("Rev B"; it was first built with the kit's plastic horns).
