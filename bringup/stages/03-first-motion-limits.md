# Stage 3: First motion, one joint at a time: safe limits and direction of travel

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 2](02-measure-geometry.md) · Next: [Stage 4](04-pulse-to-angle.md)

## What this stage is for

A hobby servo is told where to go by the **width of a pulse**, in microseconds (µs): about 500 µs is
one end of its travel, 2500 µs the other, 1500 µs the middle. On an assembled arm you do not yet know
two things about any joint:

- **How far it may travel.** Long before the servo runs out of travel, a bracket hits another
  bracket, the gripper hits the table, or a cable pulls tight. Driving a servo into such a stop makes
  it push with full force, buzz, heat up and eventually fail.
- **Which way it turns.** Depending on which way round the servo was fitted, a bigger pulse may raise
  the link or lower it.

This stage finds both, for one joint at a time, slowly, with the program `servo_tester`. It is the
first time the arm moves under power.

## You start with

- Stage 0 done (`SCAN` lists `0x40`), stage 1's joint table and conventions.
- `servo_tester` on the Mega (uploaded in stage 0).

## You finish with

For every joint: the **lowest and highest safe pulse**, what stops it at each end, and the **sign**
(does the angle go up or down when the pulse goes up). Also a **rest pose** in which the arm can
safely go limp.

## Flow chart

```mermaid
flowchart TD
    A["Servo power ON, hand on the switch"] --> B["Select the joint: SEL c"]
    B --> C["Support the arm, give the first pulse: START 1500"]
    C --> D{"Does it push against<br/>something or buzz?"}
    D -- "yes" --> E["Release all: !<br/>then START at 1300 or 1700 instead"] --> D
    D -- "no" --> F["Open the window a little: LIM c lo hi"]
    F --> G["JOG toward the low-pulse end, small steps"]
    G --> H{"Close to contact,<br/>binding, a tight cable,<br/>or the end of useful travel?"}
    H -- "not yet" --> F
    H -- "yes: stop before it" --> I["Record the end: LO"]
    I --> J["Same toward the high-pulse end: HI"]
    J --> K["Note the direction: pulse up means angle up or down?"]
    K --> L["Optional: SWEEP the whole range and watch"]
    L --> M{"More joints?"}
    M -- "yes, next one outward" --> B
    M -- "no" --> N["Find and write down a rest pose"]
    N --> O(["Stage 4"])
```

## Code used

| Code | Where | Version | What has been run |
| --- | --- | --- | --- |
| `servo_tester` | `firmware/servo_tester/servo_tester.ino` in this repository | 3.0 | Compiled for the Mega and tested on a PC with a simulated servo board. v3.0 itself is NOT YET RUN ON HARDWARE. `START`, `GO`, `LIM`, `JOG` and `SWEEP` are unchanged from v2.3, which found Sir Pinch-a-lot's limits on 2026-09-20. `LO`, `HI` and the saved session are new in v3.0 |

How `servo_tester` keeps you safe: no channel sends a pulse until you `START` it; every command is
cut off at the channel's **soft limits** (1300 to 1700 µs until you widen them); moves are slow (5 µs
every 20 ms); any key pressed during a move pauses it.

## Step by step

### 3.1 Connect

1. Servo power **off**. Arduino IDE: **Tools > Serial Monitor**, 115200 baud, Newline. If the Mega
   has another program on it, upload `firmware/servo_tester/servo_tester.ino` again (stage 0.4).
2. You should see `# READY servo_tester v3.0`. Type `SCAN`; it should list `0x40`.
3. Type `ARM A` (any one letter; it labels your arm in the data lines).
4. If it printed `saved mapping session restored` and that session is not for this arm: `NEW YES`
   erases it.
5. Put the arm in a pose where no joint is near a stop: roughly upright and loosely folded.
6. Servo power **on**. Nothing should move.

Commands are typed in the Serial Monitor's top line and sent with Enter.

### 3.2 One joint: first pulse

Work from the base outward: channel 0, then 1, 2, 3, 4, and the gripper last. `c` below is the
channel number.

1. `SEL c` selects the channel. Every motion command acts on the selected channel only.
2. **Hold the arm with one hand** so the link cannot swing far. `START 1500`. The servo jumps to
   1500 µs at full speed, then holds.
3. If the joint is pushing against something (it buzzes, or a bracket is pressed against another):
   type `!` (releases every channel; the arm goes limp, so keep holding it), move the joint by hand
   toward the middle of its free travel, and start it at another pulse, for example `START 1300` or
   `START 1700`.

Start the joints **inboard** of the one you are testing too, so they hold still: for the elbow, the
base and shoulder should already be holding.

### 3.3 One joint: find the two ends

1. Widen the allowed window a little: `LIM c 1150 1850`.
2. `JOG` starts jog mode. In jog mode single keys act at once (press Enter after each in the Arduino
   Serial Monitor; several at once, like `+++`, also works):

   | Key | Does |
   | --- | --- |
   | `+` / `-` | One step up or down in pulse |
   | `1` `2` `3` `4` | Step size 1, 5, 10 or 25 µs |
   | `q` | Leave jog mode |
   | `!` | Release every channel and leave jog mode (hold the arm first) |

3. Press `3` (10 µs steps), then `-` repeatedly. Watch the joint, the brackets around it and every
   cable. Stop **before** any of these:
   - a bracket, servo or the gripper touches another part or the table;
   - the joint stops following the steps (it has hit something you cannot see);
   - a cable goes tight;
   - the servo buzzes;
   - the joint reaches a position you will never need.
4. If the jog stops because it reached the window's edge, press `q`, widen the window on that side
   (`LIM c 900 1850`, then `LIM c 700 1850` ...), and `JOG` again. The program never goes below
   500 µs or above 2500 µs.
5. When you have stopped just short of the low-pulse end: `q`, then `LO`. This records the end and
   pulls the live limit 30 µs inside it.
6. `JOG` again, go the other way with `+`, and at the high-pulse end: `q`, then `HI`.
7. `STAT` prints the channel's pulse, limits and state. Check that the limits are the ones you found.

`LO` is always the **low-pulse** end and `HI` the **high-pulse** end, whichever way the joint turns.

If an end is the program's own bound (500 or 2500 µs) with nothing touching, type `MARGIN 0` before
`LO` or `HI` for that joint and `MARGIN 30` afterwards, so the 30 µs margin does not cut off travel
that is really there.

### 3.4 One joint: direction

1. Send the joint to the middle of its range: `GO 1500` (or any pulse inside the limits).
2. `JOG`, press `+` a few times, and watch which way the link moves.
3. Compare with stage 1's conventions. Write **"+"** if a bigger pulse makes the angle bigger (for
   example the upper arm rises), **"−"** if it makes the angle smaller.

Either sign is fine. Stage 4 measures it exactly; today's note is a check on that measurement.

### 3.5 Optional: sweep the whole range

To watch the joint step through its range hands-free:

```
SWEEP 700 2300 50 500
```

It steps to the first pulse, on to the second and back to where it started, 50 µs at a time with a
500 ms pause after each step. The two ends are cut off at the soft limits, so it cannot leave the range
you found. Any key pauses it; `R` resumes, `X` stops. Watch for places where the motion hesitates or
a cable catches.

### 3.6 The gripper

```
SEL 5
START 1300
LIM 5 1000 2000
JOG
```

Jog to the widest opening that does not strain the linkage: `q`, then `LO` or `HI` (whichever end
that is in pulse). Jog closed until the jaws just touch each other without buzzing: `q`, then the
other one. A closed gripper pressing its jaws together stalls silently, so stop at first contact.

### 3.7 Rest pose

Find a pose in which the arm can be released without falling far: folded, gripper resting on the
table or on a soft pad. Jog each joint there, and note every channel's pulse (`SEL c`, `STAT`).
Before switching the servo power off, go to this pose.

The session (ends, margins) is saved in the Mega's memory after every command. After a reset the
saved ends are **not** applied by themselves: type `LIMRESTORE` to apply them again.

## Record

Section 3 of `RECORD.md`: per joint, the `LO` and `HI` pulses, what limits each end ("wrist bracket
meets the forearm bracket", "table", "cable", "end of servo travel"), the sign, and the rest pose.

## Check before moving on

- [ ] Every joint has been moved under power from one end of its range to the other with nothing touching.
- [ ] Every joint's `LO`, `HI`, the reason for each end, and its sign are in the record.
- [ ] `SWEEP` across each range runs without a hesitation or a cable catching (or you jogged the range end to end and saw none).
- [ ] The rest pose is written down and you have used it once.

## If it goes wrong

| Symptom | What to do |
| --- | --- |
| `ERR,...,NOT_STARTED` | The channel has no pulse yet: `START us` first |
| `ERR,...,ACTIVE,channel already holding` after `START` | The joint already has a pulse (the servo board kept it through a reset of the Mega). Move it with `GO us` instead, which is slowed down |
| A command seems to do nothing | The target was cut off at a soft limit: `STAT` shows the limits; widen them with `LIM c lo hi` |
| The arm drops when the Serial Monitor is opened or closed | Opening the port resets the Mega. The servo board keeps sending its pulses and the program picks them up again ("adopted"), so the arm should keep holding. If it drops, the servo board lost power or was reset: check its VCC wire |
| The joint jumps hard at `START` | Expected: the first pulse is not slowed down. Hold the arm, and start it near where it already is |
| The servo buzzes at an end you thought was free | Its gears are loaded or it reached its own internal stop. Back off 20 to 30 µs and record that as the end |
| The shoulder cannot lift the stretched-out arm, or sags and hums | It is near its strength limit. Fold the elbow in while testing the shoulder; note it in the record. See [error-sources.md](../error-sources.md), "sag" |

## Example: Sir Pinch-a-lot

Limits in use (µs), with MG996R servos at 5.6 V:

| Channel | Joint | Low | High | What limits it | Sign |
| --- | --- | --- | --- | --- | --- |
| 0 | base | 530 | 2470 | servo travel | + |
| 1 | shoulder | 530 | 2470 | servo travel | + |
| 2 | elbow | 530 | 2020 | brackets at the folded end | − |
| 3 | wrist pitch | 530 | 1470 | wrist brackets collide above 1500 | − |
| 4 | wrist roll | 500 | 2500 | servo travel (jaws sideways at both ends) | + |
| 5 | gripper | 1124 | 1920 | linkage; open at 1150, holds a 25 mm cube at 1580 | |

The first limits (2026-09-20) were found by jogging with the arm folded and restrained, at 2 µs per
25 ms, inside a 1000 to 2000 µs window. The gripper could not hold a small wooden block with bare
jaws; pads cut from a latex glove fixed that.
