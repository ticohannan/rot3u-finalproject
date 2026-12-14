# Stage 10: Closing the loop on a task (planned)

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](../README.md) · Previous: [Stage 9](09-camera-mount-and-error-capture.md)

## What this stage is for

Stages 0 to 9 measure the arm. This stage **uses** the measurements so a real task (stacking pieces,
playing a board game) succeeds more often than open-loop motion allows. **Nothing here can be run
yet**: the page records the plan, so the stage has a place in the master flow chart and its pieces
can be filled in one at a time.

## You start with

- Stage 6's placement log: how often open-loop stacking works, and how the misses split into bias,
  direction effect and scatter.
- Stage 9's numbers: the camera mount, the half dead band of each joint, repeatability.

## You finish with

A task that meets a stated target (for example "19 of 20 pieces placed within 3 mm"), and a log that
shows it.

## Flow chart

```mermaid
flowchart TD
    A["Target for the task:<br/>how close, how often"] --> B{"Is same-direction repeatability<br/>(stage 9) good enough?"}
    B -- "no" --> C["The arm cannot do it open loop:<br/>a camera correction before contact is needed"]
    B -- "yes" --> D{"Is the direction effect<br/>(stage 9) small enough?"}
    D -- "no" --> E["Remove it: approach every target from the same side,<br/>or offset each command by the half dead band"]
    D -- "yes" --> F["Open loop with the stage 5 calibration is enough"]
    E --> G["Log placements again (stage 6 method)"]
    F --> G
    C --> H["Look, correct, then touch:<br/>camera measures the miss just before contact"]
    H --> G
    G --> I{"Target met?"}
    I -- "no" --> A
    I -- "yes" --> J(["Task done"])
```

## Code used

None yet. Pieces that exist and what state they are in:

| Piece | Where | State |
| --- | --- | --- |
| Backlash compensation by direction and gravity side (`LASH ON`) | `ik_demo` in this repository, v1.2.0 | Tested on a PC. NOT YET RUN ON HARDWARE. Needs the `LASH` column of `robot_config.h` filled in (stage 4.4 or stage 9) |
| Gravity side and sag prediction | `studies/gravity-backlash` in this repository | Calculated only; backlash and stiffness are placeholders |
| Tracking with more joints (shoulder for distance, elbow for gripper pitch, roll for jaw angle) | Planned in `studies/arm-precision/docs/design.md`, stages 2 to 5 | Not written |
| Board-relative positions from AprilTags | `studies/arm-precision` (`armprec.targets`) in this repository | Run on the arm for measuring; not yet used to steer a pick |

## Step by step

Not written yet. The order planned, each step with the same pass test (20 placements, 19 or more
good, no joint at a limit, log saved):

1. **Same-side approach.** Change the task so every target is reached with every joint arriving
   from the same direction (overshoot and come back where needed). Stage 9 measured about 1 mm
   repeatability this way on Sir Pinch-a-lot, against up to 10 mm with mixed directions.
2. **Dead-band compensation.** Offset each joint's command by its half dead band toward the side it
   arrives from; compare with step 1 using the stage 6 log.
3. **Gravity side.** For loaded joints, take the side from the direction gravity pulls in that pose
   instead of the direction of motion.
4. **Shoulder into the tracking loop**, holding a set distance to the target; then elbow, then roll.
5. **Look, then touch.** Just before contact, measure the target's position relative to the gripper
   with the camera and correct the last move.

## Record

Section 10 of `RECORD.md`: the target, which steps were used, and the placement log before and after.

## Check before moving on

- [ ] There is no next stage. The task's own target is the check.

## If it goes wrong

To be written with the first runs.

## Example: Sir Pinch-a-lot

Not started. The stage 9 numbers suggest that same-side approach alone brings the grasp point to
about 1 mm repeatability, which a piece designed to settle itself when placed slightly off center
can absorb (see `studies/stackable-pieces`).
