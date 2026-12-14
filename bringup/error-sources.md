# Sources of error: what keeps the gripper from landing where it was sent

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](README.md)

Every reason met so far, in the order a command travels: from the number the program sends, through
the electronics, the servo, the joint and the structure, to the table and the camera. For each one:
what it looks like, how big it was on Sir Pinch-a-lot (an MG996R arm; your arm's numbers will
differ), which stage measures it, and what is done about it.

"Size" entries give the method and date. An empty size means it has not been measured.

## 1. From the command to the servo

| Source | What it is, and what it looks like | Size on Sir Pinch-a-lot | Measured in | What is done about it |
| --- | --- | --- | --- | --- |
| **Pulse step size** | The servo board can only make pulses in steps. A command between two steps is rounded | 4.89 µs per step, about 0.45° of joint angle (from the board's timing, 50 pulses per second) | Fixed by the board | Stage 9's fits use the pulse as the board really sends it. Finer moves than one step are impossible |
| **Board timing tolerance** | The board's internal clock differs from board to board by a few percent, so "1500 µs" is not the same pulse on two boards | Not measured | Stage 4 takes it in | A calibration belongs to the board it was taken with |
| **Supply voltage** | A servo is faster and stronger at higher voltage, and sags less. Thin wires and no capacitor let the voltage dip when several servos start | 5.6 V. The first wiring (20 AWG) was good for one servo moving at a time only; replaced by 18 AWG and a 2200 µF capacitor | Stage 0 | Keep one voltage. Thick wire, capacitor at the board |

## 2. Inside one joint

| Source | What it is, and what it looks like | Size on Sir Pinch-a-lot | Measured in | What is done about it |
| --- | --- | --- | --- | --- |
| **Servo dead band** | The servo's own electronics ignore errors below a threshold, so it does not hunt. Tiny commands do nothing | 10 µs, about 0.9°, on a loose MG996R (1 µs steps from one side, 2026-09-20) | Stage 4, stage 8 (C.3), stage 9 | Part of the "half dead band" below |
| **Backlash** | Slack between gear teeth and in the horn and bracket screws. The joint can rest anywhere in a small gap; where it stops depends on the side it came from or the way gravity pulls | Half dead band (dead band and backlash together) per joint: base 3.7, shoulder 7.3, elbow 9.8, wrist 6.0 µs = 0.34°, 0.69°, 0.85°, 0.54° (camera, 2026-11-22). At the gripper: up to 10 mm between arrival directions | Stage 4.4 (`WIG`), stage 9 section 6 | Arrive from the same side every time (about 1 mm repeatability), or offset the command by the half dead band (stage 10) |
| **Stiction (stick-slip)** | A joint at rest needs more push to start than to keep moving. Small steps do nothing, then one step makes a jump | Seen as jerky motion in tracking (2026-11-15); share of steps that do nothing not yet recorded | Stage 8 (C.3 slop staircase) | A dead band in the tracker at least as wide as the biggest jump |
| **Slope error** | The µs-per-degree of the stage 4 line is off, so errors grow with distance from the calibration points | Elbow 6 % (two-point fit; found by chord check 2026-11-22). Bench servo 11.3 µs/° | Stage 4.9 (chord), stage 9 (angle check, 4c) | Three or more points per joint; chord check; correct `USPD` |
| **Offset error** | The whole line is shifted: the joint's zero is not where the file says. A horn one tooth over is 14.4° (about 160 µs) | Base −2.9°, wrist +3.3° after the first calibration (touch test 2026-10-11); shoulder about −8° still open (camera fit 2026-11-22) | Stage 5 (touch test), stage 9 | Refit `US0`; paint marks on the horns |
| **Servo not perfectly straight-line** | Angle against pulse bends slightly | Worst 0.8° from a straight line over 1000 to 2000 µs (bench servo, chord method) | Stage 4 (the fit's scatter) | Accepted. More points show it |
| **Gripper linkage play** | The jaw linkage has its own slack; a closed gripper still has loose tips | About 1 mm at the jaw tips (2026-09-20) | Stage 3.6, 4.6 | Find the hold pulse on a real block; friction pads |

## 3. The arm as a structure

| Source | What it is, and what it looks like | Size on Sir Pinch-a-lot | Measured in | What is done about it |
| --- | --- | --- | --- | --- |
| **Sag** | Gears, horns and brackets give under the arm's own weight. The farther the reach, the lower the gripper | Not measured. Calculated holding torque with the arm straight out: shoulder 0.79 N·m, close to the servo's limit; elbow 0.41; wrist 0.14 | Planned (stage 9.8) | The touch test absorbs it in the area it covers. A stronger shoulder servo is being considered |
| **Gravity side flips** | A loaded joint leans on one side of its play. When the weight passes over the joint's axis, it falls to the other side and the angle jumps by the full play | Calculated: shoulder flips with the upper arm past about 101° to 113°; wrist flips with the gripper within a few degrees of straight down (−93° or −82° depending on roll). Not yet measured | Stage 9.8 | Keep working poses away from flips, or approach from a fixed side |
| **Wobble (ringing)** | The frame is springy and keeps swinging after a move stops | About 2.3 Hz, damping ratio about 0.3 (camera, 2026-11-15) | Stage 8 (C.4) | Wait before measuring (1.5 s in stage 9); input shaping in `servo_bridge` (not yet run on the arm) |
| **Link length error** | The four lengths of stage 2 are off | ±1 mm by hand ruler. From photos: 20 mm wrong (foreshortening) | Stage 2 | Ruler touching the arm, never photos; the reach check |
| **Axes not where the model puts them** | The model assumes the three pitch axes are parallel and the roll axis passes through the wrist axis. Bracket holes may say otherwise | Base axis is not under the center of the platform | Stage 5 (`PTXY` circle fit) | The paper frame takes the base axis position |
| **Cable drag** | The camera's USB cable and servo leads pull on the wrist and base | Not measured | Stage 0.3, 8.2 | Slack through every joint's full travel |

## 4. The table

| Source | What it is, and what it looks like | Size on Sir Pinch-a-lot | Measured in | What is done about it |
| --- | --- | --- | --- | --- |
| **Frame error** | The base axis is not where the task file says it is on the paper, or the paper is turned. Every placement is off by the same amount | First frame from a 3-point circle fit: (−5.2, −1.1) cm; a refit moved it about 1 mm | Stage 5 | `--base-xy` in the refit; fix the robot to the table |
| **Paper or robot moved** | Same as above, after the fact | The grid has moved once and had to be laid out again | Stage 5 | Tape, clamps; marks for the base on the table |
| **Reading error** | Your own measurement of where the jaw tips are | ±2.5 mm on 1 cm grid paper | Stage 5 | Six or more points; state the precision |
| **Print scale** | A printed board or template is not true size | 100 mm printed as 96 mm by one viewer | Stage 7.5, 9.3 | Print at 100 %, measure the scale bar, enter it |

## 5. The camera

| Source | What it is, and what it looks like | Size on Sir Pinch-a-lot | Measured in | What is done about it |
| --- | --- | --- | --- | --- |
| **Frame rate and delay** | Each picture is already old when it arrives. A slow camera makes tracking sluggish or unstable | 9 to 10 frames per second (first camera); 29.7 (second) | Stage 7.2, stage 8 (C.5) | Smaller picture, MJPG format, more light; lower tracking speed |
| **Dropouts** | Black pictures, or the camera stops and will not reopen | First camera: black frames, then failed entirely on 2026-11-22 | Stage 7.2 | A watchdog that reopens the camera; a better camera |
| **Color variation** | Shadows, glare, wood grain and the room's light change the block's color in the picture. The blob's centroid shifts toward the part that still matches | Red block not separable from skin and furniture | Stage 7.3, stage 8 (A.6) | A range from several captures; a block color unlike the background |
| **Lens distortion** | Straight lines bend near the picture's edge; positions read from the picture are wrong there | k1 −0.36, k2 +0.11 (strong barrel) | Stage 7.5, stage 9 section 4 | Lens calibration |
| **Focal length uncertainty** | The lens calibration can trade focal length against distortion when the board is seen nearly square-on | Board views fit equally well for 420 to 700 px; a ruler check gave 448 against 473 | Stage 9 (4b) | Views at more tilt; the ruler check |
| **Board not flat** | The printed target bulges, so its markers are not where the software assumes | Limits the lens fit to about 1.3 px | Stage 9.3 | Glue the board to a stiff panel |
| **Camera mount uncertainty** | The lens is not exactly where the mount numbers say, so a position seen by the camera is shifted at the gripper | Ruler ±1 to 2 mm. The fitted mount was 26 mm from the bracket's design value before the elbow slope was corrected, 7 mm after | Stage 8.2, stage 9 section 5 | Mount fit; never touch the camera after it |
| **Rotation read across the line of sight** | Turns of a board that is nearly square to the camera are read poorly | Good to only 10 to 15 % (2026-11-22) | Stage 9 (4c) | Use the camera for differences in position; check slopes by chord |

## 6. Not examined yet

Servo temperature (a warm servo may drift), wear over time, the gripper's effect on a block as it
closes (pushing it aside), and how much a carried block changes sag. They belong here once measured.

## How they add up: Sir Pinch-a-lot, 2026-11-22

| Situation | Error at the grasp point |
| --- | --- |
| After joint-by-joint calibration only (stage 4) | 7 to 12 mm, the same way everywhere |
| After the touch-test refit (stage 5), read on grid paper | 1.7 mm rms, 3.1 mm worst |
| Camera-measured, always arriving the same way | 1.05 mm rms |
| Camera-measured, arrival direction varied | 3.8 mm rms, up to 10 mm between directions |
| The same, allowing for each joint's half dead band | 1.5 mm rms |

The camera-measured distances carry the lens's own uncertainty (up to about 20 % along the line of
sight on that date); the ratios between the rows are not affected.
