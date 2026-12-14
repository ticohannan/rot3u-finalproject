# Glossary

**Guide version:** 0.1.0 · **Updated:** 2026-11-22 · [Master flow chart](README.md)

Terms the stage pages use, in plain words. Grouped by subject; alphabetical inside each group.

## Electronics and software

| Term | Meaning |
| --- | --- |
| Arduino Mega 2560 | The small computer board that runs the robot's program and talks to the laptop over USB |
| Baud | The speed of the serial link. Both ends must use the same: 115200 here |
| Channel | One of the 16 outputs of the servo board, numbered 0 to 15. Each servo is plugged into one |
| Clone, pull, commit (git) | Git keeps every version of a set of files. *Clone* downloads a repository; *pull* fetches its latest version; *commit* saves your changes as a new version. A commit's *hash* (like `32ee5df`) names one exact version |
| COM port | Windows' name for the USB serial connection to the Arduino, for example `COM3`. Only one program can use it at a time |
| Jupyter notebook, cell, kernel | A notebook is a page of text and code boxes (*cells*) you run one at a time in a browser. The *kernel* is the Python process behind it; restarting it forgets everything that was loaded |
| PCA9685 | The servo board: a chip that makes the timed pulses for up to 16 servos, told what to do by the Arduino |
| Pulse, microsecond (µs) | A hobby servo is told where to go by the length of a short electrical pulse, repeated 50 times a second. The length is given in microseconds (millionths of a second): about 500 µs at one end of travel, 2500 µs at the other |
| Repository | A project's folder of files with its history, on GitHub or on your laptop |
| Serial Monitor | The Arduino IDE's window for typing commands to the board and reading its replies |
| Sketch, upload | A *sketch* is an Arduino program (a `.ino` file). *Uploading* sends it to the board, where it replaces the previous one |

## The arm

| Term | Meaning |
| --- | --- |
| Axis | The line a rotary joint turns about |
| Base frame | The coordinate system fixed to the robot: origin on the base axis, x forward, y to the left, z up |
| Degrees of freedom (DOF) | The number of independent motions. A ROT3U has 5 for placing the gripper, plus the gripper itself |
| DH table (Denavit-Hartenberg parameters) | A standard list of four numbers per joint that says how each joint's axis sits relative to the previous one |
| Forward kinematics | Working out where the gripper is from the joint angles |
| Frame | A coordinate system: an origin and three directions at right angles |
| Grasp point | The point between the closed jaws where they hold a block |
| Horn | The arm or disc that pushes onto a servo's output shaft and carries the next bracket |
| Inverse kinematics (IK) | Working out the joint angles that put the gripper at a wanted point. There are often several answers ("solutions") |
| Joint, link | A *joint* is where one part moves against the next; a *link* is the rigid part between two joints |
| Servo | A motor with gears and its own position control in one box. Told a pulse length, it turns its shaft to the matching angle and holds it |
| Spline | The ring of teeth on a servo's shaft that the horn pushes onto. An MG996R has 25, so one tooth is 14.4° |
| Theta (θ) | A joint angle. θ1 is the base, θ2 the shoulder, and so on |

## Calibration and motion

| Term | Meaning |
| --- | --- |
| Calibration | Measuring the rule that connects what you command to what really happens |
| Closed loop | The machine measures the result (here with a camera) and corrects itself |
| Open loop | The machine is sent a command and nothing checks the result |
| Slew rate | How fast a pulse is allowed to change. Limiting it makes moves slow and gentle |
| Soft limit | A limit kept by the program (not a physical stop): commands beyond it are cut off |
| US0 | In the line *pulse = US0 + USPD × angle*: the pulse at angle 0 |
| USPD | In the same line: microseconds per degree, the slope |

## Errors

| Term | Meaning |
| --- | --- |
| Accuracy | How close the result is to what was asked for |
| Backlash | Slack between gear teeth: reversing direction takes up the slack before anything moves |
| Bias | An error that is the same every time. It can be measured once and removed |
| Dead band | A range of commands (or errors) that produces no motion |
| Hysteresis | The result depends on the direction it was approached from |
| Play | Backlash and dead band together, as seen at the joint: the range it can rest in |
| Repeatability | How closely the result repeats when the same command is given again. An arm can be repeatable without being accurate |
| Residual | What is left over at each point after a fit |
| rms (root mean square) | A kind of average size of a set of errors that counts large ones more. "1 mm rms" means errors are typically about 1 mm |
| Sag | Bending or giving way under weight |
| Scatter | Error that differs from one try to the next |
| Stiction | Sticking friction: a part at rest needs a bigger push to start than to keep moving |

## Camera and vision

| Term | Meaning |
| --- | --- |
| AprilTag | A printed square pattern that software can find in a picture and identify by number, with the exact positions of its corners |
| Blob | A group of touching pixels that passed the color test |
| Centroid | The average position of a blob's pixels: its center |
| Distortion | The bending of straight lines by a lens, strongest near the picture's edges |
| Focal length in pixels | How strongly the lens magnifies: an object of width W at distance Z appears f × W / Z pixels wide |
| Frames per second | How many pictures the camera delivers each second |
| HSV | A way of writing a color as hue (which color), saturation (how strong) and value (how bright) |
| Image Jacobian | A small table saying how many pixels, and which way, the picture shifts when each joint moves a little |
| Intrinsics | The numbers that describe a camera and lens by themselves: focal length, picture center, distortion |
| Mask | A black-and-white picture, white where a test (here: color in range) passed |
| Mount (extrinsics) | Where the camera is and which way it points, relative to the gripper |
| PID controller | A rule for correcting an error: in proportion to it (P), to how long it has lasted (I), and to how fast it is changing (D) |
| Pixel (px) | One dot of a picture |
