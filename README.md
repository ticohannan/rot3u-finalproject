# rot3u-finalproject: a checkers-playing robot arm

ECE 6311 final project. Sir Pinch-a-lot, a ROT3U 6-servo desktop arm (MG996R servos, Arduino Mega 2560,
PCA9685 servo board, USB camera on the gripper), plays American checkers against a person: it finds the
board with its own camera, reads the position, picks its move, and moves the pieces with a small
electromagnet hung from the gripper.

Team: Tico Hannan (arm, motion, camera, magnet pick-up, printed parts, game logic), Justin (solver),
Omar (board reader), Tyrece (board-to-robot coordinates, voice tests).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause, except the folders listed in
[`LICENSING.md`](LICENSING.md) (SOLIDWORKS files, teammates' code). Where each folder came from:
[`SOURCES.md`](SOURCES.md).

## Status (2026-12-14)

What has run on the arm, and what has run only on the PC simulator or the bench:

| Subsystem | Where it is | Run on the arm? |
| --- | --- | --- |
| Board and pieces: play mat 2.1.0 (8 × 8 board, 72 AprilTags, storage slots), stackable S40 and magnet T40 pieces | `tools/apriltag-checkerboard`, `parts/checkers`, `studies/stackable-pieces`, `studies/magnet-pickup/hanger` | Yes |
| Finding the board from the gripper camera (6 looks, fit 7 mm rms on an empty mat, 11.5-12.9 mm rms with pieces) | `studies/arm-precision` | Yes |
| Gripper pick and place: 5 clean moves between squares 22 and 18, not dependable elsewhere; paused 2026-12-11 | `studies/arm-precision` | Partly |
| Magnet pick and place: first move (square 22 to 18, 2026-12-13) picked, carried and set the piece down standing; aim check at six squares | `studies/arm-precision` (`armprec/magnet.py`), `studies/magnet-pickup` | First moves |
| Camera: ELP board on a 20° bracket, lens and mount calibrated (the HBVCAM was replaced) | `parts/camera-brackets`, `tools/calibrate-camera`, `studies/arm-precision` | Yes |
| Reading the pieces on the board from the gripper camera | `studies/arm-precision` (`piecevision`) | Partly |
| Game logic: WCDF rules, compulsory and multiple captures, kings, draws; 57 tests | `checkers-game`, `team/justin-solver` | Simulator |
| Voice hand-off between turns | `voice` | Bench, not connected to the game |
| A full game against a person | | **Not yet** |

Firmware and tools that have not been run on hardware say so in their own README and in
[`CHANGELOG.md`](CHANGELOG.md).

## Where everything is

| Reported item | Folder |
| --- | --- |
| **Magnet pick-up study**: checker weight, coil and magnet candidates, pull on each screw, lifting a king by its top screw, tether swing, heating | [`studies/magnet-pickup`](studies/magnet-pickup/README.md) |
| **Electromagnet driver**: MOSFET perfboard switched by PCA9685 channel 6, schematic, perfboard layout, parts list, checks before power | [`studies/magnet-pickup/driver`](studies/magnet-pickup/driver/README.md); firmware command `MAG` with a heat limit in [`studies/arm-precision/firmware/servo_bridge`](studies/arm-precision/firmware/servo_bridge) |
| **Magnet hanger, cone cup, tip bracket and the T40 piece** (printed parts, two releases, 3D views) | [`studies/magnet-pickup/hanger`](studies/magnet-pickup/hanger/README.md) |
| **Magnet motion study** (tour of the board on the simulated arm) | [`studies/magnet-pickup/motion`](studies/magnet-pickup/motion) |
| **Arm precision and motion**: camera calibration on the arm, dead band and backlash per joint, mat search, pick and place with the gripper and the magnet, safety envelope, notebooks, recorded runs | [`studies/arm-precision`](studies/arm-precision/README.md) |
| **Gravity and backlash**: torque per joint from a per-link mass model, where backlash flips along a path, sag | [`studies/gravity-backlash`](studies/gravity-backlash/README.md) |
| **Base axis**: where the waist servo's axis sits on the base platform, with a printable template (proposed, not yet checked on the arm) | [`studies/base-axis`](studies/base-axis/README.md) |
| **Stackable pieces**: the S40 design (cone and socket), print checks, 2D/3D settling simulations, design search, browser tool | [`studies/stackable-pieces`](studies/stackable-pieces/README.md) |
| **Camera calibration** from one photo | [`tools/calibrate-camera`](tools/calibrate-camera/README.md) |
| **Color picking** and camera testing | [`vision/camera-color-picker`](vision/camera-color-picker/README.md); overview of all camera code: [`vision/`](vision/README.md) |
| **Table mat**: v1.0, v2.0 (reach study), v2.1 (square numbers, far-row tags) | [`tools/apriltag-checkerboard`](tools/apriltag-checkerboard/README.md) |
| **Camera brackets**: HBVCAM upright and 45°, ELP upright and 20° | [`parts/camera-brackets`](parts/README.md#camera-brackets-camera-brackets) |
| **Arduino and PCA9685 mount** on the robot's front plate (frame, J-clips, fit coupon) | [`parts/controller-mount`](parts/README.md#controller-mount-controller-mount) |
| **Base braces** | [`parts/base-braces`](parts/README.md#base-braces-base-braces) |
| **SOLIDWORKS parts** of the brackets, mount and S40 | [`solidworks/`](solidworks/README.md) |
| **Game logic and game-play tests** | [`checkers-game`](checkers-game/README.md) |
| **Teammates' code**: solver (Justin), board reader (Omar), board-to-robot converter (Tyrece) | [`team/`](team/README.md) |
| **Voice commands** and noise tests | [`voice/`](voice/README.md) |
| **Robot Demo 4**: block tracking with the gripper camera, HBVCAM captures and logs | [`demo4/`](demo4/README.md) |
| **Firmware**: servo tester (joint mapping), IK demo, servo bridge | [`firmware/`](firmware), [`studies/arm-precision/firmware`](studies/arm-precision/firmware) |
| **Bring-up guide**: from a new kit to an arm that follows a block with its camera | [`bringup/`](bringup/README.md) |
| **Design documents, robot conventions (DH), servos, guides** | [`docs/`](docs/README.md) |
| **Robot calibrations** | [`configs/`](configs) (firmware and studies), [`robots/`](robots) (Demo 4) |
| **PC host link and its tests** | [`host/`](host), [`tests/`](tests) |

## Running the tests

Each part has its own tests; GitHub Actions runs all of them on every push
([`.github/workflows/tests.yml`](.github/workflows/tests.yml)).

```
python tests/run_tests.py                     # firmware on a PC simulation, tools
cd checkers-game && python -m pytest tests -q # game logic, solver, sample photo
cd studies/<name> && python tests/run_tests.py
```

## Safety

These programs move a real arm and switch an electromagnet. Keep the servo power switch within
reach, rehearse new sequences with `DRY 1` and `AIR 40`, and do not leave the magnet on: the
firmware switches it off after 60 s.

Prepared with assistance from AI.
