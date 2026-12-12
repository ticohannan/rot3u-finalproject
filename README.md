# rot3u-finalproject

Tools and tests on the way to the ECE 6311 final project, for ROT3U-type 6-servo arms driven by an
Arduino Mega 2560 and a PCA9685 servo board, with a USB camera on the gripper.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause (see `LICENSE`).

**New here? Start with [`docs/GETTING-STARTED.md`](docs/GETTING-STARTED.md):** it goes from an empty laptop
to an arm that tracks a colored block with its camera, step by step.

## What is here

Shared by every demo: `firmware/`, `robots/`, `docs/`. Each demo has its own folder: `demo4/` now; later
versions with more tracking joints (`demo4-3servo`, `demo4-4servo`, `demo4-5servo`, ...) will sit next to it.

| Folder | What | Status |
| --- | --- | --- |
| `demo4/` | Robot Demo 4 (`demo4_tracking.ipynb`, package `rot3u_demo4`): keep a colored block centered in the gripper camera, with the camera as the only sensor. Color picker set-up, object profiles, camera diagnostics, start-pose pictures, image-Jacobian and slop measurements, input shaping against the arm's wobble, PID tracking with the gripper's axis drawn on the picture | ran on Sir Pinch-a-lot 2026-11-15 (demo recorded); v0.3 (any arm, from its `robot_config.h`) tested on the PC simulator |
| `checkers-game/` | Checkers game logic (`checkers_game`: WCDF rules, the game record, reading the human's turn from the camera's colors, arm steps for the robot's turn), suggested changes for the group's solver (`justin/`) and vision code (`omar/`), and 57 game-play tests. Rules with WCDF rule numbers: [`checkers-game/RULES.md`](checkers-game/RULES.md) | 57 tests pass on the PC (Python 3.13); not yet run on WinPython or with the arm |
| `stackable-checkers/` | Stackable 3D-printed checkers the arm can stack into kings when it places the top piece off center: constraints, Python package `stackpieces` (geometry and print checks, 2D/3D settling simulations, stacking-rate curves, design search), notebooks, browser tool, reference report, and the S40 SolidWorks part and print files in `cad/checker_s40/`. **To reproduce the results: [`stackable-checkers/REPRODUCE.md`](stackable-checkers/REPRODUCE.md)** | 33 tests pass on Linux and in a fresh Python 3.12 install; not yet run on WinPython; no printed piece tested yet |
| `magnet-driver/` | Driver board for the P20/15 electromagnet that picks up the checkers: schematic, perfboard layout, DigiKey parts list, multimeter checks before power, first power-up; `drawings.py` checks the layout against the schematic | layout checked on the PC; board built by Tico and switching the magnet from channel 6 with `servo_bridge` 0.5 (2026-12-12) |
| `magnet-hanger/` | Printed parts that hang the electromagnet from Sir Pinch-a-lot's left jaw tip: tip bracket, slotted hanger, centering cup (STL); the T40 checker for a truss-head screw, with sections and a 3D cutaway; 3D view of the arm and camera at every square | checked on the arm model on the PC; not yet printed |
| `firmware/servo_bridge/` | Minimal sketch the notebook drives: smooth, limited moves to pulse targets; input shaping | v0.1 ran on the arm; v0.3 tested on a PC simulation |
| `firmware/servo_tester/` | Joint mapping: measure each joint's pulse-to-angle line and safe range, export a `robot_config.h` block | v3.0, from `ticohannan/rot3u-robots`; mapping commands not yet run on hardware |
| `robots/` | One `robot_config.h` per arm: `sir_pinch_a_lot_revB/` (Tico's arm A), `template/` for a new arm | |
| `tools/apriltag-checkerboard/` | Checkers play mat v2.1.0 (v2.0.0 plus square numbers, row numbers and 12 tags in the far margin): 25 mm board placed for the arm's reach, storage slots for captured pieces, corner tags 0-3 and small tags 200-255 in every square a piece never uses, layout JSON with every tag corner, 3D preview page; v1.0.0 board kept. Letter or A4 pages, folded and taped; directions in its README | v2.1.0 tested on the PC; not yet printed |
| `docs/` | `GETTING-STARTED.md`, `joint-mapping.md` (full mapping reference), `rot3u-conventions.md` (DH model and angle conventions), `servos.md` (MG996R and the DS3235 replacements: voltage, torque, size, what a swap changes) | |

Related repositories: [`ticohannan/rot3u-robots`](https://github.com/ticohannan/rot3u-robots) (firmware,
`ik_demo`, the host link and the design documents these tools come from) and
[`ticohannan/camera-color-picker`](https://github.com/ticohannan/camera-color-picker) (the color picker used in part A
of the notebook).

## Tests (PC only, no hardware)

```
cd demo4
python -m pytest tests -q
```
Some tests build the sketch for the PC and need `g++`; on Windows they are skipped without it.

Prepared with assistance from AI.
