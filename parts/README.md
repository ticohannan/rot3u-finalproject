# Printed parts

Open copies of the 3D-printed parts for Sir Pinch-a-lot (ROT3U arm A, Rev B) and the checkers game.
Every STEP, STL and 3MF here was made from the part's spec with build123d, without SolidWorks, and is
BSD-3-Clause (Tico Hannan). The SolidWorks parts, their exports and the build reports for the same
designs are in [`../solidworks/parts/`](../solidworks/README.md) (CC BY-NC 4.0).

The magnet hanger, its tip bracket, the centering cup and the T40 checker are made by Python code in
[`../studies/magnet-pickup/hanger/`](../studies/magnet-pickup/hanger/README.md), and the play mat by
[`../tools/apriltag-checkerboard/`](../tools/apriltag-checkerboard/README.md). They are not repeated here.

## Files in each part folder

| File | What it is |
| --- | --- |
| `<part>.step` | Solid, mm, in the spec's axes |
| `<part>.stl` | Mesh, mm, in the spec's axes |
| `<part>.3mf` | Mesh, mm, already in print orientation (lowest face on the bed) |
| `<part>_origin.json` | How the files were made: spec hash, solid and mesh volumes, checks |
| `<part>_spec.json` | The parameters and features the part is built from (all sizes in mm) |
| `draft_preview.png`, `draft_metrics.json` | Offline preview and per-step volumes of the spec |
| `full_model.py` | Only for the two tilted brackets: the build123d model of the features the spec cannot express (tilted bosses, camera holes, nut pockets) |

Each open copy was checked against the SolidWorks build of the same part: solid volume and the bed
contact area of the print file agree for every part.

## Camera brackets (`camera-brackets/`)

All four clamp under the two cable-end ear screws of the MG996R gripper servo (screws about 3 mm
longer than stock), print without supports, and hold the camera board with four M2 × 8 screws into
M2 nuts pressed into hex pockets in the plate's back face. They differ in camera and plate tilt.

| Part | Camera | Plate | History |
| --- | --- | --- | --- |
| [`gripper_camera_bracket`](camera-brackets/gripper_camera_bracket) (rev 2.1) | HBVCAM 3M1917 V22 bare board, 30.15 × 25.03 | upright: lens along the gripper axis | Second fit print. The bracket on the arm for Robot Demo 4 (camera tracking) |
| [`gripper_camera_bracket_45`](camera-brackets/gripper_camera_bracket_45) | HBVCAM | tilted 45°: lens forward and down toward the jaw tips | Designed so the camera sees the piece under the jaws; superseded when the HBVCAM was replaced |
| [`elp_camera_bracket`](camera-brackets/elp_camera_bracket) (rev 1.4) | ELP-USBFHD01M-L21, 38 × 38 board, M12 lens | upright | Replaced the HBVCAM bracket. Used for the arm-precision runs from 2026-11-22 |
| [`elp_camera_bracket_20`](camera-brackets/elp_camera_bracket_20) | ELP-USBFHD01M-L21 | leaning forward 20° (`TILT`; 15° and 25° versions in `../solidworks/parts/elp_camera_bracket_20/`) | Current bracket. At 0° the square being picked leaves the bottom of the picture during the approach on about half the board; at 20° it stays in view on all 32 squares (play mat v2 reach study, `tools/apriltag-checkerboard/v2.0.0`) |

**Why the HBVCAM was replaced:** it gave 9-10 frames/s at 640 × 480 (6 on 2026-11-22), sometimes
returned black frames until it was reopened, and on 2026-11-22 it stalled after 17 views and would not
open again. The ELP board gave 29.7 frames/s at 640 × 480 with no reopens in about 25 minutes. Details:
[`../studies/arm-precision/docs/observations.md`](../studies/arm-precision/docs/observations.md).

## Controller mount (`controller-mount/`)

Holds the Elegoo Mega 2560 and the PCA9685 servo board on the arm's front plate, with no holes drilled
in the robot.

| Part | What it does |
| --- | --- |
| [`pinch_bracket_frame`](controller-mount/pinch_bracket_frame) (rev 2.1) | Flat frame: the PCA9685 presses onto Ø2.50 pins; the Mega is held by four M2 × 8 screws into M2 nuts in back-face pockets, hole positions measured on the Elegoo board |
| [`pinch_bracket_clip`](controller-mount/pinch_bracket_clip) (print 2) | J-clip bolted to the back of the frame (M3 × 16 into a pocketed nut) that hooks over the robot plate's 2 mm top edge; a flexible tongue pulls the lip snug. Prints on its side |
| [`pinch_bracket_fit_coupon`](controller-mount/pinch_bracket_fit_coupon) | A few-minute print with five pin diameters (Ø2.50-2.90), a Mega standoff and an M3 hole, printed first to pick the press fit |

Rev 1 of the frame was printed: only the Ø2.50 coupon pin held the PCA9685 without a hard press, the
two lower Mega holes were in the wrong place (they followed the official Arduino drawing, not the
Elegoo board) and the M3 self-tapping pilots printed too small. Rev 2.1 fixes all three.

## Checkers (`checkers/`)

| Part | What it is |
| --- | --- |
| [`checker_s40`](checkers/checker_s40) | Stackable checker: Ø25 × 22.13, a 12 mm grip band, a 40° cone on a 2 mm shoulder and a matching socket underneath (0.5 mm radial clearance). A piece released off center slides down the cone of the piece below, so the arm can crown a king despite its placement error. Designed by the study in [`../studies/stackable-pieces`](../studies/stackable-pieces/README.md) |
| [`checker_s40_band`](checkers/checker_s40_band) | The same piece printed with a white or red color band near the shoulder (a filament change by height in the slicer, no new geometry), so the camera can read each piece's height and edge in the arm-precision photographs. Three print plates and the script that makes them |

The T40 piece that the magnet picks up (S40 with a #8-32 screw in its tip) is in
[`../studies/magnet-pickup/hanger/`](../studies/magnet-pickup/hanger/README.md).

## Base braces (`base-braces/`)

[`rot3u_base_brace_near`](base-braces/rot3u_base_brace_near) and
[`rot3u_base_brace_far`](base-braces/rot3u_base_brace_far): a pair of triangular braces that stiffen the
springy tower channel of the arm's base and screw to the table. First print 2026-11-19 needed a 1.5 mm
shim under the foot (the real tower stands about one sheet higher than the CAD stack), which rev 1
builds in (`LIFT`). Spec and preview only: there is no SolidWorks build and no 3MF yet.
