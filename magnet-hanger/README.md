# Magnet hanger

**Version:** 0.3.0
**Updated:** 2026-12-12
**Status:** checked on Sir Pinch-a-lot's arm model on the PC. Parts not yet printed; nothing run on the arm yet.

Design description, measured parts and versions: [DESIGN.md](DESIGN.md). 3D files of each version: `releases/`.

Printed parts that hang the P20/15 electromagnet (Adafruit 3872) from the left jaw tip of Sir Pinch-a-lot's
gripper (left as the gripper camera sees it), so the arm picks up checkers by a steel screw in their tip instead of
gripping them. The gripper, camera and camera bracket stay as they are. The magnet is switched by the
[driver board](../magnet-driver/README.md) on PCA9685 channel 6, switched by `MAG 1` / `MAG 0` in `servo_bridge` 0.5 (kept in `ticohannan/rot3u-robots` under
`studies/arm-precision/firmware/servo_bridge`; the copy in `firmware/` here is older and has no `MAG`).

The parts fit Sir Pinch-a-lot's gripper. On another ROT3U arm, check the jaw tip's screw, the tip's width and the
jaws' opening first. The design code, which works the parts out from the arm model, is in
[`ticohannan/rot3u-robots`](https://github.com/ticohannan/rot3u-robots) under `studies/magnet-pickup/hanger`.

[3D view](view/index.html): the arm with the hanger over the play mat at any square or storage slot, with the
magnet on the piece or 30 mm above it, and the gripper camera's picture there (open the file in a browser).

## Parts (`stl/`)

| Part | File | Print (PLA, as saved) | What it does |
| --- | --- | --- | --- |
| Tip bracket | `magnet_tip_bracket.stl` | tab flat on the bed, 3 walls or solid; about 2.7 g | a plate under the head of the left jaw tip's screw and a tab along the jaw's outer face that reaches 30 mm ahead of the tip to an axle across the jaws, so the magnet hangs straight down at any gripper pitch |
| Magnet hanger | `magnet_hanger.stl` | strip flat on the bed; about 1.1 g | a strip with a 14 mm slot on the axle and a foot the magnet screws to. The slot lets the magnet ride up when it lands, so the arm can be sent a little low without pushing the piece |
| Magnet cup | `magnet_cup.stl` | funnel mouth on the bed, no support; about 1.6 g | a short sleeve over the magnet (5 mm up its side, below the leads; 0.6 mm loose, held with tape or a drop of glue) with a 3 mm funnel under its face. Only the screw head passes the throat (head + 1.6 mm, loose for a rough print) to the magnet's 8 mm center pole, and a head up to about 3.5 mm off center is led onto it, so a piece is lifted straight. Sized for the 9.66 mm truss head |
| T40 piece | `t40.stl` | base on the bed | the checker for the magnet, below |

## Hardware

- the left jaw tip's screw, replaced by one of the same size 3 mm longer (M3: the plate's hole is 3.4 mm);
- axle: M3 x 12, a nylon-insert nut and one washer between the bracket and the hanger;
- magnet: M4 x 6 through the foot (an M3 x 6 with a washer also fits);
- a rubber band around both fingers, back from the tips: it pulls the jaws closed against the servo and takes out
  their play, with nothing between the jaws to hide a lifted piece from the camera;
- an extension for the magnet's 270 mm leads, with a loose loop at the axle.

## Assembly

1. Take the screw out of the left jaw tip. Put the bracket's plate under the tip with the tab against the jaw's
   outer face, and fit the longer screw.
2. Axle through the tab, a washer, the hanger's slot, then the nut: tight enough that the hanger swings and slides
   without play.
3. Screw the magnet to the foot, leads up; slide the cup over it, funnel down (a drop of glue or a wrap of tape).
4. Put the rubber band round both fingers and set the jaw pulse that leaves the pads 25 mm apart.
5. Check by hand that the hanger swings freely and slides up its slot.

## First print

`plates/first_print.3mf`: tip bracket, hanger, cup and two T40 pieces on one plate in print orientation (PLA, one
filament, 0.2 mm layers, 3 walls, no supports). Afterwards drill the bracket's tip-screw hole 3.4 mm and the hanger's
magnet hole 4.4 mm (both print sideways); the T40 hole is a pilot for the #8 screw.

## Pieces: T40

\#8-32 x 1/2 in zinc-plated truss-head screws, Everbilt 1006 548 011 (head 9.66 mm across, 2.60 mm tall, 13.65 mm overall; stainless and
brass do not work), **head up**, so the head sits over the magnet's center pole.

[T40](t40_view/index.html) (T for the truss head, 40 for the cone) is the S40 from `stackable-checkers/` reshaped for
the screw: same 25 mm diameter, 40 deg cone and 2 mm shoulder; tip flat 10.26 mm for the head; band 13.35 mm (the
screw's length less 0.3); cone 6.40 mm tall (S40: 10.13); a 3.5 mm hole down the axis, in which the screw cuts 10.35 mm
of thread; a recess at the top of the socket for the head of the piece below. In a king the upper shank end lands on
the lower head, steel to steel, and the upper piece rests on the screws 0.3 mm above its shoulder. A stack catches a
piece set up to about 5.9 mm off center (S40: about 9). Head top 22.35 mm, king 36.0 mm.

For a quick test, an S40 takes the screw too: drill 3.4 mm (or #29) down the axis from the tip.

## What the model says

Mat v2.1.0 (`tools/apriltag-checkerboard/v2.1.0`), its near edge 124 mm from the arm's base axis:

- every square and every usable storage slot can be reached with the magnet on a piece, also on a king;
- the gripper stays about 30 mm above a king on any neighbouring square;
- the gripper camera reads 3 or more tags at every square (8 or more except square 4); storage slots R3, R6 and R12
  are weak, so fill them last.
