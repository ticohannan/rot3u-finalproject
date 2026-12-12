# Magnet hanger

**Version:** 0.2.0
**Updated:** 2026-12-12
**Status:** checked on Sir Pinch-a-lot's arm model on the PC. Parts not yet printed; nothing run on the arm yet.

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
| Magnet cup | `magnet_cup.stl` | funnel mouth on the bed, no support; about 3.1 g | a sleeve over the magnet with a 40 deg funnel under its face. Only the screw head reaches the magnet's center pole, and a head up to about 3.5 mm off center is led onto it, so a piece is lifted straight. Sized for a #8 round head up to 9.1 mm across |
| Jaw spacer | `jaw_spacer.stl` | as saved | a 25 x 10 x 5.7 mm bar the jaws clamp at 1560 us, as they hold a piece: it takes out the jaws' play so the bracket stays put |

## Hardware

- the left jaw tip's screw, replaced by one of the same size 3 mm longer (M3: the plate's hole is 3.4 mm);
- axle: M3 x 12, a nylon-insert nut and one washer between the bracket and the hanger;
- magnet: M4 x 6 through the foot (an M3 x 6 with a washer also fits);
- an extension for the magnet's 270 mm leads, with a loose loop at the axle.

## Assembly

1. Take the screw out of the left jaw tip. Put the bracket's plate under the tip with the tab against the jaw's
   outer face, and fit the longer screw.
2. Axle through the tab, a washer, the hanger's slot, then the nut: tight enough that the hanger swings and slides
   without play.
3. Screw the magnet to the foot, leads up; slide the cup over it, funnel down (a drop of glue or a wrap of tape).
4. Clamp the spacer bar in the jaws at 1560 us.
5. Check by hand that the hanger swings freely and slides up its slot.

## Pieces

\#8-32 x 1/2 in zinc-plated round-head screws (stainless and brass do not work), **head up**: drill 3.4 mm (or #29)
down the S40 piece's axis from the tip, through into the socket, and drive the screw in so it cuts its own thread.
The head sits on the tip, over the magnet's center pole; the end of the shank comes about 1.2 mm through the socket
roof, where in a stack it meets the lower piece's head, steel to steel, as lifting a king needs.

## What the model says

Mat v2.1.0 (`tools/apriltag-checkerboard/v2.1.0`), its near edge 124 mm from the arm's base axis:

- every square and every usable storage slot can be reached with the magnet on a piece, also on a king;
- the gripper stays 30 mm or more above a king on any neighbouring square;
- the gripper camera reads 3 or more tags at every square (8 or more except square 4); storage slots R3, R6 and R12
  are weak, so fill them last.
