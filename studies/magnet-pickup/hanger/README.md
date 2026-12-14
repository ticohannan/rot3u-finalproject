# Magnet hanger for Sir Pinch-a-lot

**Version:** 0.4.0
**Updated:** 2026-12-12
**Status:** 0.3.0 printed and bench-tested by Tico. 0.4.0 (cone cup, T40 rev B; [DESIGN.md](DESIGN.md) section 0) is
designed and checked in the solids, not yet printed: `plates/second_print.3mf`. Nothing run on the arm yet.

Design description, measured parts and versions: [DESIGN.md](DESIGN.md). 3D files of each version: `releases/`.

The P20/15 electromagnet (Adafruit 3872) hangs from the left jaw tip (left as the gripper camera sees it) of
Sir Pinch-a-lot's gripper, so the arm can pick up checkers with a steel screw in their tip. The gripper,
camera, camera bracket, joint zeros and roll trim all stay as they are.

3D view of the arm with the hanger at any square, and the camera's picture there (in the 30 mm above view the piece hangs under the magnet, as just after a pick): `view/index.html`.

## The parts

| Part | File | Print | Holds |
| --- | --- | --- | --- |
| Tip bracket | `stl/magnet_tip_bracket.stl` | PLA, as saved (tab flat on the bed), 3 walls or solid; about 2.7 g | a plate under the head of the left jaw tip's screw and a tab along the jaw's outer face that reaches 30 mm ahead of the tip to the axle. The tab bears on the jaw's side behind and ahead of the screw, so the bracket cannot turn about the screw |
| Magnet hanger | `stl/magnet_hanger.stl` | PLA, as saved (strip flat on the bed); about 1.1 g | a strip with a 14 mm slot for the axle, and a foot the magnet screws to. The magnet's axis is 11 mm from the strip, toward the gripper's axis |
| Magnet cup | `stl/magnet_cup.stl` (0.4.0) | PLA, as saved (the cone's mouth on the bed, no support); about 3.8 g | a snug sleeve over the magnet (5 mm up its side, below the leads; drawn 20.34 mm for the measured 19.94 mm magnet, so about 0.2 mm loose as printed: no shims) and, under its face, a pocket for the screw head and an inner 40 deg cone, 8.4 mm deep, that fits the T40's cone with 0.35 mm of play. The magnet pulls the head onto its center pole and the piece's own cone holds it square and centered; a piece up to about 5 mm off center is led in. Fits T40 rev A and rev B |
| T40 piece | `stl/t40.stl` | PLA, base on the bed | the checker for the magnet: see below and `t40_view/index.html` |

Hardware:

- the left jaw tip's screw, replaced by one of the same size **3 mm longer** (the plate goes between its head and
  the finger). The plate's hole is 3.4 mm, for M3: **check that the tip screw is M3**;
- the axle: M3 x 12 with a nylon-insert nut and one washer between the bracket's tab and the hanger. Tighten only
  until the hanger still swings and slides in its slot without play;
- the magnet: M4 x 6 through the foot (4.4 mm hole). **Check the thread in the magnet's back**; an M3 x 6 with a
  washer also fits the hole;
- a rubber band around both fingers, back from the tips: it pulls the jaws closed against the servo and so takes out
  their play (about 7 mm). Nothing sits between the jaws, so the camera sees a lifted piece. With the band on, find the
  pulse at which the pads stand 25 mm apart (the geometry assumes 25 mm);
- the magnet's leads are 270 mm: extend them to the driver (a servo extension cable works) and leave a loose loop
  at the axle, so the leads do not pull the magnet off plumb.

## Assembly

1. Print the three parts.
2. Take the screw out of the left jaw tip. Put the bracket's plate under the tip, the tab against the jaw's outer
   face, and fit the longer screw through the plate and the finger.
3. Put the M3 x 12 through the tab's axle hole from the jaw's side, a washer on it, then the hanger's slot, then the
   nylon-insert nut.
4. Screw the magnet to the foot, leads up, and slide the cup over the magnet, funnel down.
5. Put the rubber band round both fingers and set the jaw pulse that leaves the pads 25 mm apart.
6. Check that the hanger swings freely when the gripper pitch changes and slides up the slot when the magnet is
   pushed up.

## Printing (Bambu Lab X2D)

`plates/second_print.3mf` (`python plate.py second`): the 0.4.0 cup and two T40 rev B, to print next; the bracket and hanger from the first print stay. `plates/first_print.3mf` (made by `python plate.py`): tip bracket, hanger, cup and two T40 pieces on one plate, already
in print orientation, 10 mm apart, centered on the bed (170 x 28 x 20 mm). One filament, PLA, left head.

1. Bambu Studio: File > Import > Import 3MF/STL, `first_print.3mf` (geometry only if asked). Five objects.
2. Printer X2D, process preset `kit 0.20 functional` (in `sw-parts` `fab/bambu/presets/`: 0.2 mm layers, 3 walls, no
   hole compensation), supports off, PLA.
3. Slice and look at layer 47 (z 9.4) of the T40 pieces: the socket's roof is a 10.66 mm bridge around the screw hole.
   If it sags badly, print the T40 pair again with "Thick bridges" on.
4. After printing:
   - the bracket's tip-screw hole prints sideways: run a 3.4 mm drill through it;
   - the axle hole (3.3 mm, printed upright) should take the M3 snugly; drill 3.3 if it does not;
   - the hanger's magnet hole prints sideways: drill 4.4 mm for M4 (or use M3 with a washer);
   - the T40 hole (3.5 mm, printed upright) is a pilot: drive the #8 screw in so it cuts its thread.

The full set, if the two T40 pieces work: 12 white with a red ring and 12 red with a white ring, the ring the 2 mm
under the shoulder and the shoulder's top (rev B: modifier z 11.8 to 14.0, layers 60 to 70 at 0.2 mm, so the shoulder's
top surface is always in it; rev A 11.40 to 13.40), set in Bambu Studio with a Height range Modifier on each
piece, as for `checker_s40_band` in `sw-parts`.

## The pieces: T40

\#8-32 x 1/2 in zinc-plated truss-head screws (Everbilt 1006 548 011), measured: head 9.66 mm across and 2.60 mm tall, 13.65 mm overall,
thread 4.08 mm. **Head up**: the head sits over the magnet's 8 mm center pole. Head down does not fit the S40: its
socket narrows to a 4 mm roof, where the piece below's cone goes.

Today's S40 takes the screw for a bench test: drill 3.4 mm (or #29) down the axis from the tip and let the screw cut
its thread. The head overhangs the 4 mm tip flat, and the shank stops 0.45 mm short of the socket roof, so a stack
rests on the head with no steel contact.

T40 (`t40.py`; T for the truss head, 40 for the cone) is the S40 reshaped for the screw, for the full set:

| | S40 | T40 |
| --- | --- | --- |
| Diameter, cone angle, shoulder | 25, 40 deg, 2 | same |
| Band = stack pitch | 12.00 | 13.90 (rev B: the screw's 13.65 plus 0.25, a king stands on its shoulders; rev A 13.35) |
| Tip flat | 4.00 | 10.26 (head + 0.6) |
| Cone height | 10.13 | 6.40 |
| Top (T40: head top) | 22.13 | 22.90 (rev A 22.35) |
| Socket | cone to a 4 mm roof at 10.63 | cone, then a 10.66 mm recess for the head below, roof at 9.40 |
| Stack catch (socket mouth less tip flat, radius) | 9.0 | 5.9 |
| King height | 34.1 | 36.0 |

A 3.5 mm hole runs down the axis into the socket; the screw cuts 10.35 mm of thread and its end stands 0.70 mm out of
the roof. In a king that end lands on the lower head, so the upper piece rests on the screws 0.3 mm above its
shoulder: steel to steel, with 0.50 mm all round the lower cone and head and 0.70 mm over the head. The cost is the
shorter cone: a stack catches a piece set up to about 5.9 mm off center, where the S40 caught about 9; the magnet
cup centers the piece on the magnet to about 0.8 mm.

## The geometry and why

All in DH frame 5 of the arm model (x5 toward the camera, y5 across the jaws, picture right; z5 toward the tips).

| Number | Value | Why |
| --- | --- | --- |
| Axle | 30 mm ahead of the jaw tip, at the bracket plate's bottom face, beside the jaw's outer face | With the axle under the gripper (the first tries, 6-18 mm ahead) the magnet hung below the camera's picture and the far row was out of reach. 30 mm ahead puts the magnet and the piece in the lower left of the picture at every square, and the longer tool reaches the far row |
| Axle direction | across the jaws (y5) | the roll trim keeps y5 level, so the magnet hangs straight down at any gripper pitch. A screw square to the finger plates would swing sideways instead |
| Magnet face below the axle | 38 mm (hanging free) | the shortest the 14 mm slot and the 3 mm foot allow: at full slot travel the foot stops 0.5 mm under the bracket's axle boss. Every gripper point stays about 30 mm (29.6 or more) above a king on any neighbouring place |
| Slot | 14 mm; the arm is sent 7 mm below where the magnet lands | the magnet pulls only within about 1 mm, and the arm's height may be several mm off. The magnet rides up the slot instead of pushing the piece |
| Jaws | 25 mm apart, a rubber band pulling them closed | takes the play out without anything between the jaws; the jaw model is calibrated at 25 mm |

Checked on the arm model (`hanger.py`, mat as laid: near edge 124 mm, face 9.35 mm above the table) for each of the
32 squares and 24 storage slots, at gripper pitches from -90 to -10 deg in 5 deg steps, keeping the pitch with the
most tags in view:

- every pose within the joint ranges (2 deg margin) and clear of the arm's own parts (`armprec.safety`), with the
  magnet on the piece and hanging free 30 mm higher;
- the gripper, camera, fingers and bracket at least 4 mm above a king (T40: 36.0 mm) on every neighbouring place
  (it is 29.6 mm or more everywhere);
- the hanger at 10 to 100 deg from straight under the gripper (it is 25 to 50 deg); the hanger and magnet clear the
  bracket at every angle from 0 to 120 deg, hanging free or pushed to the top of the slot;
- the piece and the magnet inside the picture;
- tags readable: shortest side 18 px or more, inside the picture, not behind the magnet, the hanger, the
  bracket or the cup.

Result: all 32 squares and all 22 usable slots, also with the magnet on a king and when setting a piece on a king.

| Mat | Squares | Usable slots | Fewest tags at a square | Mean | Fewest tags at a slot |
| --- | --- | --- | --- | --- | --- |
| v2.0.0 | 32 | 22 | 1 (squares 1 and 2) | 16 | 0 (L1, R3) |
| v2.1.0 (12 tags added in the far margin) | 32 | 22 | 3 (square 4: 5 with the magnet on the piece, 3 at 30 mm above); every other square 8 or more | 22 | 0 (R3), then 2 (R6), 3 (R12, R4, R2) |

The tag counts are the lower of the two poses (on the piece, 30 mm above).

So print the mat v2.1.0 (`tools/apriltag-checkerboard/v2.1.0`) and fill the right-hand storage slots R3, R6, R12,
R4 and R2 last. Square 4 (far right corner) has the fewest tags, just the 3 the correction needs: check it early on
the arm. The hanger is on the left jaw, so the right side of the mat is the weaker side.

Left out of the model: the lens distortion in the 3D view's camera picture (the tag counts use it), the swing
(5-11 mm and several seconds by the study's estimate: wait before setting down, and set down before switching off),
the pull of the leads, the arm's own errors (repeat 9-12 mm, height up to 10 mm: the reason for the tag
correction and the slot).

## Files

| File | What it is |
| --- | --- |
| `hanger.py` | the design numbers (`Design`), the arm and mat model (`Rig`), the check per square (`Rig.evaluate`) and the search over designs (`search`) |
| `parts.py` | the printed hanger parts as solids; `python parts.py` writes the STL files |
| `plate.py`, `plates/first_print.3mf`, `plates/first_print.json` | the first print plate and its checks (inside the bed, 10 mm gaps, every object watertight) |
| `t40.py`, `t40_view.py`, `t40_view_template.html`, `t40_view/index.html` | the T40 piece: sizes, fit checks, STL; half-sections of today's S40 with a screw, the T40 with the magnet's cup, and a T40 king, with a 3D cutaway |
| `view.py`, `view_template.html`, `view/index.html` | the 3D view: the arm (its collision boxes), the hanger hanging straight down and the gripper camera's picture at any square or slot, with the magnet on the piece or 30 mm above it. Three.js loads from cdnjs and jsDelivr |
| `tests/test_hanger.py` | checks of the parts and the chosen design |

Run (WinPython 3.12, from this folder):

```
pip install manifold3d trimesh
python parts.py
python view.py
python tests/test_hanger.py
```

`manifold3d` and `trimesh` install from wheels; no build tools.

## License

Author: Tico Hannan. BSD-3-Clause, see `../LICENSE`.
