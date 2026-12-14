# Magnet pick-up for Sir Pinch-a-lot: hanger and T40 checker

**Version:** 0.4.0
**Updated:** 2026-12-12
**Status:** 0.3.0 printed and bench-tested by Tico (lifts one piece and a stack of two; see section 0). The 0.4.0 cup
and T40 rev B are designed and checked in the solids; not yet printed. 3D files: [`releases/v0.4.0/`](releases/v0.4.0/)
(the cup and T40 rev B, with the second print plate) and [`releases/v0.3.0/`](releases/v0.3.0/).

## 0. What the first print showed, and what 0.4.0 changes

| Found on the bench (0.3.0) | Cause | 0.4.0 |
| --- | --- | --- |
| The magnet was loose in the cup; paper shims were needed | sleeve drawn 20.60 mm for a nominal 20.0 magnet; it printed 20.40 and the magnet measures 19.94 | sleeve drawn from the measured 19.94 mm, 0.20 mm of play as printed, with the measured 0.20 mm the X2D takes off a hole: drawn 20.34 |
| A lifted piece hung at a visible tilt | the 3 mm funnel only caught the screw head: the piece could swing about the head on the pole | the cup reaches 8.4 mm below the magnet's face: a pocket for the head, then an inner 40 deg cone fitting the piece's own cone with 0.35 mm of play as printed. The head is pulled onto the pole and the cone holds the piece square (at most about 2.4 deg) and centered. Its mouth leads in a piece up to about 5 mm off center (0.3.0: 3.5 mm) |
| A stack of two did not sit evenly, and tilted | rev A stands the upper piece on the lower one's domed screw head, 0.3 mm above the shoulder, with 0.5 mm of play round the cone: it rocks on the dome | T40 rev B: the band is the screw's length plus 0.25 mm, so the upper piece stands flat on the lower one's shoulder and its shank end stops 0.25 mm above the lower head. Lifted, the magnet pulls the lower head up across that gap onto the shank end (steel to steel). Socket play 0.30 mm |

The new cup also fits the two rev A pieces already printed: the cone and the head are the same. Rev B is 0.55 mm
taller (head top 22.90 mm, band 13.90 mm, king 36.80 mm); `armprec.piecevision.T40` has the rev B sizes.

## 1. Why the change

The checkers robot picked pieces with the gripper's jaws. After a week of tests the grip was not dependable: a grasp
needs about 3 mm in height, while the arm repeats to 9-12 mm and its height model is off by up to 10 mm, and the
jaws could only be placed well where three or more tags were in view (`studies/arm-precision/docs/gripper-findings.md`).

The magnet takes height out of the problem. An electromagnet hung from the gripper rests on a steel screw head in the
piece's tip while the arm keeps coming down a few mm; nothing pushes the piece and nothing passes between
neighbours. The gripper, camera, camera bracket, joint zeros and roll trim stay as they are; the gripper code stays
in place for later.

## 2. Bought parts, as measured

| Part | What | Measured (Tico, 2026-12-12) |
| --- | --- | --- |
| Electromagnet | Adafruit 3872, P20/15 holding magnet, 5 V, 0.22 A, 2.5 kg on flat steel, 22.7 g | body 20 mm across, 15 mm tall; center pole about 8 mm across, ringed by black potting, inside a steel shell; threaded hole in the back; **the leads leave the side 7.52 mm up from the pole face** |
| Piece screws | **Everbilt 1006 548 011** (Home Depot): #8-32 x 1/2 in truss-head machine screw, zinc-plated steel | head **9.66 mm** across, **2.60 mm** tall (flat underside to the top of the dome), **13.65 mm** overall (head top to shank end), so 11.05 mm under the head; thread **4.08 mm** across. Magnetic (stainless and brass screws are not) |
| Driver | logic-level MOSFET, flyback diode, gate pull-down on PCA9685 channel 6 (`studies/magnet-pickup/driver`) | built by Tico and switching the magnet with `servo_bridge` 0.5 (`MAG 1`, `MAG 0`) |
| Bench test, P20/15 at 5.6 V | 8-32 x 5/8 in socket-head screws | lifted one screw, and through it a second screw taped to a stack of two checkers; slightly warm after 1-2 minutes |

## 3. The magnet hanger

The magnet hangs from the **left jaw tip** (left as the gripper camera sees it), on an axle that runs across the
jaws. The roll trim keeps that direction level, so the magnet hangs straight down at any gripper pitch.

| Part | File | What it does | Print |
| --- | --- | --- | --- |
| Tip bracket | `magnet_tip_bracket` | a 3 mm plate under the head of the jaw tip's screw (a screw of the same size 3 mm longer) and a tab along the jaw's outer face, which reaches 30 mm ahead of the tip to the axle. The tab bears on the jaw's side ahead of and behind the screw, so the bracket cannot turn | tab flat on the bed; 2.7 g |
| Magnet hanger | `magnet_hanger` | a strip with a 14 mm slot that rides on the axle, and a 3 mm foot the magnet screws to, its axis 11 mm from the strip toward the gripper's axis | strip flat on the bed; 1.1 g |
| Magnet cup | `magnet_cup` | a sleeve 5 mm up the magnet's side (below the leads; 0.6 mm loose, held with tape or glue) and a 3 mm, 40 deg funnel under the face. Only the screw head passes its throat (head + 1.6 mm) to the center pole; a head up to about 3.5 mm off center is led onto it, so a piece is lifted straight, by its head | funnel mouth on the bed; 1.8 g |

Hardware: the longer tip screw; an M3 x 12 axle with a nylon-insert nut and a washer between bracket and hanger
(tight enough that the hanger swings and slides without play); M4 x 6 into the magnet (or M3 with a washer); a
rubber band around both fingers, back from the tips, which pulls the jaws closed against the servo and so takes out
their play (about 7 mm) with nothing between the jaws; an extension for the magnet's 270 mm leads with a loose loop
at the axle.

### Geometry and why

| Number | Value | Why |
| --- | --- | --- |
| Axle | 30 mm ahead of the jaw tip, at the bracket plate's underside, beside the jaw's outer face | closer to the tip (6-18 mm tried) the magnet hung below the camera's picture and the far row was out of reach; 30 mm puts magnet and piece in the lower left of the picture at every square, and the longer tool reaches the far row |
| Magnet face below the axle | 38 mm, hanging free | the shortest that fits the 14 mm slot and the foot: at full slot travel the foot stops 0.5 mm under the bracket's axle boss |
| Slot | 14 mm; the arm is sent 7 mm below where the magnet lands | the magnet pulls only within about 1 mm, and the arm's height may be several mm off: the magnet rides up the slot instead of pushing the piece |
| Jaws | 25 mm apart, rubber band | the jaw model is calibrated at 25 mm; the band takes the play out. An earlier spacer bar between the jaws (0.2.0) hid a lifted piece from the camera and was dropped |

Checked on the arm model (`hanger.py`) at every square and storage slot of mat v2.1.0, near edge 124 mm from the
base axis, gripper pitch -90 to -10 deg: every square and every usable slot reachable with the magnet on a single
T40 and on a king; the gripper about 30 mm (29.6 mm or more) above a king on any neighbouring place; piece and
magnet in the camera's picture; 3 or more tags readable at every square (8 or more except square 4); slots R3, R6
and R12 weak (fill them last). With no spacer between the jaws, a lifted piece hangs in view under the magnet
(checked at squares 1, 4, 30 and 31). The hanger, magnet and cup clear the bracket at every swing angle from 0 to
120 deg, hanging free or pushed to the top of the slot (`tests/test_hanger.py`).

## 4. The T40 checker

T40 (T for the truss head, 40 for the cone angle) is the S40 stackable checker (`studies/stackable-pieces`)
reshaped for the Everbilt screw, **head up**: the head sits on the tip, over the magnet's center pole. Head down does
not fit the S40, whose socket narrows to a 4 mm roof where the piece below's cone goes.

| | S40 | T40 | Why |
| --- | --- | --- | --- |
| Diameter, cone angle, shoulder | 25, 40 deg, 2 | same | the cup's 40 deg funnel matches; same footprint on the board |
| Tip flat | 4.00 | 10.26 | head + 0.6, so the head sits flat |
| Cone height | 10.13 | 6.40 | follows from the wider tip flat at 40 deg |
| Band (= stack pitch) | 12.00 | 13.90 (rev A 13.35) | rev B: the screw's 13.65 overall plus 0.25, so a king stands on its shoulders (rev A: 0.3 less, and it rocked on the head) |
| Top | 22.13 (tip) | 22.90 (head top; rev A 22.35) | |
| Socket | cone to a 4 mm roof at 10.63 | cone, then a 10.66 mm recess for the head below, roof at 9.40 | room for the lower head: 0.50 round it, 0.70 over it |
| Hole | none | 3.5 mm down the axis into the socket | a pilot: the #8 screw cuts 10.35 mm of thread; its end stands 0.70 mm out of the roof |
| Stack catch (socket mouth less tip flat, radius) | about 9 | about 5.9 | the cost of the shorter cone; the cup holds the piece to about 0.8 mm on the magnet |
| King height | 34.1 | 36.8 (rev A 36.0) | rev B: on the shoulders; rev A rested on the screws |
| Mass (solid PLA, no screw) | | 7.5 g | plus about 1.7 g of screw |

Fit checks (`t40.py`): thread in plastic 10.35 mm (8 or more); shank end 0.70 below the roof; lower head 0.70 under
the upper roof and 0.50 from the recess wall; lower cone 0.50 from the upper socket all round; band wall 1.50 at the
base. Half-sections and a 3D cutaway: `t40_view/index.html`.

For a quick test an S40 takes the screw too: drill 3.4 mm (or #29) down the axis from the tip. Its head overhangs
the 4 mm tip flat and the shank stops 0.45 mm short of the socket roof, so a stack of S40s rests on the heads with no
steel contact.

### Colors for the full set

In Bambu Studio, both sets on one plate (`plates/colors_print.3mf`: one piece of each, named for its colors):

1. Open the 3MF (as a project: geometry only). Assign the red filament to "T40B red body, white ring" and the white
   filament to "T40B white body, red ring" (the filament box in the object list).
2. Right-click each object > Height range Modifier. Set the range to 11.8 to 14.0 mm and give the range the other
   color (white for the red body, red for the white body).
3. Right-click each object > Set number of instances > 12. Instances share their object's filament and modifier.
4. Arrange (A), choose the lab preset, Slice. In the preview, layers 60 to 70 show the rings, and the top of each
   shoulder is in the ring color.
5. Send: map the two filaments to their AMS slots.

12 white with a red ring and 12 red with a white ring. The ring is the band's top 2 mm and the shoulder's flat top. Rev B's shoulder is at 13.90 mm, between two 0.2 mm
layers, so the modifier runs from 11.8 to 14.0 mm (layers 60 to 70) and always includes the shoulder's top surface
(rev A: 11.40 to 13.40)
(layers 58 to 67 at 0.2 mm), set in Bambu Studio with a Height range Modifier on each piece.

## 5. Printing (Bambu Lab X2D)

`first_print.3mf`: the bracket, hanger, cup and two T40 on one plate, in print orientation, 10 mm apart, centered
on the 256 x 256 bed (170 x 28 x 20 mm). PLA, one filament, left head, process preset `kit 0.20 functional`
(0.2 mm layers, 3 walls, no hole compensation), supports off.

- Layer 47 (z 9.4) of the T40: the socket roof bridges 10.66 mm round the hole, just over the 10 mm guideline. If
  it sags badly, reprint with "Thick bridges" on.
- Holes print 0.1 to 0.5 mm small. After printing: drill the bracket's tip-screw hole 3.4 mm and the hanger's
  magnet hole 4.4 mm (both print sideways); the 3.3 mm axle hole and the 3.5 mm T40 pilot print upright and are
  used as printed.

## 6. Next

1. Print the plate; bench-test the two T40: lift, a gentle shake, 10 releases, a king lifted by the top screw.
2. Fit the hanger and band; set the jaw pulse that leaves the pads 25 mm apart.
3. Print the full set with the color rings.
4. Pick and place with the magnet on the arm (code still to write: tool model, pick, place, game link).

## 7. Versions

| Version | Date | Change |
| --- | --- | --- |
| 0.4.0 | 2026-12-12 | after the first print: cone cup (snug sleeve from the measured magnet, inner cone that holds the piece square); T40 rev B stands on its shoulders in a stack; second print plate |
| 0.3.0 | 2026-12-12 | T40 piece for the measured Everbilt truss head; rubber band instead of the jaw spacer; cup shorter (below the leads) and looser; first print plate |
| 0.2.0 | 2026-12-12 | magnet cup; screws head up |
| 0.1.0 | 2026-12-11 | tip bracket, slotted hanger, jaw spacer; mat v2.1.0 with far-margin tags |

## Files

| File | What |
| --- | --- |
| `releases/v0.4.0/` | `magnet_cup_v0.4.0.stl`, `t40b_v0.4.0.stl`, `second_print_v0.4.0.3mf`, `MANIFEST.md`; the bracket and hanger are unchanged from v0.3.0 |
| `releases/v0.3.0/` | the first print's 3D files: `magnet_tip_bracket_v0.3.0.stl`, `magnet_hanger_v0.3.0.stl`, `magnet_cup_v0.3.0.stl`, `t40_v0.3.0.stl`, `first_print_v0.3.0.3mf`, and `MANIFEST.md` (sizes, volumes, SHA-256) |
| `hanger.py`, `parts.py`, `t40.py`, `plate.py` | the design code: arm model and checks, the hanger parts, the T40, the plate |
| `view/index.html`, `t40_view/index.html` | 3D view of the arm and camera at every square; T40 sections and cutaway |
| `tests/test_hanger.py` | checks of the parts, the T40 and the arm model |

Author: Tico Hannan. BSD-3-Clause.
