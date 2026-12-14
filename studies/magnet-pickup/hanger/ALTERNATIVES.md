# Magnet hanger: can the gripper camera see the held piece? Alternatives weighed

**Version:** 1.0 (2026-12-13). Arm model only (`visibility.py`, `hanger.py`); nothing here was measured on the arm.

The question (Tico, 2026-12-13): the held piece hangs out of the gripper camera's sight, so there is no direct
feedback on whether a piece was picked up or on how far the magnet's leads lean the stack. Would a taller pivot on a
longer arm, a single driven jaw with the wrist rolled 90 deg, or a new servo in place of the gripper do better?

## 1. Why the held piece is hidden

The magnet hangs by gravity, so in the gripper's frame its place depends only on the gripper's pitch. The camera sits
above the jaws and looks forward and down; the hang line runs nearly along its line of sight. The camera therefore
looks down onto the magnet's back, and the magnet and cup (as wide as the piece) cover what hangs under them.

`python visibility.py`: share of the held stack's outline the camera sees past the magnet, cup, strip, bracket and
jaws, and how far the stack's bottom moves in the picture per degree of lean.

| Pitch (deg) | Hanger 0.3.0 as built: single / king | Boom, axle 40 up and 60 ahead: single / king | Boom, 40 up and 90 ahead: single / king |
| --- | --- | --- | --- |
| -90 | 14 % / 20 % | 4 % / 5 % | 4 % / 5 % |
| -70 | 6 % / 7 % | 12 % / 17 % | 14 % / 20 % |
| -50 | 7 % / 8 % | 22 % / 32 % | 25 % / 36 % |
| -40 | 10 % / 14 % | 27 % / 38 % | 31 % / 43 % |
| -30 | 14 % / 16 % | 33 % / 45 % | 36 % / 49 % |
| -20 | 3 % / 3 % | 39 % / 52 % | 42 % / 56 % |
| Lean, px per degree | 3.8 to 4.0 | 3.3 to 3.5 | 2.5 to 2.9 |

## 2. What each boom costs in reach

Same test as the hanger's design search (pick pose, hover 30 mm above, arm clear, gripper clear of a king on the
neighbouring places), mat v2.1.0, near edge 124 mm:

| Design (axle ahead of the jaw tip / above the finger plates / hang, mm) | Squares, single | Squares, king | Slots | Held single seen at -50 / -40 / -30 |
| --- | --- | --- | --- | --- |
| 30 / 0 / 38 (as built) | 32 of 32 | 32 of 32 | 22 of 22 | 7 / 10 / 14 % |
| 30 / 20 / 38 | 29 (not 30, 31, 32) | 30 | 22 | 12 / 16 / 20 % |
| 45 / 20 / 38 | 29 (not 30, 31, 32) | 29 | 22 | 14 / 19 / 24 % |
| 30 / 40 / 60 | 29 (not 30, 31, 32) | 29 | 22 | 17 / 20 / 24 % |
| 45 / 40 / 50 | 23 | 26 | 22 | 20 / 24 / 29 % |
| 60 / 40 / 38 | 19 | 21 | 21 | 22 / 27 / 33 % |
| 90 / 40 / 38 | 14 | 19 | 19 | 25 / 31 / 36 % |

The squares lost are the rows nearest the base: with the magnet farther ahead of the wrist, the arm cannot fold back
far enough (no joint solution). No design in the search both keeps every square and shows a third of the held piece.
3D views: `view/index.html` (as built) and `view_boom/index.html` (60 / 40 / 38), each with a single piece and a king,
on the piece and lifted, at any square.

## 3. The other two ideas

- **One driven jaw, wrist rolled 90 deg.** The fingers are a parallel linkage: a jaw tip moves about 12 mm on a
  30.8 mm arc without turning, so it would raise or lower the pivot, not set an angle. The camera is on the same link
  as the jaws: rolled 90 deg, its 19.6 deg tilt points sideways, so it needs a new mount and a new camera-mount fit.
  The jaws have 7 mm of play, which the rubber band takes out only while both jaws are there.
- **A servo in place of the gripper.** An MG996R's dead band is 10 us (0.88 deg, bench), about 1 mm at a 60 mm arm;
  the arm itself repeats to 9 to 12 mm from different sides and its model is up to 10 mm off in height
  (`studies/arm-precision/docs/gripper-findings.md`). A driven swing could cancel the lean only if the lean were
  seen, which is the boom's problem again; and it is a new assembly, mount fit and calibration.

## 4. Advice for 2026-12-13 (video due today)

Keep hanger 0.3.0 with the cone cup 0.4.0. The magnet's tolerance was chosen for this arm (7 mm in height by the
slot, 5 mm sideways by the cup); pick-up is checked on the mat after each move (`armprec.boardcheck`); the lean is
measured from where pieces land (`MagnetPickPlace.fit_lean`, notebook section M2) and aimed off. Reduce the lean at
its source: run the magnet's leads up the strip and cross to the bracket at the axle, in a slack loop of thin
flexible wire, so their push has almost no lever arm about the axle.

A boom is worth a try after the video if seeing the held piece matters more than the near rows: 30 / 20 / 38 is the
mildest (three near squares lost).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
