# Pick and place with the magnet

Version 0.2.1 (2026-12-12). Code: `studies/arm-precision/armprec/magnet.py` (the arm), `armprec/boardcheck.py` (which
places hold a piece), `armprec/simmagnet.py` (the simulated magnet and T40 pieces), `servo_bridge` 0.6 (the magnet's
heat limit). Tested in the simulator only; not yet run on the arm.

## What it does

`MagnetPickPlace` is the gripper's `PickPlace` with the hung magnet as its tool. It keeps the mat finding, the tags'
correction of the arm model, the motion limits, the log and the `Runner`.

| | gripper | magnet |
| --- | --- | --- |
| point the arm is aimed with | grasp point between the jaw tips | the magnet's axis at the axle's height (`MagnetTool.magnet_5`, from hanger 0.3.0) |
| jaws | open, close, hold | fixed at `MagnetTool.jaw_us` (1540 us, pads 25 mm apart with the rubber band) |
| height for a pick | the jaws round the band | the magnet's face 7 mm below the screw head's top: the magnet lands and rides up its slot |
| take the piece | close the jaws | `MAG 1`, wait 0.4 s |
| put down | open the jaws | `MAG 0`, wait 0.4 s |
| check | the piece in the jaws | the mat, from the board views (below) |

A pick: a fine look at the piece where the magnet can be kept clear (else the square's center: the cup leads in a
piece up to about 5 mm off), hover 30 mm above its head (the tags there correct the arm), wait 2 s for the swing, go
down slowly, magnet on, up. A place: hover high enough that the carried piece clears a king (lower near the base,
where the arm cannot reach that high), the same correction and wait, down, magnet off, up. Every pose chosen leaves
8 mm of room for the tags' correction.

## The magnet in every notebook section (MAGNET)

`MAGNET = True` (0.1 settings of `pick_place` and `precision_stage0`; set `MAGNET = False` in `my_settings.py` when
the hanger is off) puts the hanging magnet in the arm's safety envelope (`safety.Envelope(hang=MAGNET_HANG)`): no
pose or move may bring the cup's rim (46.4 mm below the axle: 38 mm hang plus the 8.4 mm cone cup) below
`SAFETY["floor_mm"]` above the mat, like the arm's own parts. It also raises the camera-mount and joint fit poses of
section R and 4d (`CAL_POSES`: approach 90 mm, grip 40 mm, look 150 mm). At the gripper's heights (55, 9, 110 mm)
those poses put the rim 16 mm below the mat face (median, 27 mm at worst): the cup on the mat that Tico saw in
section R; raised, all 40 are clear. The mat search (section 2) steps its look poses back until the magnet is clear.
The magnet's own landing onto a piece is the one move allowed below that line (it rests and rides up its slot).

## Which pitch

For each pick and place, every pitch that reaches the hover and the landing (with 8 mm of room for the tags'
correction) and keeps the arm clear is scored on the hover picture by the arm model: first whether the target is in
view beside the cup, then the number of tags read (up to 8); `prefer_pitch` (-50) breaks ties. With hanger 0.3.0 the
target is never in view at the hover (it is right under the cup: 0 of 22 in the quick tour), so the tags decide; the
piece itself is seen at the fine look before the pick, where the magnet is kept clear of it.

## The magnet's lean

Even with careful routing, the magnet's leads push it off plumb: near the base and high it hangs mostly plumb, at far
reach the stack leans out, away from the base (Tico, 2026-12-12). `MagnetTool.lean` is a table of
(reach of the axle from the base axis in mm, degrees from plumb, bottom outward); the aim point is moved toward the
base by (length to the bottom of what hangs) x sin(lean): the magnet's face for a pick, the bottom of the held stack
for a place. `mp.fit_lean()` makes the table from measured places (the radial part of each place's offset, median per
reach band: under 190 mm, 190 to 250 mm, over 250 mm). In the simulator, with a lean of 0 deg at 150 mm to 6 deg at
300 mm, the far squares landed 5.8 to 6.4 mm out plumb and within 1.6 mm with the fitted table.

To measure it on the arm (one piece, about 8 minutes):

```python
mp.check_moves = False                   # the fine look after each place measures the offset
for a, b in zip([22, 1, 22, 4, 22, 2, 22, 13, 22, 29, 22, 32], [1, 22, 4, 22, 2, 22, 13, 22, 29, 22, 32, 22]):
    mp.move(a, b)
table = mp.fit_lean(); print(table)      # e.g. ((190.0, 0.1), (310.0, 4.8))
mp.tool.lean = table; mp.check_moves = True
```

Keep the table in `my_settings.py` (`MAGNET_LEAN = ((190.0, 0.1), (310.0, 4.8))`, then
`magnet.MagnetTool(jaw_us=1540, lean=MAGNET_LEAN)`). A king hangs longer, so it lands farther out for the same lean;
the table is in degrees, so it covers both.

## The check after every move

The held pieces hang below the gripper camera's picture, so a move is checked on the mat. `boardcheck.plan_views`
picks board-view poses on the arm model (5 for mat v2.1.0) where the hanging magnet stays at least 10 mm above a king
under it, and that together see every square and usable slot except 30, 31 and 32 (the near corner: too close to the
base to look at with the magnet clear; moves there are not checked). In each view, a place is read on the lowest
8 mm of where a piece would stand: the share that is not the bare mat (`piecevision.mat_mask`) is about 1 for a piece
and small for an empty place; a place mostly behind a nearer piece is "hidden" there.

The gripper's own look pose puts the hanging magnet 7 to 13 mm below the mat's face, about 20 mm from the piece
looked at; the magnet's look pose moves the lens back until the magnet is clear.

After `move(a, b)`: a must be empty and b must hold a piece.

| Found | Means | Then |
| --- | --- | --- |
| a full, b empty | the magnet did not take the piece | tried once more, then the run stops |
| a full (a king), b full | only the top piece of the king came up | stops: "the lower piece of the king stayed" |
| a empty, b empty | dropped on the way or fell off | stops: put it on b by hand |

`mp.set_board(...)` gives the pieces expected on the mat (a `{place: checkers}` dict or the game's board string);
`mp.check_all()` reads every seen place and lists the differences, for example before handing the turn back.

## The magnet's heat limit (servo_bridge 0.6)

The magnet got hot to the touch after a few minutes on (Tico, 2026-12-12). The board keeps a 60 s heat budget that
fills while the magnet is on and empties at the same rate while it is off: at most 60 s on from cold, and no more
than 50 % on in the long run. At 60 s the board switches the magnet off (`ERR,<ms>,MAG_HOT`): the one case where it
drops a carried piece. `MAG 1` is refused while less than 5 s is left (`# MAG_COOLING <s>`). `MAG` prints
`MAG,<0|1>,<s left>`. Before each pick the PC waits, with the magnet off, until 25 s are left (`magnet_need_s`).
`MagnetPickPlace` refuses to run with servo_bridge older than 0.6.

## The game's steps

`mp.play(reply.steps)` runs the steps of `checkers_game.Game.plan_robot_turn()` in order, each checked as above:

- `move`: carry the stack on `square` to `to` (a king is lifted as one: the magnet pulls the lower head onto the
  upper screw).
- `remove`: the captured stack goes to the first free slot of its color's tray.
- `crown`: the top piece in the mover's tray is set on the piece on the square.

Trays (`Trays.slots`): blue in the right column R2, R4, R5 ... and red in the left column L1, L3, L4 ...; R3, R6 and
R12 last; L2 and R1 are crossed out on the mat. Which color goes on which side is a setting (`mp.trays.slots`).
`mp.trays.put("L1", "red")` records a piece put in a tray by hand.

## Motion study

`studies/magnet-pickup/motion/tour.py` carries one T40 from square 22 through every square and every usable slot and
back (54 moves) on the simulated arm, with joint zero errors the model does not know. Result (2026-12-12): all 54
moves done, no retries, no heat cut-outs; placed 1.6 mm off (median), 4.5 mm at worst (slot R3); about 37 minutes of
arm time. `--quick`: the 11 hardest moves (far and near corners, square 31, the end slots and R3), about 8 minutes.
Results: `studies/magnet-pickup/motion/results/`.

## On the arm (pick_place notebook, section M)

Section M of `pick_place.ipynb` holds the steps below as cells: M1 one move, M2 the lean, M3 the quick tour, M4 the
whole tour. With `MAGNET = True` the gripper's sections (3, 5 to 8) refuse to run. Grey pieces: `PIECE_FINDER =
"mat"` in `my_settings.py`, and section 4 is not needed.

## On the arm, by hand

1. Pull: `git -C <your rot3u-robots folder> pull`.
2. Upload `studies/arm-precision/firmware/servo_bridge/servo_bridge.ino` (0.6) with the Arduino IDE; close the
   Serial Monitor. The notebook's connect line should say `HELLO,servo_bridge,0.6,2`.
3. Fit the hanger, the cup and the rubber band; set the jaws to 1540 us and check the pads are 25 mm apart.
4. In `pick_place.ipynb`: settings with the MJPG lens file, 0.2, section R (camera mount), section 2 (find the mat),
   section 4 (sample the T40 color).
5. In a new cell, with one piece on square 22 and nothing else on the mat (and, once measured, `lean=MAGNET_LEAN` in
   `MagnetTool`):

   ```python
   from armprec import magnet, pickplace
   mp = magnet.MagnetPickPlace(S, spec, meter, intr, mount, JAW, COLOR, BOARD_THICKNESS_MM, offsets_deg=OFFSETS,
                               tool=magnet.MagnetTool(jaw_us=1540), say=print)
   mp.set_board({22: 1})
   views, where, unseen = mp.board_views()
   mp.move(22, 18)          # one move first: watch the look, the hover, the swing and the board views
   ```

6. Measure the lean (section "The magnet's lean" above), then the quick tour, with Start, Pause and Stop:

   ```python
   jobs = mp.tour_jobs(18, quick=True)
   run = pickplace.Runner(mp, jobs, name="magnet tour", step=lambda pp, j: pp.run_job(j), unit="moves")
   run.show()
   ```

   When it runs clean, the whole tour: `mp.tour_jobs(18)`.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
