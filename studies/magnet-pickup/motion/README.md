# Magnet pick-up: motion study

`tour.py` carries one T40 from square 22 through every square and every usable storage slot and back (54 moves), on
the simulated Sir Pinch-a-lot (Rev B) with the hung magnet (`armprec.magnet`, `armprec.simmagnet`), joint zero errors
the arm model does not know (0.8, -1.0, 0.6, 1.2, 0 deg), the board check after every move and the magnet's heat
limit of `servo_bridge` 0.6. `--quick` runs the 11 hardest moves.

    python tour.py            results/tour.json
    python tour.py --quick    results/tour_quick.json

| Run (2026-12-12) | Moves | Done | Retried | Placed, median / worst | Heat cut-outs | Arm time |
| --- | --- | --- | --- | --- | --- | --- |
| whole tour | 54 | 54 | 0 | 1.6 / 4.5 mm (slot R3) | 0 | 37 min |
| quick | 11 | 11 | 0 | 1.7 / 4.7 mm (slot R3) | 0 | 7.5 min |

Squares 30, 31 and 32 are reached but not checked: no board view sees them with the magnet clear. The simulated
magnet hangs plumb here; on the arm its leads lean it (see `docs/pick-and-place.md`, "The magnet's lean"). Simulator
only: the same jobs run on the arm with `MagnetPickPlace.tour_jobs()` (pick_place notebook).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
