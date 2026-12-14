# Teammates' code

Copies of the code Justin, Omar and Tyrece wrote for the checkers robot, added with their permission.
Each author keeps the copyright of their own code. The originals stay in their own repositories; the
copies here are the versions the game logic in [`../checkers-game`](../checkers-game/README.md) was
written and tested against.

| Folder | Author | Source | What it does |
| --- | --- | --- | --- |
| [`justin-solver/`](justin-solver) | Justin ([JutLat](https://github.com/JutLat)) | [Checkers-Robot-Solver-One-Step-with-FEN-notation-](https://github.com/JutLat/Checkers-Robot-Solver-One-Step-with-FEN-notation-), commit 76bfc92 (2026-11-11) | One-step solver: reads a position in FEN (`W:W21-32:B1-12`, squares 1-32, `K` for kings), builds the board with py-draughts and picks the robot's move |
| [`omar-vision/`](omar-vision) | Omar ([fresh4](https://github.com/fresh4)) | [checkers-bot](https://github.com/fresh4/checkers-bot), commit bd349e5 (2026-11-10) | Board reader: finds the four `tag36h11` AprilTags at the board corners, flattens the board, and classifies each square's piece by color (`calibrate.py` records the colors). Sample photos in `images/`, results in `output/` |
| [`tyrece-world-state/`](tyrece-world-state) | Tyrece | sent to Tico, November 2026 | `WorldStateConverter`: from three measured corners of the playing grid in the robot frame, the robot-frame XYZ of every square center, of the pieces in the vision code's board state, and of each square of a solver move (start, jump landings, captures). Standard library only |

Tyrece's voice-command noise tests are in [`../voice/noise-tests/`](../voice/README.md).

## How they fit together

```
camera photo ──► omar-vision (board_state, colors) ──► checkers-game (occupancy string, rules, game record)
                                                              │
                                    justin-solver (robot's move) ◄┘
                                                              │
   tyrece-world-state (square ──► robot XYZ) ◄────────────────┘──► arm steps (studies/arm-precision)
```

[`../checkers-game`](../checkers-game/README.md) holds the shared game logic and suggested changes to the
solver and the vision code:

- `checkers-game/justin/`: compulsory captures. py-draughts 1.10.1 treats captures in American checkers
  as optional; WCDF rule 1.19 makes them compulsory, and multi-jumps must be completed (1.20). The suggested
  engine subclass turns that on.
- `checkers-game/omar/board_reading.py`: the 32-character occupancy string (`r`, `b`, `.`, `?` for unsure)
  that the game logic reads, square 1 first.
- The game-play tests (`checkers-game/tests`) run the solver and read Omar's sample photo from the copies
  here: `cd checkers-game`, then `python -m pytest tests -q` (57 tests).

## Notes on integrating the converter

- Its square numbering matches the game's (1-32, left to right, top to bottom of the flattened image).
- Its board normal is right × down. In a frame with z up, that points into the table, so a positive
  `height` moves the target below the board: check `board_normal` and pass a negative height, or flip the
  normal, before using it for the arm.
- It gives square centers. The arm code in `studies/arm-precision` finds the mat from its own AprilTags
  and the camera; the converter is the simpler path when the corners are measured by hand.
