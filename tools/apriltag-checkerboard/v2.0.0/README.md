# Checkers play mat v2.0.0

**Version:** 2.0.0
**Updated:** 2026-11-30
**Status:** tested on the PC (Linux, Python 3.13). Not yet printed, not yet run on WinPython 3.12, not yet used on the arm.

One printable PDF of a checkers play mat for a ROT3U arm with a gripper camera:

- an 8 × 8 board of 25 mm squares (pieces on the dark squares, numbered 1–32 as in `checkers-game`);
- three storage columns on each side for captured pieces and for setting up the next game: 12 slots a side
  on the same diagonal spacing as the board, two of them (L2, R1) crossed out because Sir Pinch-a-lot cannot reach them;
- four corner tags (tag36h11, IDs 0–3, 40 mm) whose centers sit 40 mm out from each board corner along both edges
  (the same IDs and places as v1 and the team's board-reading code), each with an arrow pointing to the far edge;
- small tags (14 mm, IDs 200–255) in all 32 light squares and in the 24 storage cells that have no slot. Pieces
  never stand there, so a camera close to the board always has tags in view;
- a white border of two tag cells around every tag (10 mm for the corner tags, 3.5 mm for the small ones): no tag
  corner touches a dark square or another tag;
- dim gray fold lines, 0.5 in from every page edge that joins another page, and nothing printed in the 0.5 in strip
  along any page edge.

The mat is 340 × 384 mm: four landscape pages of US Letter or A4. Seams run along square edges, so no tag, slot or
text is cut. The layout JSON lists every square, slot and tag corner in board coordinates, with the page it is on.

Preview: `preview/index.html` (3D view of the arm at the near and far picks, the mat, the pages, simulated camera
pictures). It loads three.js from cdnjs and jsDelivr; everything else is in the file.

| File | What it is |
| --- | --- |
| `checkers_board.py` | The generator: PDF and layout JSON. Settings in one `SETTINGS` block |
| `checkers_board_v2.pdf`, `checkers_board_v2.json` | Output with the default settings (US Letter) |
| `reach_check.py` | Where the mat can go and what the gripper camera sees: needs `studies/arm-precision` and a `robot_config.h` (rot3u-robots only) |
| `results/` | Output of `reach_check.py` for Sir Pinch-a-lot Rev B: `reach_check.json`, top view of the reach, 3D views of the near and far picks, simulated camera pictures |
| `make_preview.py`, `preview_template.html`, `preview/index.html` | The preview page and how it is built |
| `reach_view.py`, `reach_view_template.html`, `preview/reach_view.html` | 3D view of the mat at its game place with the arm (collision boxes) at the grip or approach pose of any square or slot, the camera's view for the 0° and 20° brackets, and where on the mat a piece can be picked (5 mm grid, same test as `reach_check.py`; robust = also 8 mm off). About 70 s to build |
| `test_checkers_board.py` | Tags decode on every page where the JSON puts them; edge strips stay empty; quiet zones clear |

## Install (once)

In the WinPython 3.12 Command Prompt:

```
pip install numpy opencv-python reportlab
```

`reach_check.py` and `make_preview.py` also need `matplotlib`, `pymupdf` and `pillow`; the test needs `pymupdf`.

## Make the PDF

**Jupyter:** paste the whole of `checkers_board.py` into one cell, change `SETTINGS` at the top if needed, run it.
The PDF and JSON are written next to the notebook.

**Terminal:**

```
python checkers_board.py                         # US Letter, defaults below
python checkers_board.py --paper a4
python checkers_board.py --margin-in 0.6         # printer needs a wider edge strip
python checkers_board.py --color-1 "#203060" --color-2 "#F0E0B0"
python checkers_board.py --assembled --output mat_full.pdf   # one big page, for viewing on screen
```

| Setting | Option | Default | Meaning |
| --- | --- | --- | --- |
| `paper` | `--paper letter\|a4` | `letter` | Paper. Portrait or landscape, whichever needs fewer pages (landscape for this mat) |
| `margin_in` | `--margin-in` | `0.5` | Strip at every page edge where nothing is printed; the fold lines sit on its inner edge |
| `color_1`, `color_2` | `--color-1`, `--color-2` | black, white | Dark and light squares. Tags and their borders stay black and white |
| `square_mm` | `--square-mm` | `25` | Board square (the S40 piece is 25 mm across) |
| `storage_cols` | `--storage-cols` | `3` | Storage columns on each side (0 = none) |
| `unused_slots` | | `[[0, -3], [0, 9]]` | Slots (row, column) to cross out; from `reach_check.py` |
| `big_tag_mm`, `big_tag_offset_mm` | `--big-tag-mm`, `--big-tag-offset-mm` | `40`, `40` | Corner tags and where their centers are |
| `small_tag_mm` | `--small-tag-mm` | `14` | Small tags (0 = none). Tag plus border must fit in a square |
| `quiet_cells` | | `2` | White border around every tag, in tag cells (side / 8) |
| `arrows` | `--arrows` / `--no-arrows` | on | Arrow beside each corner tag |
| `near_edge_from_base_mm` | | `126` | Printed on the mat and used in the JSON's robot coordinates |

## Print and assemble

1. Print from Adobe Reader at **100 %** (actual size). On Tico's laptop the Windows default printing shrank 10 cm
   to 9.6 cm even at "actual size". The bar in front of the board must measure 100 mm.
2. On each page, fold the strip outside every dashed line to the back.
3. Lay the pages out by the labels in their corners (page 1 is the far-left page), butt the folds, tape on the back.
4. Tape the mat flat on the 9.25 mm plexiglass with the center line through the robot's base axis and the board's
   near edge 126 mm from the axis (the line in front of the board marks the center).
5. Taped seams can be off by about a millimetre. Each tag's page is in the JSON, so software can use tags from one
   page at a time, or fit a small shift per page.

## Board coordinates (the JSON)

Origin at the board center on its printed face; +X toward the far edge (the human's side, up on the paper), +Y to
the left as seen from the robot, Z up. Row 0 is the far row, column 0 the left column; storage columns are −1 to −3
(left) and 8 to 10 (right). Tag corners are listed top-left, top-right, bottom-right, bottom-left of the upright tag
(OpenCV ArUco order). With the board centered on the base x axis: base x = X + 226, base y = Y.

## Where the mat goes, and what the camera sees (Sir Pinch-a-lot Rev B)

From `python reach_check.py --board-png <picture of the assembled mat>` with the 2026-11-28 `robot_config.h`, the
collision boxes of `studies/arm-precision`, and these assumptions: grasp point (4 mm behind the jaw tips) 9 mm
above the board; jaw tips at least 1 mm above the board; the same gripper pitch must also reach 55 mm straight
above the grasp (clears a king stack); every joint at least 2° inside its range.

| Result | Value |
| --- | --- |
| Board near edge from the base axis, every dark square pickable | 116–140 mm |
| The same, with every pick still working 8 mm off in each direction (the arm model is 6–8 mm off) | 124–130 mm (126 chosen) |
| Grasp point from the base axis, nearest to farthest dark square | 139 mm (square 31) to 325 mm (square 4) |
| Steepest usable gripper pitch | −70° on the near rows, −35° at the far corner |
| Storage slots out of reach | L2 and R1 (far row, crossed out) |

At the far end the arm is nearly stretched out (shoulder 22°, elbow −44°), where the shoulder servo is weakest and
the arm sways longest (arm-precision observations, 2026-11-28).

**Camera.** With the camera parallel to the gripper (as mounted), the target square is below the picture at the
approach pose for 17 of the 32 squares; a look pose that aims the camera at the square from 110 mm reaches 29 of 32.
Tilting the camera 20° toward the jaw tips keeps the target in the picture on all 32 approaches and makes the look
pose reachable everywhere:

| Camera tilt | Target in view at approach | Fewest small tags readable at approach | Look pose reachable | Fewest small tags from the look pose |
| --- | --- | --- | --- | --- |
| 0° (as mounted) | 15 / 32 | 0 | 29 / 32 | 8 |
| 10° | 28 / 32 | 1 | 32 / 32 | 8 |
| 20° | 32 / 32 | 2 | 32 / 32 | 9 |
| 25° | 32 / 32 | 5 | 32 / 32 | 9 |

A tag counts when its shortest side is at least 18 px (640 × 480, ELP lens model, f 460 px). Pieces standing on the
board, which hide some tags, are not modeled.

**Corner tags.** No reachable pose reads all four corner tags at once: the far pair (0, 1) read together from many
poses, the near tags (2, 3) only one at a time with the base turned toward them. Board-reading code that needs all
four tags in one picture will not work from the gripper camera; any picture with four or more small tags gives the
board's pose instead.

## Licence

BSD 3-Clause, Copyright (c) 2026 Tico Hannan. See the repository `LICENSE`.
