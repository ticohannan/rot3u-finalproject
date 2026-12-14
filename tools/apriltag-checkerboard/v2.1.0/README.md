# Checkers play mat v2.1.0

**Version:** 2.1.0
**Updated:** 2026-12-11
**Status:** tested on the PC (Linux, Python 3.13): every tag decodes on every page, Letter and A4. Not yet printed.

v2.0.0 ([README](../v2.0.0/README.md)) with two rows of tags added in the far margin, between the board's far edge
and the far corner tags:

- 12 tags of 20 mm (tag36h11, IDs 256–267, white border 5 mm), in rows 117 and 149 mm from the board's center
  toward the far edge, 34 mm apart across the mat, none on the center line (a page seam runs there);
- each dark square's number (1–32, as in `checkers-game` and `studies/arm-precision/docs/square-numbering.md`) in
  small white figures (5.5 pt) in its far-left corner, outside the circle a standing piece covers;
- row numbers 1–8 (1 = the far row) beside the left storage column, upright for someone at the near edge
  (`row_numbers`: "left", "right" or "" for none);
- everything of v2.0.0 where it was: squares, slots, tags 0–3 and 200–255, page split, size (340 × 384 mm, four
  landscape pages of US Letter or A4).

Why: with the magnet hanger (`studies/magnet-pickup/hanger`) the arm picks in the far row at a shallow pitch, and the
gripper camera then looks over the far margin. On v2.0.0 it read as few as 1 tag at squares 1 and 2; with v2.1.0
at least 3 at every square (8 or more except square 4) on the arm model.

`armprec.playmat.PlayMatSpec.render` draws the same figures, so the mat's own picture, which the piece finder
compares with the camera's, matches the print.

The layout JSON marks the new tags with `"kind": "margin"`. `armprec.playmat` reads v2.1.0's JSON by default and uses
all three kinds; a printed v2.0.0 mat is measured the same (its missing tags are never seen). A notebook that sets
`PLAYMAT_JSON` to the v2.0.0 file keeps working; set it to `tools/apriltag-checkerboard/v2.1.0/checkers_board_v2_1.json`
to use the new tags.

## Make the PDF

```
python checkers_board.py                         # US Letter: checkers_board_v2_1.pdf and .json
python checkers_board.py --paper a4
python checkers_board.py --margin-tag-mm 0       # the v2.0.0 layout
```

Print at 100 % (Actual size) from Adobe Reader; fold, butt and tape as for v2.0.0.

## Test

```
python test_checkers_board.py                    # needs pymupdf
```

Checks that every tag decodes on the pages where the JSON puts it, edge strips stay empty, quiet zones never touch a
dark square or another tag, and nothing of v2.0.0 moved.

## License

Author: Tico Hannan. BSD-3-Clause.
