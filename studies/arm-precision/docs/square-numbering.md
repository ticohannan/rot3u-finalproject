# Play mat square numbering

The 32 dark squares as `pick_place.ipynb` numbers them (`PIECE_SQUARE`, `MOVE_TO`, the tour), seen from
above with the arm at the bottom. Squares are 25 mm; the near edge is 124 mm from the base axis
(`PLAYMAT_NEAR_EDGE_MM`). `.` is a light square (it carries a tag).

```
                 far edge
   .    1    .    2    .    3    .    4
   5    .    6    .    7    .    8    .
   .    9    .   10    .   11    .   12
  13    .   14    .   15    .   16    .
   .   17    .   18    .   19    .   20
  21    .   22    .   23    .   24    .
   .   25    .   26    .   27    .   28
  29    .   30    .   31    .   32    .
                 near edge
                   arm
 arm's left (+Y)            arm's right
```

Defaults: the piece starts on 22 (`PIECE_SQUARE`) and section 5 moves it to 18 (`MOVE_TO`).
In the arm's base frame square 22 is at X 186.5, Y +37.5 mm and square 18 at X 211.5, Y +12.5 mm.
