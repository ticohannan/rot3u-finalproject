"""Convert fresh4/checkers-bot's grid and checkers squares to robot-frame XYZ.
Standard library only. Coordinates describe square centers, not detected piece
centroids. This module does not solve IK, plan motion, or control servos.
"""
from copy import deepcopy
from math import isfinite, sqrt

def _point(value):
   if not isinstance(value, (list, tuple)) or len(value) != 3:
       raise ValueError("Each measured corner must contain three numbers: [x, y, z]")
   if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v) for v in value):
       raise ValueError("Corner coordinates must be finite numbers")
   return tuple(float(v) for v in value)

def _index(value, maximum, label):
   if type(value) is not int or not 0 <= value < maximum:
       raise ValueError(f"{label} must be an integer from 0 to {maximum - 1}")

class WorldStateConverter:
   """Three corners of the playing grid, measured in ONE robot/world frame.
   top_left: outer corner above/left of grid cell [0][0].
   top_right: outer corner above/right of grid cell [0][7].
   bottom_left: outer corner below/left of grid cell [7][0].
   Match these names to the detector's WARPED image, not your viewing position.
   Use the actual checkerboard edges, excluding AprilTags and margins.
   """
   def __init__(self, top_left, top_right, bottom_left, *, units="cm", frame="robot_base"):
       if units not in ("cm", "mm", "m"):
           raise ValueError("units must be cm, mm, or m")
       if not isinstance(frame, str) or not frame.strip():
           raise ValueError("frame must be a nonempty coordinate-frame name")
       self.origin = _point(top_left)
       self.right = tuple(b - a for a, b in zip(self.origin, _point(top_right)))
       self.down = tuple(b - a for a, b in zip(self.origin, _point(bottom_left)))
       u, v = self.right, self.down
       cross = (u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0])
       length = sqrt(sum(t*t for t in cross))
       scale = sqrt(sum(t*t for t in u)) * sqrt(sum(t*t for t in v))
       if scale == 0 or length / scale < 1e-6:
           raise ValueError("Measured corners must be distinct and non-collinear")
       self.normal = tuple(t / length for t in cross)
       self.units, self.frame = units, frame
   def cell_to_xyz(self, row, col, *, height=0.0):
       """Square center + signed height along right-cross-down board normal.
       Positive height is NOT necessarily robot +Z. Check the normal first;
       use negative height if it points away from the top of your board.
       Height uses the same units as corner measurements.
       """
       _index(row, 8, "row")
       _index(col, 8, "col")
       if isinstance(height, bool) or not isinstance(height, (int, float)) or not isfinite(height):
           raise ValueError("height must be a finite number")
       return [self.origin[i] + (col + 0.5)/8*self.right[i]
               + (row + 0.5)/8*self.down[i] + height*self.normal[i] for i in range(3)]
   @staticmethod
   def square_to_cell(square, *, rotate_180=False):
       """1..32 playable-square numbering, left to right, top to bottom.
       Set rotate_180=True ONLY if solver numbering is rotated relative to
       the detector. This changes coordinates, not piece colors or rules.
       """
       if type(square) is not int or not 1 <= square <= 32:
           raise ValueError("square must be an integer from 1 to 32")
       row, offset = divmod(square - 1, 4)
       col = 2*offset + (1 if row % 2 == 0 else 0)
       return (7-row, 7-col) if rotate_180 else (row, col)
   def square_to_xyz(self, square, *, height=0.0, rotate_180=False):
       return self.cell_to_xyz(*self.square_to_cell(square, rotate_180=rotate_180), height=height)
   def convert_world_state(self, state, *, height=0.0):
       """Return a NEW detector JSON dictionary, adding XYZ for all 64 cells.
       Preserves original FEN, symbols, pixel centers and other fields.
       Does not infer turns/kings or correct the detector's FEN conventions.
       """
       board = state.get("board_state")
       if not isinstance(board, list) or len(board) != 8 or any(
           not isinstance(row, list) or len(row) != 8 for row in board
       ):
           raise ValueError("state['board_state'] must be an 8x8 list")
       if any(cell not in (".", "r", "R", "b", "B") for row in board for cell in row):
           raise ValueError("Board symbols must be '.', 'r', 'R', 'b', or 'B'")
       if any(board[r][c] != "." and (r+c) % 2 != 1 for r in range(8) for c in range(8)):
           raise ValueError("A piece is on a non-playable square; check grid orientation")
       result = deepcopy(state)
       result["world_coordinates"] = {
           "frame": self.frame, "units": self.units,
           "target": "square_center", "height_above_plane_signed": height,
           "board_normal": list(self.normal),
           "square_centers_xyz": [[self.cell_to_xyz(r, c, height=height)
                                   for c in range(8)] for r in range(8)],
           "pieces": [
               {"symbol": board[r][c], "row": r, "col": c,
                "square": r*4 + c//2 + 1,
                "xyz": self.cell_to_xyz(r, c, height=height)}
               for r in range(8) for c in range(8) if board[r][c] != "."
           ],
       }
       return result
   def convert_move(self, path, *, captured_squares=(), height=0.0, rotate_180=False):
       """Map a solver-supplied path and captures to XYZ. Does not select or
       validate legal moves, infer captures, or change the board state.
       path includes start, intermediate jump landings, and final destination.
       """
       path, captures = list(path), list(captured_squares)
       if len(path) < 2:
           raise ValueError("path needs a start and at least one destination")
       def target(square):
           row, col = self.square_to_cell(square, rotate_180=rotate_180)
           return {"solver_square": square, "row": row, "col": col,
                   "xyz": self.cell_to_xyz(row, col, height=height)}
       targets = [target(s) for s in path]
       return {"frame": self.frame, "units": self.units,
               "source": targets[0], "destination": targets[-1],
               "path": targets, "captures": [target(s) for s in captures]}