"""T40 (T for the truss head, 40 for the cone angle): the S40 stackable checker reshaped for a steel truss-head
screw, head up, for the magnet pick-up.

What changes from the S40 (25 mm across, 40 deg cone on a 2 mm shoulder):

- the tip flat grows from 4 mm to the screw head's width + 0.6 mm, so the head sits flat on it;
- a 3.5 mm hole runs down the axis from the tip into the socket; the screw cuts its own thread in it;
- the socket gets a cylindrical recess at its top, wide and deep enough for the head of the piece below;
- the band (the shoulder's height, which is the stack pitch) is set from the screw's overall length, so that in a
  king the upper piece's shank end lands on the lower piece's head: steel to steel, with a set interference, so
  the contact is sure and the upper piece rests on the screws a fraction of a mm above the shoulder.

Lengths in mm; z up from the piece's base; r from its axis.

What stays: 25 mm across, the 40 deg cone and the 2 mm shoulder (so the magnet cup's 40 deg funnel matches), the 0.5 mm
cone-to-socket play. What it costs: the cone is 6.4 mm tall where the S40's is 10.1, so a stack catches a piece set
up to about 5.9 mm off center (the socket's mouth less the tip flat) where the S40 caught about 9.

    python t40.py               writes stl/t40.stl (as printed: base on the bed)

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, asdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent


@dataclass
class Screw:
    """#8-32 x 1/2 in zinc-plated truss head (measured by Tico 2026-12-12 unless noted)."""
    head_d: float = 9.66
    head_h: float = 2.60          # flat underside to the dome top
    total: float = 13.65          # head top to shank end
    thread_d: float = 4.08

    @property
    def shank(self):
        return self.total - self.head_h


@dataclass
class T40:
    screw: Screw = None
    D: float = 25.0               # as S40
    shoulder: float = 2.0         # as S40
    alpha: float = 40.0           # cone half angle, as S40
    clr: float = 0.3              # radial play between a cone and the socket above it (rev A: 0.5, too loose)
    seat_clr: float = 0.3         # tip flat's radius over the head's
    head_clr: float = 0.5         # radial play around the lower piece's head in the socket's recess
    roof_clr: float = 0.4         # roof above the lower head, with the pieces on their shoulders
    interference: float = -0.25   # rev B: the upper shank end stops this far above the lower head top, so a stack
                                  # stands on its flat shoulders (rev A, +0.3: on the domed head, and it rocked).
                                  # Lifted, the magnet pulls the lower head up onto the shank end: steel to steel
    hole_d: float = 3.5           # printed pilot hole for the #8 thread in PLA

    def __post_init__(self):
        self.screw = self.screw or Screw()

    # ------------------------------------------------------------------ sizes
    def sizes(self):
        s, ta = self.screw, math.tan(math.radians(self.alpha))
        R = self.D / 2
        Rb = R - self.shoulder
        rt = s.head_d / 2 + self.seat_clr
        P = s.total - self.interference               # band height = stack pitch on the shoulders
        H = P + (Rb - rt) / ta                         # tip flat
        end = H - s.shank                              # shank end, own frame
        z_roof = H + s.head_h - P + self.roof_clr      # lower head top (seated on shoulders) + roof clearance
        Rm = Rb + self.clr                             # socket's mouth
        r_rec = s.head_d / 2 + self.head_clr
        z_rec = (Rm - r_rec) / ta                      # where the socket's cone meets the recess
        return dict(R=R, Rb=Rb, rt=rt, P=P, H=H, head_top=H + s.head_h, end=end, z_roof=z_roof, Rm=Rm, r_rec=r_rec,
                    z_rec=z_rec, protrude=z_roof - end, thread_len=H - z_roof, ta=ta)

    def profile(self):
        """Half-section (r, z), counter-clockwise, the axis hole left out (it is cut separately)."""
        z = self.sizes()
        return [(0.0, z["z_roof"]), (z["r_rec"], z["z_roof"]), (z["r_rec"], z["z_rec"]), (z["Rm"], 0.0), (z["R"], 0.0),
                (z["R"], z["P"]), (z["Rb"], z["P"]), (z["rt"], z["H"]), (0.0, z["H"])]

    def checks(self):
        """Returns {name: (value, ok)} for the things that must hold."""
        z, s = self.sizes(), self.screw
        out = {}
        out["thread length in plastic (>= 8)"] = (z["thread_len"], z["thread_len"] >= 8.0)
        out["shank end below the roof (> 0)"] = (z["protrude"], z["protrude"] > 0.0)
        # stack: upper seated on the lower's screw, raised by the interference
        lift = max(self.interference, 0.0)                               # > 0: resting on the screws
        head_top_in_upper = z["head_top"] - z["P"] - lift
        out["lower head top to upper roof"] = (z["z_roof"] - head_top_in_upper, z["z_roof"] - head_top_in_upper > 0.2)
        out["lower head edge to recess wall"] = (z["r_rec"] - s.head_d / 2, z["r_rec"] - s.head_d / 2 >= 0.4)
        # lower cone inside the upper socket: radial gap at every height of the lower cone
        zz = np.linspace(0.0, z["H"] - z["P"], 50)                       # heights above the lower shoulder
        r_cone = z["Rb"] - zz * z["ta"]
        zu = zz - lift                                                   # same heights in the upper frame
        r_sock = np.where(zu < z["z_rec"], z["Rm"] - np.maximum(zu, 0) * z["ta"], z["r_rec"])
        gap = float((r_sock - r_cone).min())
        out["lower cone to upper socket (radial)"] = (gap, gap >= 0.25)
        out["stands on its shoulders (shank end above lower head)"] = (-self.interference, self.interference < 0)
        wall = z["R"] - z["Rm"]
        out["band wall at the base"] = (wall, wall >= 1.2)
        out["piece height to head top"] = (z["head_top"], True)
        return out

    # ------------------------------------------------------------------ solid
    def solid(self):
        from manifold3d import CrossSection, Manifold
        cs = CrossSection([np.array(self.profile(), float)])
        body = Manifold.revolve(cs, 96)
        z = self.sizes()
        hole = Manifold.cylinder(z["H"] - z["z_roof"] + 2, self.hole_d / 2, self.hole_d / 2, 32).translate([0, 0, z["z_roof"] - 1])
        return body - hole


def write_stl(p: T40, path):
    import trimesh
    mm = p.solid().to_mesh()
    trimesh.Trimesh(np.asarray(mm.vert_properties)[:, :3], np.asarray(mm.tri_verts)).export(str(path))


if __name__ == "__main__":
    p = T40()
    for k, v in p.sizes().items():
        print(f"{k:12s} {v:8.2f}")
    for k, (v, ok) in p.checks().items():
        print(f"{'ok ' if ok else 'BAD'} {k}: {v:.2f}")
    (HERE / "stl").mkdir(exist_ok=True)
    write_stl(p, HERE / "stl" / "t40.stl")
