"""The gripper's jaws as numbers the pick-and-place code can check poses with (DD-PREC, PP-2).

The ROT3U gripper's two fingers swing on short links, so they stay nearly parallel while they open, and the tips
move back along the gripper as the gap grows. Each tip is a pair of plates with the links between them, a rubber
pad on its inner edge, and a screw through it whose head is the lowest point underneath.

    gap(us)        distance between the two rubber faces at a gripper pulse (no piece between them)
    us_for_gap     the pulse that gives a gap
    tip_z5(us)     where the jaw tips are along the gripper (frame 5 z), mm
    grasp_5()      the point of frame 5 that is put on a piece's axis: the pad's height, where a held piece sits
    low_points     the points of a jaw that come nearest the mat, in frame 5 (x5 toward the camera, z5 toward the tips)

The gap follows half = y0 + L sin(theta), theta = theta_ref + (us_ref - us) / us_per_deg (a lower pulse opens the
jaws). y0 and theta_ref are solved from two measured gaps; with three or more, us_per_deg is fitted too. The tips
move along the gripper by L (cos(theta) - cos(theta_hold)).

Sir Pinch-a-lot, 2026-12-07. By caliper: plate stack 6.13 mm, screw head 8.25 mm below the top of the upper plate,
pad 11 mm long, tip 10.8 mm wide; gap 48 mm at 1150 us and about 34 at 1400, jaws pushed apart. On a 25 mm piece:
barely touching at 1540 us, firm at 1560, very firm at 1570; opening again it still holds at 1540 and slips out at
1530. The mechanism is very loose: pushed together, the jaws still touch the piece at 1430 and clear it at 1410, so
the gap is about 7 mm narrower that way (`play_mm`). A gap "with play" is what is needed for the jaws to clear
something whichever way the play sits. Not measured: where a held piece sits (a photograph: about 4 mm behind the
tips), where the plate stack sits against the gripper's axis and the link length (the arm's reference drawing).
`measured` says whether the sizes in use were taken on this arm; `require_measured()` stops a descent to grip
height on a real arm when they were not.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, asdict

import numpy as np

PIECE_D = 25.0


@dataclass
class JawModel:
    gaps_mm: dict = field(default_factory=lambda: {1150.0: 48.0, 1400.0: 34.0, 1540.0: 25.0})   # pulse: gap between the rubber faces,
                                       # jaws pushed apart (where a held piece pushes them)
    play_mm: float = 7.0               # how much narrower the gap is with the jaws pushed together (loose gears and links)
    link_mm: float = 30.8              # the finger's swing radius
    us_per_deg: float = 10.6           # gripper servo, pulse per degree of the links
    tip_z5_closed_on_25: float = 3.0   # jaw tips ahead of frame 5's origin when the gap is 25 mm
    piece_behind_tip_mm: float = 5.5   # where a piece's axis is aimed, behind the jaw tips: the middle of the pad (a photograph
                                       # of a held piece showed about 4)
    pad_len_mm: float = 11.0           # rubber pad along the inner edge, from the tip back
    tip_width_mm: float = 10.8         # rubber face to the tip's outer edge (10.8 and 12.0 on the two jaws; soft rubber)
    stack_mm: float = 6.13             # top of the upper plate to the bottom of the lower plate
    stack_mid_x5: float = -2.65        # middle of the plate stack, from the gripper's axis (camera side +)
    screw_below_mm: float = 2.12       # screw head below the lower plate (8.25 from the top of the upper plate)
    screw_from_tip_mm: float = 5.0     # its center, back from the tip
    across_y5_mm: float = 0.0          # the grasp point across the jaws (frame 5 y): where the two jaws really meet,
                                       # from the closing study (0 = on the gripper's axis)
    measured: bool = False             # True once the values above come from calipers on this arm
    note: str = "sizes, gaps and contact pulse measured 2026-12-07; where a piece sits from a photograph"

    def __post_init__(self):
        self.gaps_mm = {float(k): float(v) for k, v in dict(self.gaps_mm).items()}
        self._fit()

    # ------------------------------------------------------------------ gap against pulse
    def _fit(self):
        pts = sorted(self.gaps_mm.items())
        if len(pts) < 2:
            raise ValueError("the jaw model needs the gap at two gripper pulses or more")
        us = np.array([p[0] for p in pts]); half = np.array([p[1] for p in pts]) / 2.0
        self._us_ref = float(us[-1])

        def solve(k):
            best = None
            for th in np.radians(np.arange(-30.0, 75.0, 0.05)):
                s = np.sin(th + np.radians((self._us_ref - us) / k))
                y0 = float(np.mean(half - self.link_mm * s))
                e = float(np.sum((y0 + self.link_mm * s - half) ** 2))
                if best is None or e < best[0]:
                    best = (e, th, y0)
            return best
        if len(pts) >= 3:
            cands = [(solve(k), k) for k in np.arange(8.0, 13.01, 0.1)]
            (e, th, y0), k = min(cands, key=lambda c: c[0][0])
            self.us_per_deg = float(round(k, 2))
        else:
            e, th, y0 = solve(self.us_per_deg)
        self._th_ref, self._y0, self.fit_rms_mm = float(th), float(y0), float(math.sqrt(e / len(pts)))
        self._th_hold = self._theta(self.us_for_gap(PIECE_D))

    def _theta(self, us):
        return self._th_ref + math.radians((self._us_ref - float(us)) / self.us_per_deg)

    def gap(self, us):
        """Gap between the rubber faces at gripper pulse us (mm; negative: the faces would cross)."""
        return 2.0 * (self._y0 + self.link_mm * math.sin(self._theta(us)))

    def clear_us(self, width_mm=PIECE_D, each_side_mm=1.5):
        """The pulse at which the jaws clear something width_mm wide by each_side_mm a side, even pushed together."""
        return self.us_for_gap(width_mm + self.play_mm + 2.0 * each_side_mm)

    def us_for_gap(self, gap_mm):
        s = (gap_mm / 2.0 - self._y0) / self.link_mm
        if abs(s) > 1.0:
            raise ValueError(f"the jaws cannot make a gap of {gap_mm:g} mm")
        return self._us_ref - math.degrees(math.asin(s) - self._th_ref) * self.us_per_deg

    # ------------------------------------------------------------------ geometry in frame 5
    def tip_z5(self, us):
        """Jaw tips along the gripper (frame 5 z) at pulse us: they move back as the jaws open."""
        return self.tip_z5_closed_on_25 + self.link_mm * (math.cos(self._theta(us)) - math.cos(self._th_hold))

    def grasp_5(self):
        """The point of frame 5 put on a piece's axis: mid height of the pads, where a held 25 mm piece sits."""
        return np.array([self.stack_mid_x5, self.across_y5_mm, self.tip_z5_closed_on_25 - self.piece_behind_tip_mm])

    def low_points(self, us):
        """(x5, z5) of the points of a jaw nearest the mat: the lower plate's tip corner and the screw head."""
        t = self.tip_z5(us)
        low = self.stack_mid_x5 - self.stack_mm / 2.0
        return [(low, t), (low - self.screw_below_mm, t - self.screw_from_tip_mm)]

    def lowest_mm(self, origin_z, pitch_deg, us):
        """Height of the jaws' lowest point when frame 5's origin is origin_z high and the gripper's pitch is pitch_deg."""
        f = math.radians(pitch_deg)
        return min(origin_z + x * math.cos(f) + z * math.sin(f) for x, z in self.low_points(us))

    def contact_height_mm(self, pitch_deg):
        """How tall the strip of a standing piece is that a pad touches, at a gripper pitch."""
        f = abs(math.radians(pitch_deg))
        return min(self.stack_mm / max(math.cos(f), 1e-6), self.pad_len_mm / max(math.sin(f), 1e-6))

    def outer_half_mm(self, us):
        """From the gripper's axis to a tip's outer edge."""
        return self.gap(us) / 2.0 + self.tip_width_mm

    def finger_boxes_5(self, us, back_mm=30.0):
        """The two finger tips as boxes in frame 5, (lo, hi) each, for drawing and for the simulator."""
        h, t = self.gap(us) / 2.0, self.tip_z5(us)
        x0, x1 = self.stack_mid_x5 - self.stack_mm / 2.0, self.stack_mid_x5 + self.stack_mm / 2.0
        return [((x0, s * h if s > 0 else -(h + self.tip_width_mm), t - back_mm),
                 (x1, (h + self.tip_width_mm) if s > 0 else -h, t)) for s in (1, -1)]

    # ------------------------------------------------------------------ bookkeeping
    def require_measured(self, what="this move", sim=False):
        if not (self.measured or sim):
            raise RuntimeError(
                f"{what} takes the jaws down to grip height, and the jaw sizes in use are estimates ({self.note}). "
                "Measure them (section 3's table), put them in GRIPPER in my_settings.py with measured=True, run 0.1 and "
                "0.2 again. PORT = \"SIM\" runs without this")

    def to_dict(self):
        d = asdict(self)
        d["gaps_mm"] = {str(int(k) if float(k).is_integer() else k): v for k, v in self.gaps_mm.items()}
        d.update(fit_rms_mm=self.fit_rms_mm, us_hold_on_25=self.us_for_gap(PIECE_D))
        return d

    def describe(self):
        g = ", ".join(f"{self.gap(u):.0f} mm at {u:.0f}" for u in sorted(self.gaps_mm))
        return (f"jaws ({'measured' if self.measured else 'ESTIMATES: ' + self.note}): gap {g} us; touch a 25 mm piece at "
                f"about {self.us_for_gap(PIECE_D):.0f} us; tips {self.tip_z5(min(self.gaps_mm)):+.0f} mm along the gripper "
                f"when open, {self.tip_z5_closed_on_25:+.0f} on a piece; plate stack {self.stack_mm:g} mm, screw head "
                f"{self.screw_below_mm:g} mm below it; pad {self.pad_len_mm:g} mm long")
