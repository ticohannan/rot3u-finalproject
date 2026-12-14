"""Checkers, screws, coils and electromagnets, and the scenes built from them (DD-MAG MP-1..MP-3).

Lengths in mm, masses in g, forces in N unless a name says otherwise. Scene frame: z = 0 is the
magnet's pole face, the magnet is above it, the checker hangs below; the top of the upper screw is at
z = -gap.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .fem import AIR, SOFT_IRON, Material, Rect, Scene

G = 9.81
RHO_CU = 1.72e-8          # ohm m at 20 C
RHO_CU_DENSITY = 8.96     # g/cm^3
C_CU = 0.385              # J/(g K)
STEEL_DENSITY = 7.85e-3   # g/mm^3


# --------------------------------------------------------------------------- checker
def shoulder_profile(D=25.0, band_h=12.0, shoulder=2.0, tip_d=4.0, alpha=40.0, clr=0.5, vclr=0.5, **_):
    """Half-section of a shoulder-family stackable piece (S40 with the defaults), as in the
    stackable-pieces study, without the small chamfers. Returns (profile, sizes)."""
    R, rt = D / 2, tip_d / 2
    ta = math.tan(math.radians(alpha))
    Rb = R - shoulder
    h = (Rb - rt) / ta
    H = band_h + h
    Rm = Rb + clr
    hs = h + vclr
    rs = Rm - hs * ta
    prof = [(0, hs), (rs, hs), (Rm, 0), (R, 0), (R, band_h), (Rb, band_h), (rt, H), (0, H)]
    return prof, dict(R=R, H=H, pitch=band_h, tip_r=rt, roof_z=hs, roof_r=rs, solid_axis=H - hs, vclr=vclr)


def _mask(profile, d):
    rmax = max(r for r, _ in profile)
    zmax = max(z for _, z in profile)
    r = np.arange(d / 2, rmax, d)
    z = np.arange(d / 2, zmax, d)
    RR, ZZ = np.meshgrid(r, z, indexing="ij")
    inside = np.zeros(RR.shape, bool)
    n = len(profile)
    for i in range(n):
        xi, yi = profile[i]
        xj, yj = profile[i - 1]
        cond = (yi > ZZ) != (yj > ZZ)
        with np.errstate(divide="ignore", invalid="ignore"):
            xc = (xj - xi) * (ZZ - yi) / (yj - yi) + xi
        inside ^= cond & (RR < xc)
    return r, z, inside


def piece_volumes(profile, wall=1.2, d=0.05):
    """Volume of the piece and of its outer shell `wall` thick (mm^3). The distance to the surface
    is measured in the section plane, which is exact for a body of revolution."""
    from scipy import ndimage
    r, z, ins = _mask(profile, d)
    full = np.concatenate([ins[::-1], ins], axis=0)               # mirror across the axis
    dist = ndimage.distance_transform_edt(np.pad(full, 1)) * d
    dist = dist[1:-1, 1:-1][ins.shape[0]:]
    dv = 2 * math.pi * r[:, None] * d * d
    V = float(np.sum(dv * ins))
    Vshell = float(np.sum(dv * (ins & (dist <= wall))))
    return V, Vshell


@dataclass(frozen=True)
class Screw:
    """A steel screw standing on the checker's axis, top flush with the tip."""
    name: str
    d_nominal: float          # thread size, mm
    d_eff: float              # diameter of the equivalent smooth rod (about the pitch diameter)
    stress_area: float        # mm^2, for the mass of the threaded part
    length: float             # mm, threaded length (below the head, or the whole grub screw)
    head_d: float = 0.0       # 0 = headless (grub / set screw)
    head_k: float = 0.0       # head height
    material: Material = None
    hole_d: float = 0.0       # hole printed in the PLA

    @property
    def total_length(self):
        return self.length + self.head_k

    @property
    def mass(self):
        return STEEL_DENSITY * (self.stress_area * self.length + math.pi / 4 * self.head_d ** 2 * self.head_k * 0.85)

    @property
    def top_d(self):
        return self.head_d or self.d_eff

    def displaced_pla(self, density):
        return density * (math.pi / 4 * self.d_nominal ** 2 * self.length + math.pi / 4 * self.head_d ** 2 * self.head_k)


THREADS = {   # nominal: (d_eff, stress area, pan head dk, pan head k, hole in PLA)
    "M2": (1.74, 2.07, 4.0, 1.6, 1.7),
    "M2.5": (2.21, 3.39, 5.0, 2.1, 2.1),
    "M3": (2.68, 5.03, 5.6, 2.4, 2.6),
}


def make_screw(thread, length, head="grub", material=None):
    """head: 'grub' (headless set screw) or 'pan' (ISO 7045 pan head, the head forms the tip flat)."""
    from .fem import SCREW_STEEL
    de, As, dk, k, hole = THREADS[thread]
    mat = material or SCREW_STEEL
    if head == "grub":
        return Screw(f"{thread}x{length:g} grub", float(thread[1:]), de, As, length, 0.0, 0.0, mat, hole)
    if head == "pan":
        return Screw(f"{thread}x{length:g} pan", float(thread[1:]), de, As, length, dk, k, mat, hole)
    raise ValueError(head)


def checker_mass(profile, density, walls_mm, infill, screw: Screw = None):
    """Printed mass (g): shell `walls_mm` thick printed solid, the rest at `infill` (0..1)."""
    V, Vs = piece_volumes(profile, walls_mm)
    m = density * (Vs + infill * (V - Vs))
    if screw is not None:
        m += screw.mass - min(1.0, max(infill, 0.6)) * screw.displaced_pla(density)
    return m


# --------------------------------------------------------------------------- coils
@dataclass(frozen=True)
class Winding:
    """A coil of rectangular section. Give resistance and either turns or the copper fill."""
    r_in: float
    r_out: float
    length: float
    resistance: float                 # ohm at 20 C
    turns: float = 0.0                # 0 = estimate from the fill factor
    fill: float = 0.5                 # copper area / window area, used when turns are not known
    wire_d: float = 0.0               # bare wire diameter, if known (with turns)

    @property
    def window(self):
        return (self.r_out - self.r_in) * self.length

    @property
    def mean_turn(self):
        return math.pi * (self.r_in + self.r_out)

    @property
    def copper_area(self):
        if self.turns and self.wire_d:
            return self.turns * math.pi / 4 * self.wire_d ** 2
        return self.fill * self.window

    @property
    def n_turns(self):
        """Turns; when not given, the number that gives this resistance with this much copper."""
        if self.turns:
            return self.turns
        return math.sqrt(self.resistance * self.copper_area * 1e-6 / (RHO_CU * self.mean_turn * 1e-3))

    @property
    def copper_mass(self):
        return RHO_CU_DENSITY * self.copper_area * self.mean_turn * 1e-3

    def current(self, volts):
        return volts / self.resistance

    def power(self, volts):
        return volts ** 2 / self.resistance

    def ampere_turns(self, volts):
        return self.n_turns * self.current(volts)

    def heating_rate(self, volts):
        """K/s with no heat loss at all (copper only): the first seconds of a bare coil."""
        return self.power(volts) / (self.copper_mass * C_CU)

    def surface_mm2(self):
        return 2 * math.pi * (self.r_in + self.r_out) * self.length + 2 * math.pi * (self.r_out ** 2 - self.r_in ** 2)

    def free_air_current(self, rise_K=80.0, h=25.0):
        """Continuous current (A) for a bare coil cooled only by still air on its own surface."""
        p = h * self.surface_mm2() * 1e-6 * rise_K
        return math.sqrt(p / self.resistance)


# --------------------------------------------------------------------------- magnets
@dataclass(frozen=True)
class Magnet:
    """An axisymmetric electromagnet: winding, optional iron core, optional back plate and shell."""
    name: str
    winding: Winding
    coil_z0: float = 0.0              # bottom of the winding above the pole face
    core_d: float = 0.0               # 0 = air core
    core_len: float = 0.0
    pole_d: float = 0.0               # pole shoe on the core's face (0 = none)
    pole_t: float = 0.0
    back_t: float = 0.0               # back plate thickness (0 = none)
    back_d: float = 0.0
    shell_od: float = 0.0             # 0 = no shell (open rod core)
    shell_wall: float = 0.0
    mass: float = 0.0                 # g, the part that hangs on the arm
    volts_rated: float = 5.0
    note: str = ""
    core_material: Material = SOFT_IRON

    def rects(self, ampere_turns):
        w = self.winding
        out = [Rect("coil", w.r_in, w.r_out, self.coil_z0, self.coil_z0 + w.length, AIR, ampere_turns)]
        if self.core_d:
            out.append(Rect("core", 0.0, self.core_d / 2, 0.0, self.core_len, self.core_material, body="magnet"))
            if self.pole_d:
                out.append(Rect("pole", self.core_d / 2, self.pole_d / 2, 0.0, self.pole_t, self.core_material, body="magnet"))
        if self.back_t:
            out.append(Rect("back", 0.0, self.back_d / 2, self.core_len, self.core_len + self.back_t,
                            self.core_material, body="magnet"))
        if self.shell_od:
            out.append(Rect("shell", self.shell_od / 2 - self.shell_wall, self.shell_od / 2, 0.0, self.core_len,
                            self.core_material, body="magnet"))
        return out

    @property
    def face_r(self):
        return (self.pole_d or self.core_d) / 2

    @property
    def top(self):
        return max(self.core_len + self.back_t, self.coil_z0 + self.winding.length)


def build_scene(magnet: Magnet, volts, screw: Screw = None, gap=0.1, lower: Screw = None, pitch=12.0,
                ampere_turns=None, remanence_At=None, h_min=None, **scene_kw):
    """Magnet over one screw (and optionally the screw of a second checker below it).

    gap: pole face to the top of the upper screw. The lower screw's top is `pitch` below the upper
    screw's top, so the screw-to-screw gap is pitch - upper.total_length.
    remanence_At: {"screw": At} puts a current sheet around the upper screw to stand in for its
    remanent magnetization (coercive force x length), with the coil off.
    """
    At = magnet.winding.ampere_turns(volts) if ampere_turns is None else ampere_turns
    rects = list(magnet.rects(At))
    focus = [(0.0, 0.0), (magnet.face_r, 0.0)]
    hm = h_min or max(0.0125, min(0.03, gap / 4))
    if screw is not None:
        rects += _screw_rects(screw, -gap, "screw1")
        focus += [(screw.top_d / 2, -gap), (0.0, -gap)]
        if remanence_At:
            At_s = remanence_At.get("screw", 0.0)
            rs = screw.d_eff / 2
            rects.append(Rect("remanence", rs + 0.05, rs + 0.15, -gap - screw.total_length, -gap, AIR, At_s))
        if lower is not None:
            gss = pitch - screw.total_length
            if gss < 0.04:
                raise ValueError(f"upper screw ({screw.total_length} mm) is longer than the stack pitch {pitch} mm allows")
            ztop2 = -gap - pitch
            rects += _screw_rects(lower, ztop2, "screw2")
            focus += [(lower.top_d / 2, ztop2), (0.0, ztop2 + gss), (screw.d_eff / 2, ztop2 + gss)]
            hm = min(hm, max(0.0125, gss / 4))
    sc = Scene(rects=rects, focus=focus, h_min=hm, **scene_kw)
    return sc


def _screw_rects(s: Screw, z_top, body):
    out = []
    z = z_top
    if s.head_d:
        out.append(Rect(body + " head", 0.0, s.head_d / 2, z - s.head_k, z, s.material, body=body))
        z -= s.head_k
    out.append(Rect(body + " shank", 0.0, s.d_eff / 2, z - s.length, z, s.material, body=body))
    return out


# --------------------------------------------------------------------------- catalogue from the constraints file
def magnet_from_dict(name, d):
    w = d["winding"]
    wind = Winding(w["r_in"], w["r_out"], w["length"], w["resistance_ohm"], w.get("turns", 0.0),
                   w.get("fill", 0.5), w.get("wire_d", 0.0))
    keys = ("coil_z0", "core_d", "core_len", "pole_d", "pole_t", "back_t", "back_d", "shell_od",
            "shell_wall", "mass", "volts_rated", "note")
    return Magnet(name=name, winding=wind, **{k: d[k] for k in keys if k in d})


def load_magnets(constraints):
    return {k: magnet_from_dict(k, v) for k, v in constraints["magnets"].items() if not k.startswith("_")}
