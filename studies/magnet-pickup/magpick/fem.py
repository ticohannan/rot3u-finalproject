"""Axisymmetric magnetostatic field solver and force calculation (DD-MAG MP-4..MP-6).

Everything is a body of revolution about the z axis: coils, cores, shells and screws are stacks of
rectangles in the (r, z) half-plane. The unknown is the flux function psi = r * A_phi (Wb/rad):

    B_r = -(1/r) d(psi)/dz        B_z = (1/r) d(psi)/dr
    -d/dr( nu/r d(psi)/dr ) - d/dz( nu/r d(psi)/dz ) = J_phi        nu = 1/mu

It is discretized by finite volumes on a graded tensor grid (nodes on the material edges), solved
with a sparse direct solver, and iterated for iron saturation (nu depends on |B|). The force on a
body is the Maxwell stress integrated over a closed cylinder in air around it.

SI units inside (m, A, T, N). The helper functions take mm.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np
import scipy.sparse as sp
import scipy.sparse.linalg as spla

MU0 = 4e-7 * math.pi
NU0 = 1.0 / MU0


# --------------------------------------------------------------------------- materials
@dataclass(frozen=True)
class Material:
    """Reluctivity law nu(B) = min(nu0, k1 * exp(k2 * B^2) + k3) (Brauer). Air: linear, nu0."""
    name: str
    mu_i: float = 1.0          # initial relative permeability (1 = non-magnetic)
    k1: float = 47.4           # m/H; with k2 sets the knee: H(1.5 T) ~ 2.6 kA/m, H(2.0 T) ~ 35 kA/m
    k2: float = 1.472          # 1/T^2

    @property
    def magnetic(self) -> bool:
        return self.mu_i > 1.0

    def nu(self, B):
        B = np.asarray(B, float)
        if not self.magnetic:
            return np.full(B.shape, NU0)
        k3 = max(NU0 / self.mu_i - self.k1, 0.0)
        return np.minimum(NU0, self.k1 * np.exp(self.k2 * np.minimum(B, 3.0) ** 2) + k3)

    def H(self, B):
        return self.nu(B) * np.asarray(B, float)

    def nu_of_H(self, H):
        """Reluctivity as a function of field strength H (A/m): inverts H(B) from a table."""
        H = np.asarray(H, float)
        if not self.magnetic:
            return np.full(H.shape, NU0)
        Bt = _B_TABLE
        Ht = self.H(Bt)
        B = np.interp(H, Ht, Bt)
        with np.errstate(divide="ignore", invalid="ignore"):
            nu = np.where(B > 1e-9, H / np.maximum(B, 1e-30), self.nu(0.0))
        return np.minimum(nu, NU0)


_B_TABLE = np.concatenate([np.linspace(0.0, 2.6, 521), np.linspace(2.65, 12.0, 188)])

AIR = Material("air")
SOFT_IRON = Material("soft iron (core, shell)", mu_i=2000.0)
SCREW_STEEL = Material("screw steel (zinc-plated carbon steel)", mu_i=150.0)


# --------------------------------------------------------------------------- scene
@dataclass
class Rect:
    """A ring of rectangular section: r0..r1, z0..z1 in mm. ampere_turns > 0 makes it a coil."""
    name: str
    r0: float
    r1: float
    z0: float
    z1: float
    material: Material = AIR
    ampere_turns: float = 0.0
    body: str = ""            # bodies with the same label are one rigid part for force boxes


@dataclass
class Scene:
    rects: list = field(default_factory=list)
    focus: list = field(default_factory=list)   # (r, z) points in mm where the grid is finest
    h_min: float = 0.025                        # mm, grid step at a focus point
    h_max: float = 4.0                          # mm, largest step
    growth: float = 0.18                        # step grows by this much per mm away from a focus
    r_max: float = 90.0                         # mm, outer boundary (psi = 0)
    z_pad: float = 90.0                         # mm of air above and below the parts

    def add(self, *rects):
        self.rects.extend(rects)
        return self

    def bounds(self):
        z0 = min(r.z0 for r in self.rects)
        z1 = max(r.z1 for r in self.rects)
        return z0 - self.z_pad, z1 + self.z_pad


def _grid_1d(breaks, focus, h_min, h_max, growth):
    """Grid through every break point; step = h_min at a focus, growing linearly with distance."""
    breaks = sorted(set(round(b, 9) for b in breaks))
    focus = np.asarray(sorted(set(focus)), float)

    def h(x):
        d = np.min(np.abs(focus - x)) if focus.size else 1e9
        return min(h_max, h_min + growth * d)

    xs = [breaks[0]]
    for a, b in zip(breaks[:-1], breaks[1:]):
        x = a
        while True:
            # use the smaller of the steps wanted at x and one step ahead, so the grid also
            # refines when approaching a focus from far away
            step = min(h(x), h(x + h(x)))
            rem = b - x
            if rem <= 1.5 * step:
                n = 2 if rem > 1.2 * step else 1
                for k in range(1, n + 1):
                    xs.append(x + rem * k / n)
                break
            x += step
            xs.append(x)
        xs[-1] = b
    return np.array(xs)


@dataclass
class Solution:
    r: np.ndarray            # node radii, m
    z: np.ndarray            # node heights, m
    psi: np.ndarray          # (nr, nz) flux function, Wb/rad
    Br: np.ndarray           # (nr-1, nz-1) cell-centre flux density, T
    Bz: np.ndarray
    nu: np.ndarray           # (nr-1, nz-1) reluctivity used
    mat_id: np.ndarray       # (nr-1, nz-1) index into scene.rects, -1 = background air
    J: np.ndarray            # (nr-1, nz-1) A/m^2
    scene: Scene = None
    iterations: int = 0
    converged: bool = True

    @property
    def Bmag(self):
        return np.hypot(self.Br, self.Bz)

    # ---- energy -------------------------------------------------------------------------
    def coenergy_linear(self):
        """0.5 * integral(J . A) dV, J. Equals the stored energy when nothing saturates."""
        rc = 0.5 * (self.r[:-1] + self.r[1:])
        dr = np.diff(self.r)[:, None]
        dz = np.diff(self.z)[None, :]
        psi_c = 0.25 * (self.psi[:-1, :-1] + self.psi[1:, :-1] + self.psi[:-1, 1:] + self.psi[1:, 1:])
        return 0.5 * 2 * math.pi * float(np.sum(self.J * psi_c * dr * dz)) + 0 * rc.sum()

    def flux_linkage_per_turn(self, rect_index):
        """Average flux through one turn of coil number rect_index, Wb."""
        m = self.mat_id == rect_index
        dr = np.diff(self.r)[:, None]
        dz = np.diff(self.z)[None, :]
        psi_c = 0.25 * (self.psi[:-1, :-1] + self.psi[1:, :-1] + self.psi[:-1, 1:] + self.psi[1:, 1:])
        area = float(np.sum((dr * dz)[m]))
        return 2 * math.pi * float(np.sum((psi_c * dr * dz)[m])) / area

    # ---- force --------------------------------------------------------------------------
    def force_z_box(self, r_out_mm, z_lo_mm, z_hi_mm, check_air=True):
        """Axial force (N, + = up) on everything inside the cylinder r < r_out, z_lo < z < z_hi,
        by the Maxwell stress tensor. The three surfaces must run through air, at least one cell
        from any iron; they are snapped to the nearest grid lines."""
        r, z = self.r, self.z
        I = int(np.argmin(np.abs(r - r_out_mm * 1e-3)))
        j0 = int(np.argmin(np.abs(z - z_lo_mm * 1e-3)))
        j1 = int(np.argmin(np.abs(z - z_hi_mm * 1e-3)))
        return self._force_z_idx(I, j0, j1, check_air)

    def _force_z_idx(self, I, j0, j1, check_air=True):
        r, z, psi = self.r, self.z, self.psi
        if check_air:
            self._require_air(I, j0, j1)
        rc = 0.5 * (r[:-1] + r[1:])
        dr = np.diff(r)
        dz = np.diff(z)

        def horizontal(j):
            # at node row j, radial midpoints i+1/2 for i < I
            bz = (psi[1:I + 1, j] - psi[:I, j]) / (dr[:I] * rc[:I])
            br = 0.5 * (self.Br[:I, j - 1] + self.Br[:I, j])
            return float(np.sum((bz ** 2 - br ** 2) / (2 * MU0) * 2 * math.pi * rc[:I] * dr[:I]))

        def vertical(i):
            # at node column i, axial midpoints j+1/2 for j0 <= j < j1
            zc_dz = dz[j0:j1]
            br = -(psi[i, j0 + 1:j1 + 1] - psi[i, j0:j1]) / (zc_dz * r[i])
            bz = 0.5 * (self.Bz[i - 1, j0:j1] + self.Bz[i, j0:j1])
            return float(np.sum(br * bz / MU0 * 2 * math.pi * r[i] * zc_dz))

        return horizontal(j1) - horizontal(j0) + vertical(I)

    def _require_air(self, I, j0, j1):
        air = self.mat_id < 0
        for k, q in enumerate(self.scene.rects):
            if not q.material.magnetic:
                air |= self.mat_id == k
        ok = (air[:I, j0 - 1:j0 + 1].all() and air[:I, j1 - 1:j1 + 1].all()
              and air[I - 1:I + 1, j0 - 1:j1 + 1].all())
        if not ok:
            raise ValueError("force box surface touches iron: move it into the air gap")

    def force_on_body(self, body, cells=2):
        """Axial force on all rectangles labelled `body` (a label or a tuple of labels, which are
        then lifted as one). The box runs through the middle of an air gap where a magnetic
        neighbour is above or below, and `cells` grid cells away from the body elsewhere."""
        labels = (body,) if isinstance(body, str) else tuple(body)
        rs = [q for q in self.scene.rects if q.body in labels]
        if not rs:
            raise KeyError(body)
        others = [q for q in self.scene.rects if q.body not in labels and q.material.magnetic]
        r1 = max(q.r1 for q in rs)
        z0 = min(q.z0 for q in rs)
        z1 = max(q.z1 for q in rs)
        node = lambda arr, mm: int(np.argmin(np.abs(arr - mm * 1e-3)))
        I = node(self.r, r1) + cells
        r_box = self.r[I] * 1e3

        def neighbour(edge, sign):
            # nearest magnetic part beyond `edge` (sign +1 above, -1 below) that reaches into the box
            best = None
            for q in others:
                if q.r0 < r_box:
                    dist = (q.z0 - edge) if sign > 0 else (edge - q.z1)
                    if dist >= -1e-9 and (best is None or dist < best):
                        best = dist
            return best

        ju, jd = node(self.z, z1), node(self.z, z0)
        gu, gd = neighbour(z1, +1), neighbour(z0, -1)
        j1 = (ju + node(self.z, z1 + gu)) // 2 if gu is not None else ju + cells
        j0 = (jd + node(self.z, z0 - gd) + 1) // 2 if gd is not None else jd - cells
        return self._force_z_idx(I, j0, j1)

    # ---- probes -------------------------------------------------------------------------
    def B_axis(self, z_mm):
        """B_z on the axis at height z (T), from the innermost cells."""
        zc = 0.5 * (self.z[:-1] + self.z[1:])
        return float(np.interp(z_mm * 1e-3, zc, self.Bz[0, :]))

    def B_mean_in(self, rect_name):
        idx = [k for k, q in enumerate(self.scene.rects) if q.name == rect_name]
        m = np.isin(self.mat_id, idx)
        rc = (0.5 * (self.r[:-1] + self.r[1:]))[:, None]
        w = (rc * np.diff(self.r)[:, None] * np.diff(self.z)[None, :])[m]
        return float(np.sum(self.Bmag[m] * w) / np.sum(w))

    def B_max_in(self, rect_name):
        idx = [k for k, q in enumerate(self.scene.rects) if q.name == rect_name]
        m = np.isin(self.mat_id, idx)
        return float(self.Bmag[m].max())


def solve(scene: Scene, nonlinear=True, max_iter=80, tol=1e-3, relax=0.8, verbose=False) -> Solution:
    """Solve the scene. With nonlinear=False every magnetic part keeps its initial permeability."""
    zlo, zhi = scene.bounds()
    rb = [0.0, scene.r_max] + [q.r0 for q in scene.rects] + [q.r1 for q in scene.rects]
    zb = [zlo, zhi] + [q.z0 for q in scene.rects] + [q.z1 for q in scene.rects]
    fr = [p[0] for p in scene.focus] or [0.0]
    fz = [p[1] for p in scene.focus] or [0.0]
    r = _grid_1d(rb, fr, scene.h_min, scene.h_max, scene.growth) * 1e-3
    z = _grid_1d(zb, fz, scene.h_min, scene.h_max, scene.growth) * 1e-3
    nr, nz = len(r), len(z)
    rc = 0.5 * (r[:-1] + r[1:])
    zc = 0.5 * (z[:-1] + z[1:])
    dr = np.diff(r)
    dz = np.diff(z)

    mat_id = -np.ones((nr - 1, nz - 1), int)
    J = np.zeros((nr - 1, nz - 1))
    for k, q in enumerate(scene.rects):
        mr = (rc > q.r0 * 1e-3) & (rc < q.r1 * 1e-3)
        mz = (zc > q.z0 * 1e-3) & (zc < q.z1 * 1e-3)
        m = np.outer(mr, mz)
        mat_id[m] = k
        if q.ampere_turns:
            J[m] = q.ampere_turns / ((q.r1 - q.r0) * (q.z1 - q.z0) * 1e-6)
        elif q.material.magnetic or True:
            J[m] = 0.0

    def nu_field(B, nu_old=None):
        """Reluctivity per cell. With nu_old the update goes through H = nu_old * B and the
        inverse curve B(H): in saturation B(H) is flat, which keeps the iteration from oscillating."""
        nu = np.full(mat_id.shape, NU0)
        for k, q in enumerate(scene.rects):
            if q.material.magnetic:
                m = mat_id == k
                nu[m] = q.material.nu(B[m]) if nu_old is None else q.material.nu_of_H(nu_old[m] * B[m])
        return nu

    # geometric factors of the finite-volume stencil
    # radial link between node i and i+1 (i = 0..nr-2), per cell row j: (dz_j / 2) / (r_e dr_i)
    gr = (0.5 * dz[None, :]) / (rc[:, None] * dr[:, None])               # (nr-1, nz-1)
    # axial link between node j and j+1, per cell column i, split into the cell's inner and outer
    # halves: integral of dr/r over [r_i, r_c] and [r_c, r_i+1]
    with np.errstate(divide="ignore"):
        lin = np.log(rc / np.where(r[:-1] > 0, r[:-1], 1.0))             # inner half (unused for i=0)
    lout = np.log(r[1:] / rc)
    ga_in = lin[:, None] / dz[None, :]                                   # belongs to node i
    ga_out = lout[:, None] / dz[None, :]                                 # belongs to node i+1

    nid = -np.ones((nr, nz), int)
    inner = np.zeros((nr, nz), bool)
    inner[1:-1, 1:-1] = True
    n = int(inner.sum())
    nid[inner] = np.arange(n)

    # source: quarter of each adjacent cell
    Jq = J * dr[:, None] * dz[None, :] / 4.0
    b = np.zeros((nr, nz))
    b[:-1, :-1] += Jq
    b[1:, :-1] += Jq
    b[:-1, 1:] += Jq
    b[1:, 1:] += Jq
    rhs = b[inner]

    def assemble(nu):
        # east link coefficient for node (i, j) -> (i+1, j): cells (i, j-1) and (i, j)
        cr = np.zeros((nr - 1, nz))
        w = nu * gr
        cr[:, :-1] += w
        cr[:, 1:] += w
        # north link coefficient for node (i, j) -> (i, j+1): cells (i-1, j) outer half, (i, j) inner half
        ca = np.zeros((nr, nz - 1))
        ca[1:, :] += nu * ga_out
        ca[1:-1, :] += (nu * ga_in)[1:, :]
        rows, cols, vals = [], [], []
        diag = np.zeros((nr, nz))
        # radial links
        a, c = nid[:-1, :], nid[1:, :]
        diag[:-1, :] += cr
        diag[1:, :] += cr
        m = (a >= 0) & (c >= 0)
        rows += [a[m], c[m]]
        cols += [c[m], a[m]]
        vals += [-cr[m], -cr[m]]
        # axial links
        a, c = nid[:, :-1], nid[:, 1:]
        diag[:, :-1] += ca
        diag[:, 1:] += ca
        m = (a >= 0) & (c >= 0)
        rows += [a[m], c[m]]
        cols += [c[m], a[m]]
        vals += [-ca[m], -ca[m]]
        rows.append(nid[inner])
        cols.append(nid[inner])
        vals.append(diag[inner])
        return sp.csc_matrix((np.concatenate(vals), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n))

    def fields(psi):
        dpr = (psi[1:, :] - psi[:-1, :]) / dr[:, None]          # (nr-1, nz)
        Bz = 0.5 * (dpr[:, :-1] + dpr[:, 1:]) / rc[:, None]
        dpz = (psi[:, 1:] - psi[:, :-1]) / dz[None, :]          # (nr, nz-1)
        Br = -0.5 * (dpz[:-1, :] + dpz[1:, :]) / rc[:, None]
        return Br, Bz

    has_iron = any(q.material.magnetic for q in scene.rects)
    iron = np.zeros(mat_id.shape, bool)
    for k, q in enumerate(scene.rects):
        if q.material.magnetic:
            iron |= mat_id == k
    nu = nu_field(np.zeros(mat_id.shape))
    psi = np.zeros((nr, nz))
    Bprev = None
    it, conv = 0, True
    for it in range(1, (max_iter if (nonlinear and has_iron) else 1) + 1):
        A = assemble(nu)
        x = spla.spsolve(A, rhs)
        psi = np.zeros((nr, nz))
        psi[inner] = x
        Br, Bz = fields(psi)
        if not (nonlinear and has_iron):
            break
        B = np.hypot(Br, Bz)
        # converged when the flux density in the iron stops moving (relative to its largest value)
        change = 1.0 if Bprev is None else float(np.max(np.abs(B - Bprev)[iron]) / max(B[iron].max(), 1e-12))
        Bprev = B
        if verbose:
            print(f"  iteration {it}: max change of |B| in iron {change:.3g} of max")
        conv = change < tol
        if conv:
            break
        # fixed-point update of the reluctivity, under-relaxed in log space (stable for these
        # open magnetic circuits; saturated spots converge last)
        nu = np.exp((1 - relax) * np.log(nu) + relax * np.log(nu_field(B, nu)))
    Br, Bz = fields(psi)
    return Solution(r=r, z=z, psi=psi, Br=Br, Bz=Bz, nu=nu, mat_id=mat_id, J=J, scene=scene,
                    iterations=it, converged=conv)


# --------------------------------------------------------------------------- closed forms (for checks)
def loop_axis_field(ampere_turns, radius_mm, z_mm):
    """B_z (T) on the axis of a thin circular loop."""
    R, zz = radius_mm * 1e-3, z_mm * 1e-3
    return MU0 * ampere_turns * R ** 2 / (2 * (R ** 2 + zz ** 2) ** 1.5)


def solenoid_axis_field(ampere_turns, r_in_mm, r_out_mm, length_mm, z_mm, n=24):
    """B_z (T) on the axis of a thick air-core solenoid centred on z = 0 (sum over thin shells)."""
    L = length_mm * 1e-3
    zz = z_mm * 1e-3
    tot = 0.0
    for k in range(n):
        R = (r_in_mm + (k + 0.5) * (r_out_mm - r_in_mm) / n) * 1e-3
        a, c = zz + L / 2, zz - L / 2
        tot += MU0 * (ampere_turns / n) / (2 * L) * (a / math.hypot(a, R) - c / math.hypot(c, R))
    return tot


def contact_force(B_tesla, area_mm2):
    """Ideal pull between two flat iron faces carrying flux density B: B^2 A / (2 mu0), N."""
    return B_tesla ** 2 * area_mm2 * 1e-6 / (2 * MU0)
