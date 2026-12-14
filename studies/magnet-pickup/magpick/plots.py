"""Plots used by the notebooks. Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import numpy as np


def field_map(sol, ax, r_max=14.0, z_lo=-16.0, z_hi=18.0, b_max=None, lines=24):
    """|B| as color and flux lines (contours of the flux function) in the r-z half-plane, mirrored."""
    r, z = sol.r * 1e3, sol.z * 1e3
    ir = r <= r_max
    iz = (z >= z_lo) & (z <= z_hi)
    B = sol.Bmag[np.ix_(ir[:-1] & ir[1:], iz[:-1] & iz[1:])]
    rr, zz = r[ir], z[iz]
    vmax = b_max or float(np.percentile(B, 99.5))
    for sgn in (1, -1):
        pc = ax.pcolormesh(sgn * rr, zz, B.T, vmin=0, vmax=vmax, cmap="viridis", shading="flat")
        psi = sol.psi[np.ix_(ir, iz)]
        lv = np.linspace(psi.min(), psi.max(), lines + 2)[1:-1]
        ax.contour(sgn * rr, zz, psi.T, levels=lv, colors="w", linewidths=0.5, alpha=0.7)
        for q in sol.scene.rects:
            if q.r0 > r_max:
                continue
            x0, x1 = sgn * q.r0, sgn * min(q.r1, r_max)
            style = dict(color="#ffb000" if q.ampere_turns else "k", lw=0.8)
            ax.plot([x0, x1, x1, x0, x0], [q.z0, q.z0, q.z1, q.z1, q.z0], **style)
    ax.set_aspect("equal")
    ax.set_xlabel("r, mm")
    ax.set_ylabel("z, mm")
    return pc
