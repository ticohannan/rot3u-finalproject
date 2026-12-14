"""The study's calculations, each as one function, and `run` that does them all (DD-MAG MP-11).

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import dataclasses
import json
import math
from pathlib import Path

import numpy as np

from . import __version__
from .dynamics import (cylinder_surface_mm2, move_time, peel_accel, release_time, steady_rise, stored_energy,
                       swing, thermal_parameters)
from .fem import SOFT_IRON, Material, Rect, Scene, solve
from .parts import (G, Magnet, build_scene, checker_mass, load_magnets, make_screw, piece_volumes,
                    shoulder_profile)

GRID = {"quick": dict(growth=0.18), "reference": dict(growth=0.10, h_min=0.0125)}


def load_constraints(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def screw_material(c):
    return Material("screw steel", mu_i=float(c["screws"]["mu_i"]))


def screws(c):
    mat = screw_material(c)
    return [make_screw(t, L, h, mat) for t, L, h in c["screws"]["candidates"]]


# --------------------------------------------------------------------------- weight
def weight_table(c):
    """Printed mass of one checker for the wall / infill range, without and with each screw."""
    ck = c["checker"]
    prof, sizes = shoulder_profile(**{k: v for k, v in ck.items() if not k.startswith("_")})
    rows = []
    for wall in ck["walls_mm"]:
        for infill in ck["infill"]:
            rows.append(dict(walls_mm=wall, infill=infill, screw="none",
                             mass_g=checker_mass(prof, ck["density_g_per_mm3"], wall, infill)))
            for s in screws(c):
                rows.append(dict(walls_mm=wall, infill=infill, screw=s.name,
                                 mass_g=checker_mass(prof, ck["density_g_per_mm3"], wall, infill, s)))
    V, _ = piece_volumes(prof, 1.2)
    masses = [r["mass_g"] for r in rows]
    return dict(rows=rows, volume_mm3=V, sizes=sizes, lightest_g=min(masses), heaviest_g=max(masses),
                screw_mass_g={s.name: s.mass for s in screws(c)})


def tip_fit(c):
    """What each screw needs at the tip of the piece, and whether the piece can stay as it is.

    Grub screw: the hole plus the printer's minimum wall must fit on the tip flat.
    Pan head: the head replaces the top of the cone; it must stay inside the socket of the piece
    stacked above (which is `vclr` above the tip and widens downward), so a wide head has to sit lower.
    Either: the screw must not be longer than the solid plastic on the axis."""
    ck = c["checker"]
    _, z = shoulder_profile(**{k: v for k, v in ck.items() if not k.startswith("_")})
    ta = math.tan(math.radians(ck["alpha"]))
    out = []
    for s in screws(c):
        lower = 0.0
        if s.head_d:
            flat = s.head_d
            lower = max(0.0, (s.head_d / 2 + ck["socket_clearance_mm"] - z["roof_r"]) / ta - z["vclr"])
        else:
            flat = max(ck["tip_d"], s.hole_d + 2 * ck["min_wall_mm"])
        out.append(dict(screw=s.name, tip_flat_mm=flat, lower_tip_by_mm=lower,
                        capture_loss_mm=max(0.0, flat / 2 - z["tip_r"]),
                        unchanged_piece=bool(flat <= ck["tip_d"] + 1e-9 and lower == 0.0),
                        total_length_mm=s.total_length, length_ok=bool(s.total_length <= z["solid_axis"] - lower + 1e-9)))
    return out


def requirement(c, weights):
    """Weights (N) of the lightest, the design and the heaviest piece, and the holding force asked
    for: safety factor x the heaviest piece (x 2 for a king)."""
    sf = c["requirement"]["safety_factor"]
    ck = c["checker"]
    prof, _ = shoulder_profile(**{k: v for k, v in ck.items() if not k.startswith("_")})
    dp = ck["design_print"]
    design = checker_mass(prof, ck["density_g_per_mm3"], dp["walls_mm"], dp["infill"], make_screw("M3", 8, "pan"))
    one = weights["heaviest_g"] * 1e-3 * G
    return dict(mass_g=dict(lightest=weights["lightest_g"], design=design, heaviest=weights["heaviest_g"]),
                weight_single_N=[weights["lightest_g"] * 1e-3 * G, one], weight_design_N=design * 1e-3 * G,
                weight_king_N=[2 * weights["lightest_g"] * 1e-3 * G, 2 * one],
                hold_single_N=sf * one, hold_king_N=sf * 2 * one, hold_lower_piece_N=sf * one, safety_factor=sf)


# --------------------------------------------------------------------------- ampere-turns
def ampere_turn_cases(c, magnet: Magnet, volts):
    """Low / nominal / high ampere-turns for a wound magnet whose turns are not known (fill range),
    or the single value when the turns are given."""
    w = magnet.winding
    if w.turns:
        return dict(nominal=w.ampere_turns(volts))
    lo, hi = c["analysis"]["fill_range"]
    f = lambda fill: dataclasses.replace(w, fill=fill).ampere_turns(volts)
    return dict(low=f(lo), nominal=f(w.fill), high=f(hi))


def plate_force(magnet: Magnet, ampere_turns, gap, grid="reference"):
    """Holding force (N) on a thick steel plate covering the whole face: what catalogs quote."""
    od = magnet.shell_od or magnet.pole_d or magnet.core_d
    rects = magnet.rects(ampere_turns) + [Rect("plate", 0, od / 2 + 10, -gap - 6.0, -gap, SOFT_IRON, body="plate")]
    focus = [(magnet.core_d / 2, 0.0)]
    if magnet.shell_od:
        focus += [(magnet.shell_od / 2, 0.0), (magnet.shell_od / 2 - magnet.shell_wall, 0.0)]
    kw = dict(GRID[grid])
    kw["h_min"] = min(kw.get("h_min", 0.03), gap / 4)
    s = solve(Scene(rects=rects, focus=focus, **kw))
    return abs(s.force_on_body("plate"))


def calibrate_to_catalog(magnet: Magnet, rated_force_N, At_start, gap=0.1, grid="quick"):
    """Ampere-turns at which the model gives the catalog holding force on a plate at `gap`."""
    lo, hi = 0.2 * At_start, 1.5 * At_start
    for _ in range(12):
        mid = 0.5 * (lo + hi)
        if plate_force(magnet, mid, gap, grid) > rated_force_N:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


# --------------------------------------------------------------------------- forces
def hold_force(magnet, screw, gap, ampere_turns=None, volts=None, lower=None, pitch=12.0, grid="reference",
               nonlinear=True):
    """Forces (N, up) for one configuration: on the upper screw alone, or with a second checker
    below: on both together and on the lower one."""
    sc = build_scene(magnet, volts or magnet.volts_rated, screw, gap, lower=lower, pitch=pitch,
                     ampere_turns=ampere_turns, **GRID[grid])
    s = solve(sc, nonlinear=nonlinear)
    out = dict(B_screw_max=s.B_max_in("screw1 shank"), converged=s.converged)
    if lower is None:
        out["F"] = s.force_on_body("screw1")
    else:
        out["F_both"] = s.force_on_body(("screw1", "screw2"))
        out["F_lower"] = s.force_on_body("screw2")
        out["gap_between_screws"] = pitch - screw.total_length
    return out


def force_vs_gap(magnet, screw, gaps, ampere_turns, grid="reference"):
    return [hold_force(magnet, screw, g, ampere_turns, grid=grid)["F"] for g in gaps]


def reach(gaps, forces, weight_N):
    """Largest gap at which the pull still exceeds the weight (log-log interpolation), mm."""
    g, F = np.asarray(gaps, float), np.asarray(forces, float)
    if F[0] < weight_N:
        return 0.0
    if F[-1] >= weight_N:
        return float(g[-1])
    k = int(np.argmax(F < weight_N))
    x = np.interp(math.log(weight_N), [math.log(F[k]), math.log(F[k - 1])], [math.log(g[k]), math.log(g[k - 1])])
    return float(math.exp(x))


def residual_force(magnet, screw, gap, coercivity, grid="reference"):
    """Pull (N) that is left with the coil off if the screw stays magnetized: its coercive force
    times its length as a current sheet around it. An upper estimate (fully magnetized screw)."""
    sc = build_scene(magnet, 0.0, screw, gap, ampere_turns=0.0,
                     remanence_At={"screw": coercivity * screw.total_length * 1e-3}, **GRID[grid])
    return solve(sc).force_on_body("screw1")


def inductance(magnet, screw, gap, turns, grid="quick"):
    """Coil inductance (H) with the screw on the pole, from the linear solution."""
    sc = build_scene(magnet, 0.0, screw, gap, ampere_turns=1.0, **GRID[grid])
    s = solve(sc, nonlinear=False)
    return turns ** 2 * s.flux_linkage_per_turn(0)


def swing_table(c, tethers=(5.0, 10.0, 15.0, 20.0, 40.0)):
    """Swing of the hanging magnet + checker for straight moves of 20-200 mm: the worst case over the
    move lengths (the swing left at the stop depends on how the move's duration lines up with the
    pendulum's period)."""
    tz = c["tether"]
    rows = []
    for accel in tz["arm_accel_mm_s2"]:
        for Lmm in tethers:
            length = (Lmm + tz["com_below_tether_mm"]) * 1e-3
            travel = np.arange(0.02, 0.201, 0.01)
            v = tz["arm_speed_mm_s"] * 1e-3
            t, th, om, fac = swing(length, v, accel * 1e-3, travel, t_end=14.0, damping_ratio=tz["damping_ratio"], dt=1e-3)
            x = np.abs(np.sin(th)) * length * 1e3
            after = t[:, None] >= move_time(v, accel * 1e-3, travel)[None, :]
            amp = np.where(after, x, 0.0).max(axis=0)
            last = np.array([(t[(after[:, j]) & (x[:, j] > 1.0)][-1] if ((after[:, j]) & (x[:, j] > 1.0)).any() else 0.0)
                             for j in range(travel.size)])
            settle = np.maximum(0.0, last - move_time(v, accel * 1e-3, travel))
            worst = dict(amp=float(amp.max()), fac=float(fac.max()), settle=float(settle.max()))
            rows.append(dict(accel_mm_s2=accel, tether_mm=Lmm, pendulum_mm=length * 1e3,
                             period_s=2 * math.pi * math.sqrt(length / G), swing_at_stop_mm=worst["amp"],
                             seconds_to_under_1mm=worst["settle"], peak_load_factor=worst["fac"]))
    return rows


# --------------------------------------------------------------------------- the whole study
def run(constraints, grid="reference", progress=print):
    c = constraints
    V, Vsag = c["supply"]["volts"], c["supply"]["volts_sag"]
    g_contact, g_shim = c["requirement"]["contact_gap_mm"], c["requirement"]["shim_gap_mm"]
    mags = load_magnets(c)
    scr = screws(c)
    res = dict(version=__version__, grid=grid, constraints=c["name"], supply=c["supply"])

    progress("weights")
    W = weight_table(c)
    res["weights"] = W
    res["tip_fit"] = tip_fit(c)
    req = requirement(c, W)
    res["requirement"] = req

    progress("coils")
    coils = {}
    for k, m in mags.items():
        w = m.winding
        at = ampere_turn_cases(c, m, V)
        i_free = w.free_air_current()
        coils[k] = dict(note=m.note, mass_g=m.mass, resistance_ohm=w.resistance, turns=w.n_turns,
                        turns_known=bool(w.turns), current_A=w.current(V), power_W=w.power(V),
                        ampere_turns=at, copper_mass_g=w.copper_mass,
                        bare_coil_heating_K_per_s=w.heating_rate(V),
                        free_air_current_A=i_free, free_air_ampere_turns=w.n_turns * i_free,
                        iron_core=bool(m.core_d), volts_rated=m.volts_rated)
    res["coils"] = coils

    progress("catalog check")
    cat = {}
    for k, rated in c.get("catalog", {}).items():
        if k in mags:
            m = mags[k]
            at_r = ampere_turn_cases(c, m, m.volts_rated)["nominal"]
            at_cal = calibrate_to_catalog(m, rated, at_r)
            cat[k] = dict(catalog_N=rated, volts_rated=m.volts_rated, model_ampere_turns=at_r,
                          model_plate_force_N={str(g): plate_force(m, at_r, g, "quick") for g in (0.05, 0.1, 0.2)},
                          ampere_turns_matching_catalog_at_0p1mm=at_cal, scale=min(1.0, at_cal / at_r))
    res["catalog_check"] = cat

    progress("holding forces")
    hold = []
    for k, m in mags.items():
        wound_unknown = not m.winding.turns
        cases = {}
        if wound_unknown:
            at = ampere_turn_cases(c, m, V)
            scale = cat.get(k, {}).get("scale", 1.0)
            cases["nominal"] = at["nominal"]
            cases["low"] = min(at["low"], at["nominal"] * scale) * (Vsag / V)
        else:
            cases["continuous"] = coils[k]["free_air_ampere_turns"]
            cases["full_supply"] = coils[k]["ampere_turns"]["nominal"]
        for s in scr:
            row = dict(magnet=k, screw=s.name, ampere_turns=cases)
            for name, at in cases.items():
                row[f"F_contact_{name}"] = hold_force(m, s, g_contact, at, grid=grid)["F"]
                row[f"F_shim_{name}"] = hold_force(m, s, g_shim, at, grid=grid)["F"]
            lowkey = "low" if wound_unknown else "continuous"
            row["margin_heaviest_low"] = row[f"F_contact_{lowkey}"] / req["weight_single_N"][1]
            row["margin_design_low"] = row[f"F_contact_{lowkey}"] / req["weight_design_N"]
            row["margin_heaviest_low_shim"] = row[f"F_shim_{lowkey}"] / req["weight_single_N"][1]
            row["meets"] = bool(row["margin_heaviest_low"] >= req["safety_factor"])
            hold.append(row)
        progress(f"  {k}")
    res["hold"] = hold

    res["magnets_meeting_single"] = sorted({r["magnet"] for r in hold if r["meets"]})
    gaps = c["analysis"]["gaps_mm"]
    progress("force against gap")
    curves = []
    for k in [m for m in mags if mags[m].core_d and not mags[m].winding.turns]:
        m = mags[k]
        at = ampere_turn_cases(c, m, V)["nominal"]
        for s in [x for x in scr if x.length == 10]:
            F = force_vs_gap(m, s, gaps, at, grid)
            curves.append(dict(magnet=k, screw=s.name, ampere_turns=at, gaps_mm=gaps, F=F,
                               reach_mm=reach(gaps, F, req["weight_single_N"][1])))
    res["force_vs_gap"] = curves

    progress("stack of two")
    stack = []
    mat = screw_material(c)
    pitch = W["sizes"]["pitch"]
    for k in [m for m in mags if mags[m].core_d and not mags[m].winding.turns]:
        m = mags[k]
        at = ampere_turn_cases(c, m, V)["nominal"]
        for thread, head in (("M2", "grub"), ("M3", "grub"), ("M2", "pan"), ("M3", "pan")):
            for total in (6.0, 8.0, 10.0, 11.0, 11.5, 11.9):
                k_head = make_screw(thread, 1, head, mat).head_k
                up = make_screw(thread, total - k_head, head, mat)
                f = hold_force(m, up, g_contact, at, lower=up, pitch=pitch, grid=grid)
                stack.append(dict(magnet=k, screw=f"{thread} {head}", total_length_mm=total,
                                  gap_between_screws_mm=pitch - total, F_both=f["F_both"], F_lower=f["F_lower"],
                                  margin_both=f["F_both"] / req["weight_king_N"][1],
                                  margin_lower=f["F_lower"] / req["weight_single_N"][1],
                                  ok=bool(f["F_both"] >= req["hold_king_N"] and f["F_lower"] >= req["hold_lower_piece_N"]),
                                  lifts_at_all=bool(f["F_both"] >= req["weight_king_N"][1] and f["F_lower"] >= req["weight_single_N"][1])))
        progress(f"  {k}")
    res["stack"] = stack

    progress("release, switching, heating, swing")
    rel, sw, heat = [], [], []
    coer = c["screws"]["coercivity_A_per_m"]
    s_ref = make_screw("M3", 8, "pan", mat)
    for k in [m for m in mags if mags[m].core_d and not mags[m].winding.turns]:
        m = mags[k]
        for sname, Hc in coer.items():
            for s in (make_screw("M2", 10, "grub", mat), s_ref):
                for gname, g in (("bare", g_contact), ("shim", g_shim)):
                    rel.append(dict(magnet=k, screw=s.name, steel=sname, contact=gname,
                                    F_residual=residual_force(m, s, g, Hc, grid)))
        w = m.winding
        L = inductance(m, s_ref, g_shim, w.n_turns)
        i0 = w.current(V)
        F0 = [r for r in hold if r["magnet"] == k and r["screw"] == s_ref.name][0]["F_contact_nominal"]
        ratio = min(0.99, req["weight_single_N"][0] / max(F0, 1e-9))
        sw.append(dict(magnet=k, inductance_H=L, time_constant_ms=1e3 * L / w.resistance, current_A=i0,
                       stored_energy_mJ=1e3 * stored_energy(i0, L),
                       release_ms_diode=1e3 * release_time(i0, w.resistance, L, ratio, 0.7),
                       release_ms_diode_zener=1e3 * release_time(i0, w.resistance, L, ratio, 0.7 + 12.0)))
        od = m.shell_od or 2 * w.r_out
        area = cylinder_surface_mm2(od, m.top)
        C, hA = thermal_parameters(m.mass, area)
        heat.append(dict(magnet=k, power_W=w.power(V), surface_mm2=area, time_constant_s=C / hA,
                         rise_continuous_K=steady_rise(w.power(V), area),
                         rise_duty20_K=steady_rise(w.power(V), area, 0.2),
                         rise_per_10s_pick_K=w.power(V) * 10.0 / C))
    res["release"] = rel
    res["switching"] = sw
    res["heating"] = heat

    res["swing"] = swing_table(c)
    res["peel_rigid_mount_m_s2"] = peel_accel(req["hold_single_N"], 1.0, W["heaviest_g"], 12.0)
    return res


def save(res, out_dir):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    def clean(o):
        if isinstance(o, dict):
            return {k: clean(v) for k, v in o.items()}
        if isinstance(o, (list, tuple)):
            return [clean(v) for v in o]
        if isinstance(o, (np.floating, float)):
            return float(f"{float(o):.6g}")
        if isinstance(o, (np.integer,)):
            return int(o)
        if isinstance(o, np.bool_):
            return bool(o)
        return o

    (out / "results.json").write_text(json.dumps(clean(res), indent=1), encoding="utf-8")
    return out / "results.json"
