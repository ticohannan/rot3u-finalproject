"""Field solver checks (DD-MAG MP-4..MP-6). Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import math

from magpick import fem, parts


def test_air_coil_axis_field_matches_closed_form():
    sc = fem.Scene(focus=[(0, 0), (3, 0)], h_min=0.05, growth=0.08)
    sc.add(fem.Rect("coil", 3.0, 5.0, -5.0, 5.0, fem.AIR, ampere_turns=100.0))
    s = fem.solve(sc)
    for z in (0, 3, 5, 8):
        ref = fem.solenoid_axis_field(100, 3, 5, 10, z)
        assert abs(s.B_axis(z) - ref) < 0.02 * ref, (z, s.B_axis(z), ref)


def _pot(gap, At=170.0):
    sc = fem.Scene(focus=[(4, 0), (8.5, 0), (10, 0), (0, 0)], h_min=min(0.025, gap / 4))
    fe = fem.SOFT_IRON
    sc.add(fem.Rect("core", 0, 4, 0, 13, fe, body="mag"), fem.Rect("back", 0, 10, 13, 15, fe, body="mag"),
           fem.Rect("shell", 8.5, 10, 0, 13, fe, body="mag"), fem.Rect("coil", 4.5, 8.2, 1.0, 12.5, fem.AIR, At),
           fem.Rect("plate", 0, 20, -gap - 6, -gap, fe, body="plate"))
    return sc


def test_closed_magnet_force_is_below_the_ideal_circuit_and_near_it():
    # ideal circuit: no leakage, no iron reluctance: F = Phi^2/(2 mu0) (1/Ac + 1/Ao)
    g = 0.2
    s = fem.solve(_pot(g))
    F = abs(s.force_on_body("plate"))
    Ac, Ao = math.pi * 4 ** 2 * 1e-6, math.pi * (10 ** 2 - 8.5 ** 2) * 1e-6
    phi = 170 / (g * 1e-3 / (fem.MU0 * Ac) + g * 1e-3 / (fem.MU0 * Ao))
    ideal = phi ** 2 / (2 * fem.MU0) * (1 / Ac + 1 / Ao)
    assert 0.8 * ideal < F < 1.02 * ideal, (F, ideal)


def test_saturation_iteration_converges_to_the_same_force():
    a = fem.solve(_pot(0.05), relax=1.0)
    b = fem.solve(_pot(0.05), relax=0.5)
    assert a.converged and b.converged
    Fa, Fb = abs(a.force_on_body("plate")), abs(b.force_on_body("plate"))
    assert abs(Fa - Fb) < 0.01 * Fa
    assert a.B_mean_in("core") < 1.9 and a.B_max_in("core") < 2.6      # saturated iron, not a runaway


def test_maxwell_stress_force_matches_energy_method():
    mg = parts.Magnet("pot", parts.Winding(4.6, 8.3, 11.0, 22.7), coil_z0=1.0, core_d=8.0, core_len=13.0,
                      back_t=2.0, back_d=20.0, shell_od=20.0, shell_wall=1.5)
    scr = parts.make_screw("M3", 8, "pan")

    def run(gap):
        s = fem.solve(parts.build_scene(mg, 5.6, scr, gap, growth=0.10, h_min=0.0125), nonlinear=False)
        return s.coenergy_linear(), s.force_on_body("screw1")

    d = 0.01
    (wp, _), (wm, _), (_, F) = run(0.3 + d), run(0.3 - d), run(0.3)
    Fe = -(wp - wm) / (2 * d * 1e-3)
    assert abs(F - Fe) < 0.02 * abs(Fe), (F, Fe)


def test_force_grows_with_ampere_turns_squared_when_unsaturated():
    mg = parts.Magnet("rod", parts.Winding(2.9, 5.6, 10.5, 70.0), coil_z0=1.2, core_d=4.5, core_len=13.0)
    scr = parts.make_screw("M2", 10, "grub")
    f1 = fem.solve(parts.build_scene(mg, 5, scr, 0.1, ampere_turns=20)).force_on_body("screw1")
    f2 = fem.solve(parts.build_scene(mg, 5, scr, 0.1, ampere_turns=40)).force_on_body("screw1")
    assert abs(f2 / f1 - 4.0) < 0.05


def test_force_box_must_run_through_air():
    s = fem.solve(_pot(0.2))
    try:
        s.force_z_box(25, -3.0, 5.0)           # top surface inside the magnet
    except ValueError:
        return
    raise AssertionError("a force box through iron was accepted")
