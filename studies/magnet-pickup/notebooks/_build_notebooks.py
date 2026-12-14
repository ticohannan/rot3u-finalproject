"""Build the notebooks from the cell lists below:  python notebooks/_build_notebooks.py [--run]

--run also executes them (needs nbclient and ipykernel) so they are saved with their outputs.
Edit this file, not the .ipynb files.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import sys
from pathlib import Path

import nbformat as nbf

HERE = Path(__file__).resolve().parent

SETUP = '''# Setup: find the package next to this notebook (no install needed), load the constraints.
import sys, json, math, time
from pathlib import Path
ROOT = Path.cwd() if (Path.cwd() / "magpick").exists() else Path.cwd().parent
sys.path.insert(0, str(ROOT))
import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
plt.rcParams["figure.dpi"] = 80
from magpick import study, parts, fem, dynamics, plots, __version__
print("magpick", __version__)

QUICK = True     # True: coarse grid, a subset of cases (a minute or two). False: the full study grid.
GRID = "quick" if QUICK else "reference"
c = study.load_constraints(ROOT / "constraints" / "checkers_magnet.json")
# ---- the values most worth changing (they override the constraints file for this notebook) ----
c["supply"]["volts"] = 5.6            # V on the servo rail
c["requirement"]["safety_factor"] = 3.0
c["screws"]["mu_i"] = 150             # relative permeability assumed for the screw steel
V = c["supply"]["volts"]
mags = parts.load_magnets(c)
mat = study.screw_material(c)'''

NB = {}

NB["01_weight_and_coils"] = [
    ("md", """# 01 — Checker weight, screws, and what a coil can do

Picking up a stackable checker (S40) by a steel screw in its tip, with a small electromagnet hung under
Sir Pinch-a-lot's gripper. This notebook answers three things without any field simulation:

1. how much a checker weighs, and so how much pull is needed;
2. which screws fit the tip of the piece;
3. how many **ampere-turns** each candidate coil can make from the 5.6 V rail, and how hot it gets.

Everything comes from `constraints/checkers_magnet.json`; entries marked ESTIMATE there are not measured."""),
    ("code", SETUP),
    ("md", """## Weight of one checker

The printed mass is the outer shell (walls) printed solid plus the inside at the infill fraction, plus
the screw (minus the plastic it replaces)."""),
    ("code", '''W = study.weight_table(c)
df = pd.DataFrame(W["rows"]).pivot_table(index=["walls_mm", "infill"], columns="screw", values="mass_g")
print(f"solid volume {W['volume_mm3']:.0f} mm^3 (stackable-pieces study: 5659.5 with the chamfers)")
df[["none", "M2x6 grub", "M2x8 pan", "M3x10 grub", "M3x8 pan"]].round(2)'''),
    ("code", '''req = study.requirement(c, W)
m = req["mass_g"]
print(f"one checker: {m['lightest']:.1f} g to {m['heaviest']:.1f} g   (design print {m['design']:.1f} g)   king: twice that")
print(f"weight: {1e3*req['weight_single_N'][0]:.0f} to {1e3*req['weight_single_N'][1]:.0f} mN")
print(f"holding force asked for ({req['safety_factor']:.0f} x heaviest): {req['hold_single_N']:.2f} N single, {req['hold_king_N']:.2f} N king")'''),
    ("md", """## Screws at the tip

The S40 tip is a Ø4 mm flat and the socket of the piece stacked above sits 0.5 mm over it. A grub
(headless) screw needs its hole plus 0.8 mm of wall on the flat; a pan head replaces the top of the cone
and must stay clear of the socket above, so a wide head has to sit lower. `capture_loss_mm` is how much
the self-centering range of the stack shrinks when the tip flat grows. The longest screw that stays
inside the plastic is 11.5 mm."""),
    ("code", '''tf = pd.DataFrame(study.tip_fit(c))
tf["mass_g"] = tf["screw"].map(W["screw_mass_g"])
tf.round(2)'''),
    ("md", """## Ampere-turns: the one number that matters for a coil

The field a coil makes is set by current x turns. For a coil of resistance R wound in a window with
copper area A_cu and mean turn length l:

    ampere-turns = sqrt( P * A_cu / (rho * l) ),   P = V^2 / R

so for a given size it depends only on the power, not on the wire gauge. A voice coil has almost no
copper (tens of milligrams), so it can carry only a few ampere-turns before it overheats; a relay coil
or a holding magnet has grams of copper."""),
    ("code", '''rows = []
for k, mg in mags.items():
    w = mg.winding
    at = study.ampere_turn_cases(c, mg, V)
    rows.append(dict(magnet=k, mass_g=mg.mass, ohm=w.resistance, turns=round(w.n_turns), turns_known=bool(w.turns),
                     mA=1e3*w.current(V), W=w.power(V), ampere_turns=at["nominal"],
                     copper_g=w.copper_mass, heating_K_per_s=w.heating_rate(V),
                     bare_coil_long_term_At=w.n_turns*w.free_air_current()))
coils = pd.DataFrame(rows).set_index("magnet")
coils.round(2)'''),
    ("md", """`heating_K_per_s` is how fast the copper alone heats at 5.6 V with no cooling: the earbud coil gains
about 180 K every second and the speaker coil about 75 K, so they cannot be connected to the rail at all.
`bare_coil_long_term_At` is what the coil can carry for long in still air (80 K rise).

## Why an air-core voice coil cannot lift the screw (hand calculation)

On the axis of a thin loop, B = mu0 * At / (2 R). A steel rod standing in that field is magnetized to
about mu_app * B (mu_app is 10-20 for a rod 4-5 diameters long), and the pull on it comes to about

    F = mu_app * A * B_top^2 / (2 mu0)

with A the rod's cross-section and B_top the field at its top end (the far end sees almost none)."""),
    ("code", '''w = mags["earbud_coil"].winding
At = w.n_turns * w.free_air_current()
R = 0.5 * (w.r_in + w.r_out)
B0 = fem.loop_axis_field(At, R, 0.0)
A = math.pi / 4 * 2.68**2 * 1e-6                 # M3 rod, m^2
mu_app = 15
F = mu_app * A * B0**2 / (2 * fem.MU0)
print(f"{At:.1f} ampere-turns -> B = {1e3*B0:.2f} mT at the centre; pull about {1e3*F:.3f} mN")
print(f"needed: {1e3*req['weight_single_N'][0]:.0f} mN just to equal the lightest piece's weight")'''),
    ("md", """The field simulation in notebook 02 gives 0.03 mN for the same case: about a thousand times
too little. Slipping the coil over an iron pin helps a hundredfold and is still about a hundred times short
at a current the coil survives."""),
]

NB["02_field_and_forces"] = [
    ("md", """# 02 — Field simulation: holding force, reach, stack of two, release

`magpick.fem` solves the magnetic field of bodies of revolution (coil, core, shell, screws) on a graded
grid in the r-z half-plane, with iron saturation, and gets the force on a body from the Maxwell stress on
a surface around it (`docs/method.md`). This notebook checks the solver, then uses it."""),
    ("code", SETUP),
    ("md", """## Checks of the solver

1. Field on the axis of an air-core coil against the closed form.
2. Force from the Maxwell stress against the change of stored energy with the gap (linear iron).
3. A holding magnet on a thick plate against the catalog holding force."""),
    ("code", '''sc = fem.Scene(focus=[(0, 0), (3, 0)], h_min=0.05, growth=0.08)
sc.add(fem.Rect("coil", 3.0, 5.0, -5.0, 5.0, fem.AIR, ampere_turns=100.0))
s = fem.solve(sc)
for z in (0, 3, 5, 8, 15):
    print(f"z = {z:2d} mm: solver {1e3*s.B_axis(z):6.3f} mT   closed form {1e3*fem.solenoid_axis_field(100, 3, 5, 10, z):6.3f} mT")'''),
    ("code", '''mg, scr = mags["P20_15_5V"], parts.make_screw("M3", 10, "grub", mat)
def energy_and_force(gap):
    s = fem.solve(parts.build_scene(mg, V, scr, gap, growth=0.10, h_min=0.0125), nonlinear=False)
    return s.coenergy_linear(), s.force_on_body("screw1")
for gap in (0.1, 0.5):
    d = 0.01
    (Wp, _), (Wm, _), (_, F) = energy_and_force(gap + d), energy_and_force(gap - d), energy_and_force(gap)
    print(f"gap {gap} mm: Maxwell stress {1e3*F:7.2f} mN   energy method {-1e3*(Wp - Wm)/(2*d*1e-3):7.2f} mN")'''),
    ("code", '''for k, rated in c["catalog"].items():
    if k.startswith("_"): continue
    mg = mags[k]
    at = study.ampere_turn_cases(c, mg, mg.volts_rated)["nominal"]
    f = {g: study.plate_force(mg, at, g, "quick") for g in (0.05, 0.1, 0.2)}
    print(f"{k}: catalog {rated} N at {mg.volts_rated} V; model with {at:.0f} At: " + ", ".join(f"{g} mm: {v:.1f} N" for g, v in f.items()))'''),
    ("md", """The model gives the catalog force at an effective gap of 0.15-0.2 mm, or with fewer ampere-turns
than the coil-fill estimate. Both readings are kept: **nominal** uses the estimate, **low** uses the
ampere-turns that reproduce the catalog force at 0.1 mm (or a low coil fill), at the sagged supply.

## What the field looks like

Color is |B|, white lines are flux lines, the coil is outlined in orange. Left: the open relay core:
the flux has to return through air, so little of it goes through the screw. Right: the pot-type holding
magnet: the shell brings the return pole next to the screw."""),
    ("code", '''scr = parts.make_screw("M3", 8, "pan", mat)
fig, axs = plt.subplots(1, 2, figsize=(11, 6))
for ax, k in zip(axs, ("relay_coil_core", "P20_15_5V")):
    s = fem.solve(parts.build_scene(mags[k], V, scr, 0.05, growth=0.10, h_min=0.0125))
    pc = plots.field_map(s, ax, b_max=1.2)
    ax.set_title(f"{k}\\npull {1e3*s.force_on_body('screw1'):.0f} mN, B in the screw up to {s.B_max_in('screw1 shank'):.2f} T", fontsize=10)
fig.colorbar(pc, ax=axs, label="|B|, T", shrink=0.7)
plt.show()'''),
    ("md", """## Holding force on one checker

Pull with the pole on the screw (0.05 mm for plating and roughness) and with a tape shim (0.15 mm).
`margin` = low-case pull at contact / weight of the heaviest piece. With `QUICK = True` only four screws
are run; the full table is in `results/reference/report.md`."""),
    ("code", '''W = study.weight_table(c); req = study.requirement(c, W)
gc, gs = c["requirement"]["contact_gap_mm"], c["requirement"]["shim_gap_mm"]
screws = [s for s in study.screws(c) if (not QUICK or s.name in ("M2x10 grub", "M3x10 grub", "M2x8 pan", "M3x8 pan"))]
cat = {k: study.calibrate_to_catalog(mags[k], v, study.ampere_turn_cases(c, mags[k], mags[k].volts_rated)["nominal"])
          / study.ampere_turn_cases(c, mags[k], mags[k].volts_rated)["nominal"]
       for k, v in c["catalog"].items() if not k.startswith("_")}
rows = []
t0 = time.time()
for k, mg in mags.items():
    if mg.winding.turns:      # voice coils: the current they survive
        cases = {"low": mg.winding.n_turns * mg.winding.free_air_current(), "nominal": mg.winding.ampere_turns(V)}
    else:
        at = study.ampere_turn_cases(c, mg, V)
        cases = {"low": min(at["low"], at["nominal"] * min(1.0, cat.get(k, 1.0))) * c["supply"]["volts_sag"] / V,
                 "nominal": at["nominal"]}
    for s in screws:
        f = {n: study.hold_force(mg, s, gc, a, grid=GRID)["F"] for n, a in cases.items()}
        fs = study.hold_force(mg, s, gs, cases["nominal"], grid=GRID)["F"]
        rows.append(dict(magnet=k, screw=s.name, At_low=cases["low"], At_nominal=cases["nominal"],
                         contact_mN=1e3*f["nominal"], shim_mN=1e3*fs, low_contact_mN=1e3*f["low"],
                         margin=f["low"]/req["weight_single_N"][1]))
hold = pd.DataFrame(rows)
print(f"{time.time()-t0:.0f} s. Voice coils: 'nominal' is the full 5.6 V, which burns them out; 'low' is what they survive.")
hold.pivot_table(index="magnet", columns="screw", values=["low_contact_mN", "contact_mN"], sort=False).round(1)'''),
    ("code", '''piv = hold.pivot_table(index="magnet", columns="screw", values="margin", sort=False)
print(f"margin = low-case pull / weight of the heaviest piece ({1e3*req['weight_single_N'][1]:.0f} mN); asked for: {req['safety_factor']:.0f}")
piv.round(2)'''),
    ("md", """## Pull against gap, and reach

How fast the pull falls off as the magnet lifts off the screw, and the gap at which it still equals the
weight (how close the magnet must come before the piece jumps to it)."""),
    ("code", '''gaps = [0.05, 0.1, 0.2, 0.5, 1.0, 2.0] if QUICK else c["analysis"]["gaps_mm"]
fig, axs = plt.subplots(1, 3, figsize=(13, 4), sharey=True)
for ax, k in zip(axs, ("relay_coil_framed", "mini_P10_10_6V", "P20_15_5V")):
    at = study.ampere_turn_cases(c, mags[k], V)["nominal"]
    for name in (("M2", 10, "grub"), ("M3", 10, "grub"), ("M3", 8, "pan")):
        s = parts.make_screw(*name, mat)
        F = study.force_vs_gap(mags[k], s, gaps, at, GRID)
        ax.loglog(gaps, F, marker="o", ms=3, label=f"{s.name} (reach {study.reach(gaps, F, req['weight_single_N'][1]):.2f} mm)")
    ax.axhline(req["weight_single_N"][1], color="0.3", ls=":"); ax.axhline(req["hold_single_N"], color="0.3", ls="--")
    ax.set_title(k); ax.set_xlabel("gap, mm"); ax.grid(True, which="both", alpha=0.25); ax.legend(fontsize=8)
axs[0].set_ylabel("pull, N"); plt.show()'''),
    ("md", """## Does the answer depend on the screw steel?

The permeability of a cold-headed screw is not known. The screw is a short rod in an open magnetic
circuit, so its shape limits the flux as much as its permeability does: the pull changes by about
15 % either way between 100 and 300, and by a factor of two between 50 and 1000."""),
    ("code", '''mg = mags["P20_15_5V"]; at = study.ampere_turn_cases(c, mg, V)["nominal"]
for mu in (50, 100, 150, 300, 500, 1000):
    s = parts.make_screw("M3", 10, "grub", fem.Material("screw", mu_i=mu))
    print(f"mu_i = {mu:5d}: pull {1e3*study.hold_force(mg, s, gc, at, grid=GRID)['F']:6.0f} mN")'''),
    ("md", """## Stack of two (king) lifted by the top screw

Each piece has the same screw, flush with its tip. The lower piece hangs only on the pull between the
bottom of the upper screw and the top of the lower one, across the gap `12 mm - screw length`. That gap
is the tunable dimension."""),
    ("code", '''pitch = W["sizes"]["pitch"]
totals = (8.0, 10.0, 11.0, 11.5, 11.8, 11.9) if not QUICK else (10.0, 11.5, 11.9)
fig, axs = plt.subplots(1, 2, figsize=(12, 4))
rows = []
for k in ("mini_P10_10_6V", "P20_15_5V"):
    at = study.ampere_turn_cases(c, mags[k], V)["nominal"]
    for thread, head in (("M3", "grub"), ("M3", "pan")):
        kh = parts.make_screw(thread, 1, head, mat).head_k
        res = [study.hold_force(mags[k], parts.make_screw(thread, t - kh, head, mat), gc, at,
                                lower=parts.make_screw(thread, t - kh, head, mat), pitch=pitch, grid=GRID) for t in totals]
        axs[0].semilogy([pitch - t for t in totals], [r["F_lower"] for r in res], marker="o", label=f"{k}, {thread} {head}")
        axs[1].plot([pitch - t for t in totals], [r["F_both"] for r in res], marker="o", label=f"{k}, {thread} {head}")
        rows += [dict(magnet=k, screw=f"{thread} {head}", steel_length_mm=t, gap_mm=pitch - t, lower_mN=1e3*r["F_lower"],
                      both_mN=1e3*r["F_both"], margin_lower=r["F_lower"]/req["weight_single_N"][1]) for t, r in zip(totals, res)]
for ax, (lim, ttl) in zip(axs, ((req["weight_single_N"][1], "pull on the lower piece, N"), (req["weight_king_N"][1], "pull on both, N"))):
    ax.axhline(lim, color="0.3", ls=":"); ax.axhline(3 * lim, color="0.3", ls="--")
    ax.set_xlabel("gap between the two screws, mm"); ax.set_title(ttl); ax.grid(True, which="both", alpha=0.25)
axs[0].legend(fontsize=8); plt.show()
pd.DataFrame(rows).round(2)'''),
    ("md", """The lower piece only comes up when the two screws are within about 0.1 mm of touching: the steel
has to run the full 12 mm from tip to tip. At 0.5 mm the pull is below the weight, at 1 mm far below.

## Release: will the piece stay stuck when the coil is off?

A magnetized screw keeps pulling. The estimate replaces the screw's remanence by a current sheet of
(coercive force x length) around it, the coil off. Soft zinc-plated machine screws let go; hardened
alloy-steel grub screws can hold a good part of a light piece's weight unless a tape shim is added."""),
    ("code", '''mg = mags["P20_15_5V"]
for steel, Hc in c["screws"]["coercivity_A_per_m"].items():
    for s in (parts.make_screw("M2", 10, "grub", mat), parts.make_screw("M3", 8, "pan", mat)):
        f = [study.residual_force(mg, s, g, Hc, GRID) for g in (gc, gs)]
        print(f"{steel:55s} {s.name:11s} bare {1e3*f[0]:5.2f} mN   with shim {1e3*f[1]:5.2f} mN")
print(f"lightest piece: {1e3*req['weight_single_N'][0]:.0f} mN")'''),
]

NB["03_tether_heat_and_drive"] = [
    ("md", """# 03 — Tether swing, heating, and switching the coil

Lumped models (`magpick.dynamics`): a pendulum under a moving gripper, one thermal mass in still air,
and an R-L circuit with a flyback diode. The arm's acceleration, the damping and the cooling are
estimates; change them in the first cell."""),
    ("code", SETUP + '''
c["tether"]["arm_accel_mm_s2"] = [500.0, 1500.0]   # gentle and abrupt start/stop of a move at the grasp point
c["tether"]["damping_ratio"] = 0.02'''),
    ("md", """## Swing of a magnet on a tether

The magnet and checker hang as a pendulum. Each start and stop of a move kicks it by about
`a * L / g`; the kicks can add up, and thread in air damps slowly."""),
    ("code", '''tz = c["tether"]
L = (tz["length_mm"] + tz["com_below_tether_mm"]) * 1e-3
fig, ax = plt.subplots(figsize=(10, 3.5))
for accel in tz["arm_accel_mm_s2"]:
    t, th, om, fac = dynamics.swing(L, tz["arm_speed_mm_s"]*1e-3, accel*1e-3, np.array([0.10]), t_end=6.0,
                                    damping_ratio=tz["damping_ratio"])
    ax.plot(t, np.sin(th[:, 0]) * L * 1e3, label=f"{accel/1000:g} m/s^2 (peak load {fac.max():.2f} x weight)")
ax.set_xlabel("time, s"); ax.set_ylabel("sideways swing of the checker, mm"); ax.set_title("100 mm move, 15 mm tether")
ax.grid(alpha=0.3); ax.legend(); plt.show()
pd.DataFrame(study.swing_table(c)).round(2)'''),
    ("md", """The pull along the tether never exceeds about 1.1 x the weight, so swing does not threaten the
hold. What it threatens is **placement**: several millimeters of swing at the stop, taking seconds to
die, against a stack that self-centers only within 2.5-5 mm. A tether needs a pause before release, a
soft stop, or the piece touched down before the magnet is switched off. A short sliding plunger
(vertical play, no sideways play) keeps the tolerance for height error without the swing.

If the magnet is mounted rigidly instead, a sideways jerk can tip the piece off the small contact:"""),
    ("code", '''W = study.weight_table(c); req = study.requirement(c, W)
for F in (req["hold_single_N"], 0.5, 0.8):
    for rc, name in ((0.87, "M2 grub"), (2.0, "M2 pan head"), (2.8, "M3 pan head")):
        print(f"hold {F:.2f} N on {name:12s}: tips off above {dynamics.peel_accel(F, rc, W['heaviest_g'], 12.0):5.1f} m/s^2 sideways")'''),
    ("md", """## Heating

One thermal mass, cooled by still air on its own surface (h = 12 W/m^2 K, an assumption). PLA softens
near 55-60 C, so a rise of more than about 30 K at the pole face is too much."""),
    ("code", '''fig, ax = plt.subplots(figsize=(10, 3.8))
rows = []
for k in ("relay_coil_framed", "mini_P10_10_6V", "mini_P10_10_12V", "P20_15_5V"):
    mg = mags[k]; w = mg.winding
    area = dynamics.cylinder_surface_mm2(mg.shell_od or 2 * w.r_out, mg.top)
    t, T = dynamics.temperature_rise(w.power(V), mg.mass, area, on_s=10.0, period_s=50.0, t_end=1800.0)
    ax.plot(t / 60, T, label=f"{k} ({w.power(V):.2f} W)")
    rows.append(dict(magnet=k, W=w.power(V), left_on_K=dynamics.steady_rise(w.power(V), area),
                     on_10s_every_50s_K=dynamics.steady_rise(w.power(V), area, 0.2)))
ax.axhline(30, color="0.3", ls="--"); ax.set_xlabel("minutes"); ax.set_ylabel("temperature rise, K")
ax.set_title("on 10 s out of every 50 s"); ax.grid(alpha=0.3); ax.legend(fontsize=8); plt.show()
pd.DataFrame(rows).round(1)'''),
    ("md", """## Switching the coil

Inductance from the field solution; current rise and decay with a flyback diode; the time for the pull
to fall below the piece's weight; the energy the diode has to absorb."""),
    ("code", '''scr = parts.make_screw("M3", 8, "pan", mat)
fig, ax = plt.subplots(figsize=(10, 3.5))
t = np.linspace(0, 0.02, 400)
for k in ("relay_coil_framed", "mini_P10_10_6V", "P20_15_5V"):
    w = mags[k].winding
    Lh = study.inductance(mags[k], scr, 0.05, w.n_turns)
    i0 = w.current(V)
    i = np.where(t < 0.01, dynamics.turn_on(t, V, w.resistance, Lh), dynamics.turn_off(t - 0.01, i0, w.resistance, Lh))
    ax.plot(1e3 * t, 1e3 * i, label=f"{k}: {1e3*Lh:.0f} mH, L/R {1e3*Lh/w.resistance:.1f} ms, {1e3*dynamics.stored_energy(i0, Lh):.2f} mJ")
ax.set_xlabel("ms (switched on at 0, off at 10)"); ax.set_ylabel("coil current, mA"); ax.grid(alpha=0.3); ax.legend(fontsize=8); plt.show()'''),
    ("md", """The coil settles in a few milliseconds either way, and the stored energy is a millijoule or two:
a small signal diode (1N4148) or a 1N400x across the coil is enough.

**Why not partial power from the servo board:** all PCA9685 channels share the 50 Hz servo frequency. At
50 Hz (20 ms period) a coil with L/R of 1-3 ms follows the pulses completely, so the pull would drop to
zero in every cycle. Use a spare channel only fully on or fully off. Wiring and a test sketch are in
`docs/build-and-drive.md`."""),
]


def build(run=False):
    for name, cells in NB.items():
        nb = nbf.v4.new_notebook()
        nb.metadata["kernelspec"] = {"display_name": "Python 3", "language": "python", "name": "python3"}
        nb.cells = [nbf.v4.new_markdown_cell(src) if kind == "md" else nbf.v4.new_code_cell(src) for kind, src in cells]
        path = HERE / f"{name}.ipynb"
        if run:
            from nbclient import NotebookClient
            NotebookClient(nb, timeout=1800, kernel_name="python3", resources={"metadata": {"path": str(HERE)}}).execute()
        nbf.write(nb, path)
        print("wrote", path.name)


if __name__ == "__main__":
    build("--run" in sys.argv)
