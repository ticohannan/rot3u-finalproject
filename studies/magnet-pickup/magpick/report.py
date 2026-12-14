"""Write report.md and its figures from a results dictionary; compare two result files (DD-MAG MP-11).

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

from pathlib import Path

G = 9.81


def _mn(x):
    return f"{1e3 * x:.3g}"


def _table(head, rows):
    out = ["| " + " | ".join(head) + " |", "| " + " | ".join("---" for _ in head) + " |"]
    out += ["| " + " | ".join(str(c) for c in r) + " |" for r in rows]
    return "\n".join(out)


def markdown(res):
    req, W = res["requirement"], res["weights"]
    L = []
    L.append("# Magnet pick-up of stackable checkers: results\n")
    L.append(f"`magpick` {res['version']}, grid `{res['grid']}`, constraints `{res['constraints']}`, "
             f"supply {res['supply']['volts']} V (checked down to {res['supply']['volts_sag']} V). "
             "Forces are computed, not measured; values that rest on estimated dimensions are marked in the "
             "constraints file.\n")

    L.append("## 1. Weight of a checker\n")
    m = req["mass_g"]
    L.append(f"S40 solid volume {W['volume_mm3']:.0f} mm^3. Printed mass with a screw: "
             f"**{m['lightest']:.1f} g** (2 walls, 15 % infill, M2x6 grub) to **{m['heaviest']:.1f} g** (solid, M3x8 pan); "
             f"design print (3 walls, 30 %, M3x8 pan) {m['design']:.1f} g. A king is twice that.\n")
    rows = [(r["walls_mm"], f"{100 * r['infill']:.0f} %", r["screw"], f"{r['mass_g']:.2f}") for r in W["rows"]
            if r["screw"] in ("none", "M2x8 pan", "M3x8 pan")]
    L.append(_table(["walls, mm", "infill", "screw", "mass, g"], rows) + "\n")
    L.append(f"Holding force asked for: {req['safety_factor']:.0f} x the heaviest piece = "
             f"**{req['hold_single_N']:.2f} N** for one checker, **{req['hold_king_N']:.2f} N** for a king "
             f"(and {req['hold_lower_piece_N']:.2f} N on the lower piece of a king).\n")

    L.append("## 2. Screws at the tip\n")
    rows = [(t["screw"], f"{W['screw_mass_g'][t['screw']]:.2f}", f"{t['tip_flat_mm']:.1f}", f"{t['lower_tip_by_mm']:.1f}",
             f"{t['capture_loss_mm']:.1f}", "yes" if t["unchanged_piece"] else "no", "yes" if t["length_ok"] else "no")
            for t in res["tip_fit"]]
    L.append(_table(["screw", "mass, g", "tip flat, mm", "lower the tip by, mm", "capture lost, mm",
                     "piece unchanged", "length fits"], rows) + "\n")

    L.append("## 3. Coils\n")
    rows = []
    for k, c in res["coils"].items():
        at = c["ampere_turns"]
        rows.append((k, f"{c['mass_g']:g}", f"{c['resistance_ohm']:g}", f"{c['turns']:.0f}" + ("" if c["turns_known"] else " (est.)"),
                     f"{1e3 * c['current_A']:.0f}", f"{c['power_W']:.2f}", f"{at['nominal']:.0f}",
                     f"{c['bare_coil_heating_K_per_s']:.1f}", f"{c['free_air_ampere_turns']:.0f}"))
    L.append(_table(["magnet", "mass, g", "ohm", "turns", f"mA at {res['supply']['volts']} V", "W", "ampere-turns",
                     "copper heating, K/s", "ampere-turns a bare coil can carry for long"], rows) + "\n")

    if res.get("catalog_check"):
        L.append("### Check against catalog holding forces\n")
        rows = [(k, f"{v['catalog_N']:.1f}", f"{v['model_ampere_turns']:.0f}",
                 ", ".join(f"{g} mm: {f:.1f}" for g, f in v["model_plate_force_N"].items()),
                 f"{v['ampere_turns_matching_catalog_at_0p1mm']:.0f}", f"{v['scale']:.2f}")
                for k, v in res["catalog_check"].items()]
        L.append(_table(["magnet", "catalog, N", "model ampere-turns", "model force on a plate, N",
                         "ampere-turns that give the catalog force at 0.1 mm", "scale used for the low case"], rows) + "\n")

    L.append("## 4. Holding force on one checker\n")
    L.append("Pole on the screw (0.05 mm gap) and with a tape shim (0.15 mm). Wound magnets: nominal ampere-turns "
             "at the supply voltage, and a low case (lower coil fill or the catalog-matched ampere-turns, at the "
             "sagged voltage). Voice coils: the current a bare coil carries for long, and the full supply "
             "(which burns the coil out within seconds). Margin = low-case force at contact / weight.\n")
    rows = []
    for h in res["hold"]:
        if "F_contact_nominal" in h:
            rows.append((h["magnet"], h["screw"], _mn(h["F_contact_nominal"]), _mn(h["F_shim_nominal"]),
                         _mn(h["F_contact_low"]), _mn(h["F_shim_low"]), f"{h['margin_heaviest_low']:.1f}",
                         f"{h['margin_design_low']:.1f}", "yes" if h["meets"] else "no"))
        else:
            rows.append((h["magnet"], h["screw"], _mn(h["F_contact_full_supply"]) + " (burns)", "",
                         _mn(h["F_contact_continuous"]), _mn(h["F_shim_continuous"]), f"{h['margin_heaviest_low']:.3f}",
                         f"{h['margin_design_low']:.3f}", "no"))
    L.append(_table(["magnet", "screw", "contact, mN", "shim, mN", "low: contact, mN", "low: shim, mN",
                     "margin, heaviest", "margin, design print", f"meets {req['safety_factor']:.0f}x"], rows) + "\n")

    L.append("## 5. Reach\n")
    rows = [(c["magnet"], c["screw"], f"{c['reach_mm']:.2f}") for c in res["force_vs_gap"]]
    L.append("Largest gap at which the pull still equals the weight of the heaviest piece (nominal ampere-turns).\n")
    L.append(_table(["magnet", "screw", "reach, mm"], rows) + "\n")

    L.append("## 6. Stack of two (king) lifted by the top screw\n")
    L.append("Both pieces carry the same screw, top flush with the tip; pole on the upper screw (0.05 mm). The lower "
             "piece hangs on the pull between the two screws, so the gap between them decides. Margins are against "
             "the heaviest pieces.\n")
    rows = [(s["magnet"], s["screw"], f"{s['total_length_mm']:.1f}", f"{s['gap_between_screws_mm']:.2f}", _mn(s["F_both"]),
             _mn(s["F_lower"]), f"{s['margin_both']:.1f}", f"{s['margin_lower']:.2f}",
             "yes" if s["ok"] else ("lifts, no margin" if s["lifts_at_all"] else "no")) for s in res["stack"]
            if s["magnet"] in res.get("magnets_meeting_single", []) or s["total_length_mm"] >= 11.5]
    L.append(_table(["magnet", "screw", "steel length, mm", "gap between screws, mm", "pull on both, mN",
                     "pull on the lower, mN", "margin, both", "margin, lower", "result"], rows) + "\n")

    L.append("## 7. Release\n")
    L.append("Pull left with the coil off if the screw stays magnetized (upper estimate). Compare with the weight of "
             f"the lightest piece, {_mn(req['weight_single_N'][0])} mN.\n")
    rows = [(r["magnet"], r["screw"], r["steel"], r["contact"], _mn(r["F_residual"])) for r in res["release"]]
    L.append(_table(["magnet", "screw", "steel", "contact", "left-over pull, mN"], rows) + "\n")

    L.append("## 8. Switching and heating\n")
    rows = [(s["magnet"], f"{1e3 * s['inductance_H']:.0f}", f"{s['time_constant_ms']:.1f}", f"{1e3 * s['current_A']:.0f}",
             f"{s['stored_energy_mJ']:.2f}", f"{s['release_ms_diode']:.1f}") for s in res["switching"]]
    L.append(_table(["magnet", "inductance, mH", "L/R, ms", "current, mA", "stored energy, mJ",
                     "time to let go with a diode, ms"], rows) + "\n")
    rows = [(h["magnet"], f"{h['power_W']:.2f}", f"{h['rise_continuous_K']:.0f}", f"{h['rise_duty20_K']:.0f}",
             f"{h['rise_per_10s_pick_K']:.1f}", f"{h['time_constant_s'] / 60:.0f}") for h in res["heating"]]
    L.append(_table(["magnet", "W", "rise if left on, K", "rise at 20 % on-time, K", "rise per 10 s pick, K",
                     "time constant, min"], rows) + "\n")

    L.append("## 9. Tether swing\n")
    L.append("Worst case over straight moves of 20-200 mm at the constraints' speed. Arm acceleration and damping "
             "are estimates.\n")
    rows = [(f"{s['accel_mm_s2'] / 1000:g}", f"{s['tether_mm']:g}", f"{s['period_s']:.2f}", f"{s['swing_at_stop_mm']:.1f}",
             f"{s['seconds_to_under_1mm']:.1f}", f"{s['peak_load_factor']:.2f}") for s in res["swing"]]
    L.append(_table(["arm acceleration, m/s^2", "tether, mm", "period, s", "swing at the stop, mm",
                     "seconds until under 1 mm", "peak load / weight"], rows) + "\n")
    return "\n".join(L)


def figures(res, out_dir):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = Path(out_dir)
    req = res["requirement"]
    mags = sorted({c["magnet"] for c in res["force_vs_gap"]})
    fig, axs = plt.subplots(1, len(mags), figsize=(3.6 * len(mags), 3.6), sharey=True)
    for ax, k in zip(axs, mags):
        for c in [c for c in res["force_vs_gap"] if c["magnet"] == k]:
            ax.loglog(c["gaps_mm"], c["F"], marker="o", ms=3, label=c["screw"])
        ax.axhline(req["weight_single_N"][1], color="0.3", ls=":", lw=1)
        ax.axhline(req["hold_single_N"], color="0.3", ls="--", lw=1)
        ax.set_title(k, fontsize=9)
        ax.set_xlabel("gap, mm")
        ax.grid(True, which="both", alpha=0.25)
    axs[0].set_ylabel("pull on the screw, N")
    axs[0].legend(fontsize=7)
    fig.suptitle("Pull against gap (dotted: heaviest checker; dashed: 3 x that)", fontsize=10)
    fig.tight_layout()
    fig.savefig(out / "force_vs_gap.png", dpi=110)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(6.4, 3.8))
    for k in mags:
        rows = [s for s in res["stack"] if s["magnet"] == k and s["screw"] == "M3 pan"]
        ax.semilogy([s["gap_between_screws_mm"] for s in rows], [s["F_lower"] for s in rows], marker="o", ms=3, label=k)
    ax.axhline(req["weight_single_N"][1], color="0.3", ls=":", lw=1)
    ax.axhline(req["hold_lower_piece_N"], color="0.3", ls="--", lw=1)
    ax.set_xlabel("gap between the two screws, mm")
    ax.set_ylabel("pull on the lower checker, N")
    ax.set_title("King: pull that reaches the lower piece (M3 pan head screws)", fontsize=10)
    ax.grid(True, which="both", alpha=0.25)
    ax.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(out / "stack_lower_piece.png", dpi=110)
    plt.close(fig)


def write(res, out_dir):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "report.md").write_text(markdown(res) + "\n![pull against gap](force_vs_gap.png)\n\n"
                                   "![king](stack_lower_piece.png)\n", encoding="utf-8")
    figures(res, out)


def compare(a, b, tol=0.10):
    """Count force values that differ by more than tol (relative) between two results; print them."""
    bad = 0

    def key(h):
        return (h["magnet"], h["screw"])

    hb = {key(h): h for h in b["hold"]}
    for h in a["hold"]:
        o = hb.get(key(h))
        if o is None:
            continue
        for f in [f for f in h if f.startswith("F_")]:
            x, y = h[f], o.get(f)
            if y is None:
                continue
            if abs(x - y) > tol * max(abs(x), abs(y), 1e-9):
                print(f"{key(h)} {f}: {x:.4g} vs {y:.4g}")
                bad += 1
    sb = {(s["magnet"], s["screw"], s["total_length_mm"]): s for s in b["stack"]}
    for s in a["stack"]:
        o = sb.get((s["magnet"], s["screw"], s["total_length_mm"]))
        if o is None:
            continue
        for f in ("F_both", "F_lower"):
            if abs(s[f] - o[f]) > tol * max(abs(s[f]), abs(o[f]), 1e-9):
                print(f"stack {s['magnet']} {s['screw']} {s['total_length_mm']} {f}: {s[f]:.4g} vs {o[f]:.4g}")
                bad += 1
    return bad
