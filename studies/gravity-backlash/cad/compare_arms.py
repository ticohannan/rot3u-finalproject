"""Compare two arm files link by link and their two runs' flip points (design DD-GRAV GB-12).

    python cad/compare_arms.py arms/<a>.json arms/<b>.json results/<a>/summary.json results/<b>/summary.json

Prints a markdown report: per link the mass and center-of-mass difference (b - a, in its DH frame), then the
flip points and home torques of both runs. A center of mass more than 3 mm away or a flip point more than 2 deg
away is flagged. Exit code 0; with --strict, 1 when anything is flagged.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

COM_FLAG_MM, FLIP_FLAG_DEG = 3.0, 2.0
FLIPS = [("wrist, roll A (approach deg)", ("tau4_flip_approach_deg", "roll_A")),
         ("wrist, roll B (approach deg)", ("tau4_flip_approach_deg", "roll_B")),
         ("C1 shoulder flip (theta2* deg)", ("test_sweep_flips_deg", "C1_tau2")),
         ("C1 elbow flip (theta2* deg)", ("test_sweep_flips_deg", "C1_tau3")),
         ("C2 wrist flip, roll B (theta4* deg)", ("test_sweep_flips_deg", "C2_tau4_rollB"))]


def _get(summary, path):
    v = summary
    for k in path:
        v = v.get(k) if isinstance(v, dict) else None
    return v if isinstance(v, list) else ([] if v is None else [v])


def compare(arm_a, arm_b, sum_a=None, sum_b=None):
    """(rows for links, rows for flips, list of flags)."""
    flags, links, flips = [], [], []
    la = {L["link"]: L for L in arm_a["links"]}
    for Lb in sorted(arm_b["links"], key=lambda x: x["link"]):
        n = Lb["link"]
        La = la[n]
        ma, mb = 1000 * La["mass"], 1000 * Lb["mass"]
        ca, cb = 1000 * np.array(La["com_in_frame"]), 1000 * np.array(Lb["com_in_frame"])
        d = cb - ca
        dist = float(np.linalg.norm(d))
        links.append({"link": n, "mass_a_g": ma, "mass_b_g": mb, "dmass_g": mb - ma,
                      "com_a_mm": ca.tolist(), "com_b_mm": cb.tolist(), "dcom_mm": d.tolist(), "dist_mm": dist})
        if dist > COM_FLAG_MM:
            flags.append(f"link {n}: center of mass moved {dist:.2f} mm (> {COM_FLAG_MM} mm)")
    if sum_a is not None and sum_b is not None:
        for label, path in FLIPS:
            va, vb = _get(sum_a, path), _get(sum_b, path)
            row = {"what": label, "a": va, "b": vb, "diff": None}
            if len(va) == len(vb) and va:
                row["diff"] = [b - a for a, b in zip(va, vb)]
                if max(abs(x) for x in row["diff"]) > FLIP_FLAG_DEG:
                    flags.append(f"{label}: {va} -> {vb} (> {FLIP_FLAG_DEG} deg)")
            elif va or vb:
                flags.append(f"{label}: number of flips changed, {va} -> {vb}")
            flips.append(row)
        flips.append({"what": "home torque (N*m, joints 1-5)", "a": sum_a.get("home_tau_nm"),
                      "b": sum_b.get("home_tau_nm"), "diff": None})
    return links, flips, flags


def report(name_a, name_b, links, flips, flags):
    f3 = lambda v: "(" + ", ".join(f"{x:.2f}" for x in v) + ")"
    out = [f"a = `{name_a}`, b = `{name_b}`", "",
           "| Link | Mass a (g) | Mass b (g) | b - a (g) | COM a (mm) | COM b (mm) | b - a (mm) | Distance (mm) |",
           "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    for r in links:
        out.append(f"| {r['link']} | {r['mass_a_g']:.3f} | {r['mass_b_g']:.3f} | {r['dmass_g']:+.3f} | "
                   f"{f3(r['com_a_mm'])} | {f3(r['com_b_mm'])} | {f3(r['dcom_mm'])} | {r['dist_mm']:.2f} |")
    if flips:
        out += ["", "| Result | a | b | b - a |", "| --- | --- | --- | --- |"]
        for r in flips:
            diff = "" if r["diff"] is None else ", ".join(f"{x:+.1f}" for x in r["diff"])
            out.append(f"| {r['what']} | {r['a']} | {r['b']} | {diff} |")
    out += ["", "Flags: " + ("none" if not flags else ""), *[f"- {x}" for x in flags]]
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("arm_a")
    ap.add_argument("arm_b")
    ap.add_argument("summary_a", nargs="?")
    ap.add_argument("summary_b", nargs="?")
    ap.add_argument("--strict", action="store_true")
    a = ap.parse_args(argv)
    load = lambda p: json.loads(Path(p).read_text()) if p else None
    links, flips, flags = compare(load(a.arm_a), load(a.arm_b), load(a.summary_a), load(a.summary_b))
    print(report(Path(a.arm_a).name, Path(a.arm_b).name, links, flips, flags))
    return 1 if (a.strict and flags) else 0


if __name__ == "__main__":
    sys.exit(main())
