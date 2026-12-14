"""Run the analysis for one arm and write figures and a summary.

    python -m gravbacklash                                    default arm, results/latest/
    python -m gravbacklash arms/<arm>.json results/<name>     another arm or output folder

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np

from . import __version__, ArmModel, predict_error
from .paths import C1, C2, sweep, lowest_point_mm
from .plots import fig_go_sequence, fig_tau4_vs_approach, fig_joint_maps, fig_test_sweeps

HERE = Path(__file__).resolve().parent.parent
DEFAULT_ARM = HERE / "arms" / "rot3u_sir_pinch_a_lot_revB.json"


def run(arm_file=DEFAULT_ARM, out_dir=HERE / "results" / "latest"):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    arm = ArmModel(arm_file)
    go = fig_go_sequence(arm, out / "go_sequence.png")
    flips4 = fig_tau4_vs_approach(arm, out / "tau4_vs_approach.png")
    fig_joint_maps(arm, out / "joint_maps.png", go["q"])
    sweeps = fig_test_sweeps(arm, out / "flip_test_sweeps.png")
    _, q1, _ = sweep(arm, C1)
    _, q2, _ = sweep(arm, C2, roll_deg=180.0, n=200)
    e = predict_error(arm, go["tau"])
    summary = {
        "package": __version__,
        "arm_file": Path(arm_file).name,
        "arm_file_sha256": hashlib.sha256(Path(arm_file).read_bytes().replace(b"\r\n", b"\n")).hexdigest(),
        "backlash_status": arm.backlash_status,
        "home_tau_nm": arm.gravity_torque([0, 0, 0, 0, 0]).round(4).tolist(),
        "worked_tau_nm": arm.gravity_torque([45, 45, -90, -90, -90]).round(4).tolist(),
        "go_sequence": {"approach_deg": int(go["psi"]),
                        "tau_min_nm": go["tau"].min(0).round(4).tolist(),
                        "tau_max_nm": go["tau"].max(0).round(4).tolist(),
                        "predicted_error_min_deg": e.min(0).round(3).tolist(),
                        "predicted_error_max_deg": e.max(0).round(3).tolist()},
        "tau4_flip_approach_deg": {"roll_A": [round(v, 1) for v in flips4[0]],
                                   "roll_B": [round(v, 1) for v in flips4[180]]},
        "test_sweep_flips_deg": {k: [round(v, 1) for v in vs] for k, vs in sweeps.items()},
        "test_sweep_lowest_point_mm": {"C1": round(min(lowest_point_mm(arm, q) for q in q1), 1),
                                       "C2": round(min(lowest_point_mm(arm, q) for q in q2), 1)},
    }
    (out / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


if __name__ == "__main__":
    args = sys.argv[1:]
    s = run(*args) if args else run()
    print(json.dumps(s, indent=2))
