"""Re-analyze a saved precision run (results of notebooks/precision_stage0.ipynb) without the arm.

    python tools/analyze_run.py runs/2026-11-22_elp --config ../../configs/rot3u_sir_pinch_a_lot_revB/robot_config.h

Reads <stamp>_precision.json, <stamp>_raw.json (section 5's measurements, section 4's views) and
<stamp>_repeat.jsonl (section 6's visits) from the folder and prints:
  - the kinematic calibration with the board taken flat on the table (kinecal.fit board_on_table=True);
  - the angle check (camera rotation against commanded joint changes, no arm model);
  - the repeatability table and each joint's half dead band (trials.deadband_fit).

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import argparse, glob, json, os, sys
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from rot3u_demo4 import robot, geometry          # noqa: E402
from armprec import kinecal, targets, trials     # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run")
    ap.add_argument("--config", required=True, help="the arm's robot_config.h")
    ap.add_argument("--board-z", type=float, default=0.0, help="board face above the table, mm")
    ap.add_argument("--mount", default="35,0,-55", help="rough camera position in frame 5, mm (fit start)")
    a = ap.parse_args()
    robot.load_config(a.config)
    prec = json.load(open(sorted(glob.glob(os.path.join(a.run, "*_precision.json")))[-1]))
    raw = json.load(open(sorted(glob.glob(os.path.join(a.run, "*_raw.json")))[-1]))
    b = prec["board"]
    spec = targets.BoardSpec(nx=b["nx"], ny=b["ny"], tag_mm=b["tag_mm"], gap_mm=b["gap_mm"], first_id=b["first_id"])
    samples = [(q, np.array(T)) for q, T in raw["kinecal_samples"]]
    mount = geometry.CameraMount(pos_5=tuple(float(v) for v in a.mount.split(",")))
    print(f"run {prec['stamp']}, {prec['robot']}, camera {prec['camera'].get('name')}")
    if "intrinsics" in prec:
        i = prec["intrinsics"]
        print(f"intrinsics: f {i['f_px']:.1f} px, rms {i['rms_px']:.2f} px, {i['n_views']} views, dist {np.round(i['dist'], 3).tolist()}")
    cal = kinecal.fit(samples, spec.center_mm(), mount, fit_offsets=True, board_on_table=True, board_z_mm=a.board_z)
    print("\nkinematic calibration, board flat on the table:\n" + cal.report())
    print("\nangle check:\n" + kinecal.angle_check_text(kinecal.angle_check(samples)))
    rep = sorted(glob.glob(os.path.join(a.run, "*_repeat.jsonl")))
    if rep:
        vis = trials.load_visits(rep[-1])
        print("\nrepeatability (grasp point from the camera with the mount above):")
        print(trials.table(*trials.summarize(vis, cal.T_5_cam, cal)))
        print(trials.deadband_text(trials.deadband_fit(vis, cal)))


if __name__ == "__main__":
    main()
