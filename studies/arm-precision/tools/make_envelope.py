"""Build armprec/data/rot3u_envelope.json: boxes around the ROT3U arm's parts, each in its own link's DH frame,
for the collision checks in armprec/safety.py.

Each part's bounding box (from the SolidWorks rebuild of the arm, sw-parts:rot3u_armA_mass_model) is placed with
the Rev B placements (studies/gravity-backlash/cad) and expressed in its link's DH frame. Screws and nuts are
left out (the margin covers their heads). Source geometry: Addison Sears-Collins, 6 DOF robotic arm CAD (2020),
automaticaddison.com; only derived box sizes are stored here.

    python tools/make_envelope.py --parts-log <sw-parts>/results/rot3u_armA_mass_model/parts_log.json \
        --placements ../gravity-backlash/cad/sir_pinch_a_lot_revB_placements.json

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import argparse, json
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--parts-log", required=True)
    ap.add_argument("--placements", required=True)
    ap.add_argument("--out", default=str(HERE.parent / "armprec" / "data" / "rot3u_envelope.json"))
    a = ap.parse_args()
    parts = json.loads(Path(a.parts_log).read_text())["parts"]
    pl = json.loads(Path(a.placements).read_text())
    H = {int(k[-1]): np.array(v) for k, v in pl["dh_frames_home"].items()}
    H[0] = np.eye(4)
    boxes = {str(k): [] for k in range(6)}
    for inst in pl["instances"]:
        if "screw" in inst["id"] or "nut" in inst["id"]:
            continue
        e = parts[inst["source"]]
        b = e[e["route"]]["bbox_mm"]
        C = np.array([[x, y, z, 1.0] for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])])
        k = int(inst["link"])
        P = (np.linalg.inv(H[k]) @ np.array(inst["T"]) @ C.T).T[:, :3]
        boxes[str(k)].append({"part": inst["id"], "lo": np.round(P.min(0), 1).tolist(), "hi": np.round(P.max(0), 1).tolist()})
    out = {
        "format": "rot3u-envelope 1",
        "arm": pl["arm"], "rev": pl["rev"], "units": "mm",
        "frames": "each box is axis-aligned in its link's DH frame (link 0 = base frame; link 1 turns with the waist)",
        "source": "part bounding boxes of the ROT3U CAD (Addison Sears-Collins, 6 DOF robotic arm, 2020, "
                  "automaticaddison.com) placed with the Rev B placements; screws and nuts left out",
        "links": boxes,
        # Arm A's own base (DD-BASE): platform 84 x 90 mm about the waist axis, servo tower and waist servo above it.
        # The CAD's link 0 is the public model's base, so link 0 is a cylinder that covers both.
        "static_cylinders": [{"r": 72.0, "z0": 0.0, "z1": 100.0, "what": "base platform, servo tower, waist servo"}],
        # Jaws: the CAD has them part open; fully open (GRIP open pulse) they reach further across the tool.
        "extra": [{"link": 5, "part": "jaws fully open (allowance)", "lo": [-8.0, -42.0, -60.0], "hi": [3.0, 42.0, 8.0]},
                  {"link": 5, "part": "camera board and bracket (HBVCAM on bracket rev 2.1, or ELP-USBFHD01M on elp_camera_bracket rev 1.4: 38 mm board, lens axis about 35 mm above the gripper axis)", "lo": [12.0, -22.0, -95.0], "hi": [58.0, 22.0, -30.0]}],
    }
    Path(a.out).write_text(json.dumps(out, indent=1))
    print("wrote", a.out, {k: len(v) for k, v in boxes.items()})


if __name__ == "__main__":
    main()
