"""DD-GRAV GB-11: CAD part placements (format and consistency; no STL files needed).
Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import json
import re
from collections import Counter
from pathlib import Path

import numpy as np

from gravbacklash import ArmModel

ROOT = Path(__file__).resolve().parent.parent
PLACEMENTS = ROOT / "cad" / "sir_pinch_a_lot_revB_placements.json"


def load():
    return json.loads(PLACEMENTS.read_text())


def test_placements_format():
    """GB-11: format tag, units, one rigid 4x4 per instance, links 0-5, every source has a density or an override."""
    p = load()
    assert p["format"] == "gravbacklash-placements 1"
    assert p["units"]["length"] == "mm" and p["units"]["mass"] == "g"
    ids = [i["id"] for i in p["instances"]]
    assert len(ids) == len(set(ids))
    for inst in p["instances"]:
        T = np.array(inst["T"])
        assert T.shape == (4, 4) and np.allclose(T[3], [0, 0, 0, 1])
        R = T[:3, :3]
        assert np.allclose(R.T @ R, np.eye(3), atol=1e-5) and np.linalg.det(R) > 0.9999
        assert inst["link"] in range(6) and inst["source"].endswith(".stl")
        assert p["materials"].get(inst["source"]) or inst["source"] in p["mass_overrides"]
        assert np.all(np.abs(T[:3, 3]) < 500)


def test_placements_frames_match_arm_file():
    """GB-11: the DH frames in the placements file are the arm file's frames at the home pose (mm)."""
    p = load()
    T = ArmModel(ROOT / p["arm_file"]).frames([0, 0, 0, 0, 0])
    for k in range(1, 6):
        assert np.allclose(np.array(p["dh_frames_home"][f"T0_{k}"]), np.r_[T[k][:3] * [1, 1, 1, 1000], [[0, 0, 0, 1]]],
                           atol=1e-3), k


def test_placements_part_counts_match_arm_file():
    """GB-11: each link holds the same parts, by STL and count, as the arm file's parts list."""
    p = load()
    arm = json.loads((ROOT / p["arm_file"]).read_text())
    for link in arm["links"]:
        want = Counter()
        for entry in link["parts"]:
            name, n = re.match(r"(.+) x(\d+)$", entry).groups()
            if name.replace(" ", "_").isidentifier():          # STL parts; skip camera and pads
                want[name + ".stl"] += int(n)
        got = Counter(i["source"] for i in p["instances"] if i["link"] == link["link"])
        assert got == want, (link["link"], got - want, want - got)
