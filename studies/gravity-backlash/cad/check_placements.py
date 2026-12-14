"""Rebuild each link's mass and center of mass from the part placements and compare with the arm file
(DD-GRAV GB-11).

    python cad/check_placements.py <folder with the source STL files>
    python cad/check_placements.py <folder> --placements cad/sir_pinch_a_lot_revB_placements.json --arm arms/rot3u_sir_pinch_a_lot_revB.json

For every part instance: mass = STL volume x density (or the override), center of mass = the STL's own
center of mass (or the override) carried to DH frame 0 by the instance's T. Point masses are added in their
DH frame. Each link is then expressed in its own DH frame at the home pose and compared with the arm file:
pass when the mass agrees within 0.1 g and the center of mass within 0.1 mm. Exit code 0 = all links pass.

Needs numpy only. The STL files are not part of this repository (see the placements file).
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
import json
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
TOL_G, TOL_MM = 0.1, 0.1


def read_stl(path):
    """Triangles of a binary or ASCII STL as an (n, 3, 3) array."""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if len(data) == 84 + 50 * n:
            rec = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attr", "<u2")])
            return np.frombuffer(data, rec, count=n, offset=84)["v"].astype(float)
    verts = [list(map(float, line.split()[1:4])) for line in data.decode("ascii", "replace").splitlines()
             if line.strip().startswith("vertex")]
    return np.array(verts, dtype=float).reshape(-1, 3, 3)


def volume_and_com(tri):
    """Volume (mm^3) and center of mass (mm) of a closed triangle mesh, by signed tetrahedra."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    v6 = np.einsum("ij,ij->i", a, np.cross(b, c))
    vol = v6.sum() / 6.0
    com = (v6[:, None] * (a + b + c)).sum(0) / (24.0 * vol)
    return vol, com


def link_frames(placements):
    T = {0: np.eye(4)}
    for k in range(1, 6):
        T[k] = np.array(placements["dh_frames_home"][f"T0_{k}"])
    return T


def rebuild(placements, stl_dir):
    """Per link: (mass g, center of mass mm in its own DH frame, instance count)."""
    T0 = link_frames(placements)
    over = placements["mass_overrides"]
    cache, acc = {}, {}
    for inst in placements["instances"]:
        src = inst["source"]
        if src not in cache:
            vol, com = volume_and_com(read_stl(Path(stl_dir) / src))
            if src in over:
                cache[src] = (over[src]["mass_g"], np.array(over[src]["com_stl_mm"], float))
            else:
                cache[src] = (vol * placements["materials"][src] / 1000.0, com)
        m, c = cache[src]
        c0 = (np.array(inst["T"]) @ np.r_[c, 1.0])[:3]
        acc.setdefault(inst["link"], []).append((m, c0))
    for pm in placements["point_masses"]:
        c0 = (T0[pm["link"]] @ np.r_[pm["position_mm"], 1.0])[:3]
        acc.setdefault(pm["link"], []).append((pm["mass_g"], c0))
    out = {}
    for link, items in acc.items():
        m = sum(x for x, _ in items)
        c0 = sum(x * c for x, c in items) / m
        out[link] = (m, (np.linalg.inv(T0[link]) @ np.r_[c0, 1.0])[:3], len(items))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("stl_dir", help="folder with the source model's STL files")
    ap.add_argument("--placements", default=str(HERE / "sir_pinch_a_lot_revB_placements.json"))
    ap.add_argument("--arm", default=None, help="arm file (default: the one named in the placements file)")
    a = ap.parse_args(argv)
    placements = json.loads(Path(a.placements).read_text())
    arm_path = Path(a.arm) if a.arm else HERE.parent / placements["arm_file"]
    arm = json.loads(Path(arm_path).read_text())
    got = rebuild(placements, a.stl_dir)
    print(f"placements: {Path(a.placements).name} ({len(placements['instances'])} instances)")
    print(f"arm file:   {arm_path.name}")
    print(f"tolerance:  {TOL_G} g, {TOL_MM} mm\n")
    print("link   mass g: placements   arm file    diff  |  COM mm in own DH frame: placements -> arm file   dist  result")
    ok_all = True
    for L in sorted(got):
        m, c, n = got[L]
        if L == 0:
            print(f"  0   {m:9.3f}   (base, not in the arm file; {n} items)")
            continue
        ref = next(x for x in arm["links"] if x["link"] == L)
        mr = 1000.0 * ref["mass"]
        cr = 1000.0 * np.array(ref["com_in_frame"])
        dm, dc = abs(m - mr), float(np.linalg.norm(c - cr))
        ok = dm <= TOL_G and dc <= TOL_MM
        ok_all &= ok
        fmt = lambda v: "(" + ", ".join(f"{x:7.2f}" for x in v) + ")"
        print(f"  {L}   {m:9.3f}  {mr:9.3f}  {dm:6.3f}  |  {fmt(c)} -> {fmt(cr)}  {dc:5.3f}  "
              f"{'PASS' if ok else 'FAIL'}")
    print("\nALL LINKS PASS" if ok_all else "\nFAILED: at least one link is outside the tolerance")
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
