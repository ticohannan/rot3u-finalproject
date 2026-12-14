"""Servo 0 (waist) axis of Sir Pinch-a-lot located on the base platform's holes, seam and edges.

Two routes, both written to results/base_axis_refs.json:

    python base_axis.py
        Design route. Arithmetic on the hole patterns and plate sizes in DESIGN below
        (numbers read from the CAD parts). Needs only Python and NumPy.

    python base_axis.py --sw-parts <sw-parts checkout> --placements <placements.json>
        CAD route as well. Reads the face tessellation stored in the SolidWorks parts of
        sw-parts:rot3u_armA_mass_model, places the base parts with the Rev B placements file,
        finds every hole, checks which holes of neighboring parts are coaxial (the bolted
        joints), snaps each bolted joint and reports the shaft axis in platform coordinates.

Frames (mm):
    P  platform frame: origin at table level on the seam (the contact plane of the two
       brackets' webs), mid-length of the platform; x across the seam toward the open half
       (the half without the servo tower), y along the seam, z up.
    G  grid frame: P moved to the servo 0 shaft axis (same axis directions).

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import argparse
import json
import re
import struct
import zlib
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent

# ---------------------------------------------------------------------------------------------
# Design data, mm. Read from the CAD parts (see README "Source data"); each line says where.
# ---------------------------------------------------------------------------------------------
DESIGN = {
    # u_type_robot_waist_bracket: U channel, 90 long, 28.5 outer width, flanges 42 from the
    # web's outer face, sheet 1.5. Two of them form the platform (webs back to back), a third
    # stands on one half as the servo tower.
    "bracket_length": 90.0,
    "bracket_width": 28.5,
    "flange_width": 42.0,
    "sheet": 1.5,
    # flange holes: (distance from web outer face, position along the length from mid), dia
    "flange_hole_u": 29.5,          # centre line of the three 8 mm holes
    "row_v": [-35.0, 0.0, 35.0],    # the three 8 mm holes along the length
    "cross": 7.5,                   # 3 mm holes around each 8 mm hole
    # servo tower: bolted on the tower half's top flange, web holes coaxial with the flange holes,
    # so its centre line is at x = -flange_hole_u and its inner flange's outer face at
    # -flange_hole_u + bracket_width / 2.
    # multi_functional_servo_bracket: heart wall (1.0 thick) bolted to that face through the
    # tower's middle 8 mm hole and cross; servo ear-hole centre is 13.5 from the heart wall's
    # outer face (MFB part: wall face x = 25, ear holes at x = 6.5 and 16.5 -> centre 11.5).
    "mfb_wall_to_ear_centre": 13.5,
    # mg996r_servo: shaft 9.5 from the ear-hole centre along the long axis (part: ear holes at
    # y = +-24.5, shaft at y = 9.5), on the ear-hole centre line across the servo (x = 0).
    "servo_shaft_offset": 9.5,
}


def design_axis(d=DESIGN):
    """Servo 0 shaft axis (x, y) in P from the bolted chain, and the arithmetic behind it."""
    tower_centre = -d["flange_hole_u"]
    tower_inner_face = tower_centre + d["bracket_width"] / 2
    x = tower_inner_face + d["mfb_wall_to_ear_centre"]
    y = 0.0 - d["servo_shaft_offset"]   # MFB cross on the tower's middle hole (v = 0)
    steps = [
        f"tower centre line x = -{d['flange_hole_u']} (web holes coaxial with the flange's 8 mm holes)",
        f"tower inner flange outer face x = {tower_centre} + {d['bracket_width']}/2 = {tower_inner_face}",
        f"servo ear-hole centre x = {tower_inner_face} + {d['mfb_wall_to_ear_centre']} = {x}",
        f"servo bracket cross on the tower's middle hole (y = 0); shaft {d['servo_shaft_offset']} toward one end: y = {y}",
    ]
    return np.array([x, y]), steps


def references(axis, d=DESIGN):
    """Platform references in G (positions relative to the shaft axis)."""
    ax, ay = axis
    half_len = d["bracket_length"] / 2
    refs = {
        "seam_x": -ax,
        "open_half_8mm_holes_x": d["flange_hole_u"] - ax,
        "open_half_8mm_holes_y": [v - ay for v in d["row_v"]],
        "end_edge_near_shaft_y": -half_len - ay,
        "end_edge_far_y": half_len - ay,
        "outer_edge_tower_half_x": -d["flange_width"] - ax,
        "outer_edge_open_half_x": d["flange_width"] - ax,
        "marks": {
            "end_edges": f"x_G = 0: {abs(ax):.2f} from the seam, on the tower side",
            "side_edges": f"y_G = 0: {half_len + ay:.2f} from the end nearer the shaft, {half_len - ay:.2f} from the other end",
        },
    }
    return refs


# ---------------------------------------------------------------------------------------------
# CAD route: tessellation stored in SolidWorks parts
# ---------------------------------------------------------------------------------------------
_MK = b"\x14\x00\x06\x00\x08\x00"   # section header in SolidWorks 2015+ files


def _streams(path):
    """Raw-deflate streams that follow each section header."""
    data = Path(path).read_bytes()
    for m in re.finditer(re.escape(_MK), data):
        p = m.start()
        for off in range(6, 700):
            try:
                dec = zlib.decompressobj(-15)
                s = dec.decompress(data[p + off:p + off + 8_000_000])
                if len(s) > 50 and dec.eof:
                    yield s
                    break
            except zlib.error:
                pass


def read_tessellation(path):
    """Triangles of a part's display tessellation, mm: (V, T, face index per triangle).

    Each face is stored as triangle strips: an int block (4, 8, 2, n) with the strip lengths,
    then vertices (12, 100, 2, N) as float32 xyz in metres, then normals in the same layout."""
    hdr = struct.pack("<3i", 12, 100, 2)
    for s in _streams(path):
        if b"uoTempFaceTessData_c" not in s:
            continue
        V, T, F, off, i = [], [], [], 0, 0
        face = 0
        while True:
            j = s.find(hdr, i)
            if j < 0:
                break
            n = struct.unpack("<i", s[j + 12:j + 16])[0]
            e = j + 16 + 12 * n
            if not (2 < n < 200000 and s[e:e + 12] == hdr and struct.unpack("<i", s[e + 12:e + 16])[0] == n):
                i = j + 1
                continue
            verts = np.frombuffer(s[j + 16:e], dtype="<f4").reshape(n, 3).astype(float) * 1000.0
            strips = None
            for k in range(1, 5000):
                st = j - 16 - 4 * k
                if st < 0:
                    break
                h = struct.unpack("<4i", s[st:st + 16])
                if h[0] == 4 and h[2] == 2 and h[3] == k:
                    lens = struct.unpack(f"<{k}i", s[st + 16:j])
                    if sum(lens) == n:
                        strips = lens
                        break
            if strips is None:
                raise ValueError(f"{path}: face {face} has no strip table")
            b = 0
            for L in strips:
                for t in range(L - 2):
                    a, c, dd = b + t, b + t + 1, b + t + 2
                    T.append((a + off, c + off, dd + off) if t % 2 == 0 else (c + off, a + off, dd + off))
                    F.append(face)
                b += L
            V.append(verts)
            off += n
            face += 1
            i = e + 16 + 12 * n
        return np.vstack(V), np.array(T), np.array(F)
    raise ValueError(f"{path}: no face tessellation found")


def mesh_volume(V, T):
    a, b, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)


def _fit_circle(P):
    A = np.c_[2 * P, np.ones(len(P))]
    c = np.linalg.lstsq(A, (P ** 2).sum(1), rcond=None)[0]
    r = float(np.sqrt(c[2] + c[0] ** 2 + c[1] ** 2))
    return c[:2], r, float(np.abs(np.linalg.norm(P - c[:2], axis=1) - r).max())


def find_holes(V, T, F):
    """Cylindrical faces of small radius through thin plates: (centre xyz, axis unit vector, dia)."""
    out, seen = [], set()
    for f in np.unique(F):
        P = V[np.unique(T[F == f])]
        ext = P.max(0) - P.min(0)
        for ax in range(3):
            o = [a for a in range(3) if a != ax]
            if ext[ax] < 3.1 and min(ext[o]) > 1.0 and len(P) >= 8:
                c, r, err = _fit_circle(P[:, o])
                ang = np.arctan2(P[:, o[1]] - c[1], P[:, o[0]] - c[0])
                if err < 0.05 and 0.8 < r < 8 and np.ptp(ang) > 2.5:
                    p = np.zeros(3)
                    p[o[0]], p[o[1]] = c
                    p[ax] = (P[:, ax].min() + P[:, ax].max()) / 2
                    key = (ax, *np.round(p, 1))
                    if key in seen:
                        continue
                    seen.add(key)
                    d = np.zeros(3)
                    d[ax] = 1
                    out.append((p, d, 2 * r))
    return out


def cad_route(sw_parts, placements_file):
    parts_dir = Path(sw_parts) / "results" / "rot3u_armA_mass_model" / "parts"
    log = json.loads((Path(sw_parts) / "results" / "rot3u_armA_mass_model" / "parts_log.json").read_text())["parts"]
    pl = json.loads(Path(placements_file).read_text())
    inst = {i["id"]: i for i in pl["instances"] if i["link"] == 0}
    names = {"half_tower": "u_type_robot_waist_bracket#1", "half_open": "u_type_robot_waist_bracket#2",
             "tower": "u_type_robot_waist_bracket#3", "mfb": "multi_functional_servo_bracket#5",
             "servo": "mg996r_servo#4"}
    meshes, part_checks = {}, {}
    for src in sorted({inst[n]["source"] for n in names.values()}):
        stem = src[:-4]
        V, T, F = read_tessellation(parts_dir / f"{stem}.SLDPRT")
        meshes[src] = (V, T, F)
        ref = log[src]["creo"]
        part_checks[stem] = {
            "volume_mm3": round(mesh_volume(V, T), 1), "volume_brep_mm3": ref["volume_mm3"],
            "bbox_mm": [round(x, 3) for x in [*V.min(0), *V.max(0)]], "bbox_brep_mm": ref["bbox_mm"]}

    def world_holes(nid):
        Tm = np.array(inst[nid]["T"])
        V, T, F = meshes[inst[nid]["source"]]
        return [(Tm[:3, :3] @ p + Tm[:3, 3], Tm[:3, :3] @ d, dia) for p, d, dia in find_holes(V, T, F)]

    H = {k: world_holes(v) for k, v in names.items()}

    def coaxial(a, b, tol=2.5):
        res = []
        for pa, da, ra in H[a]:
            for pb, db, rb in H[b]:
                if abs(abs(da @ db) - 1) < 0.01 and abs(ra - rb) < 0.1:
                    diff = pb - pa
                    perp = diff - (diff @ da) * da
                    if np.linalg.norm(perp) < tol and abs(diff @ da) < 6:
                        res.append(perp)
        return np.array(res)

    joints = {}
    shift = np.zeros(3)
    for a, b in [("half_tower", "half_open"), ("half_tower", "tower"), ("tower", "mfb"), ("mfb", "servo")]:
        r = coaxial(a, b)
        joints[f"{a}-{b}"] = {"coaxial_holes": int(len(r)), "mean_offset_mm": np.round(r.mean(0), 3).tolist(),
                              "max_spread_mm": round(float(np.linalg.norm(r - r.mean(0), axis=1).max()), 3)}
        if a != "half_tower" or b == "tower":
            shift += r.mean(0)        # downstream of the tower half: carried along the chain

    # shaft axis line from the servo part (shaft circle at x 0, y 9.5 in the part)
    Ts = np.array(inst[names["servo"]]["T"])
    pts = [Ts[:3, :3] @ np.array([0.0, 9.5, z]) + Ts[:3, 3] for z in (0.0, 43.25)]
    T1 = np.linalg.inv(np.array(inst[names["half_tower"]]["T"]))

    def to_P(w):
        s = T1[:3, :3] @ w + T1[:3, 3]
        return np.array([-s[1], s[2] - 45.0, 14.25 - s[0]])  # bracket part frame -> P

    raw = np.mean([to_P(p) for p in pts], axis=0)[:2]
    ends = [to_P(p - shift) for p in pts]          # servo case bottom and shaft top
    snapped = np.mean(ends, axis=0)[:2]
    d = T1[:3, :3] @ (pts[1] - pts[0])
    tilt = float(np.degrees(np.arccos(abs(d[0]) / np.linalg.norm(d))))
    frame0_offset = float(np.linalg.norm(np.mean(pts, axis=0)[:2]))
    return {"part_checks": part_checks, "bolted_joints": joints,
            "axis_P_unsnapped": np.round(raw, 3).tolist(), "axis_P_snapped": np.round(snapped, 3).tolist(),
            "axis_P_snapped_at_ends": [np.round(e, 2).tolist() for e in ends],
            "axis_tilt_to_platform_normal_deg": round(tilt, 2),
            "shaft_to_dh_frame0_axis_mm": round(frame0_offset, 2)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--sw-parts", help="sw-parts checkout (for the CAD route)")
    ap.add_argument("--placements", help="sir_pinch_a_lot_revB_placements.json (for the CAD route)")
    ap.add_argument("--out", default=str(HERE / "results" / "base_axis_refs.json"))
    a = ap.parse_args(argv)
    axis, steps = design_axis()
    out = {"format": "base-axis 1", "arm": "Sir Pinch-a-lot (ROT3U arm A)", "rev": "B", "units": "mm",
           "frames": {"P": "origin at table level on the seam, mid-length; x across the seam toward the open half; y along the seam; z up",
                      "G": "P moved to the servo 0 shaft axis"},
           "design": DESIGN, "axis_P": axis.tolist(), "axis_P_steps": steps, "references_G": references(axis)}
    if a.sw_parts and a.placements:
        out["cad"] = cad_route(a.sw_parts, a.placements)
        diff = np.subtract(out["cad"]["axis_P_snapped"], out["axis_P"])
        out["cad"]["snapped_minus_design_mm"] = np.round(diff, 3).tolist()
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps({k: out[k] for k in ("axis_P", "references_G")}, indent=2))
    if "cad" in out:
        print(json.dumps(out["cad"], indent=2))
    return out


if __name__ == "__main__":
    main()
