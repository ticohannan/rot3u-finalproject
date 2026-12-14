"""Checks of the magnet hanger's parts and of the chosen design on the arm model.

    python tests/test_hanger.py        (from studies/magnet-pickup/hanger; about 20 s)
Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(HERE))
import numpy as np            # noqa: E402
import hanger as h            # noqa: E402
import parts                  # noqa: E402

NEW = h.REPO / "tools" / "apriltag-checkerboard" / "v2.1.0" / "checkers_board_v2_1.json"


def test_parts_are_solid_and_clear_each_other():
    import trimesh
    ds = h.Design()
    for name, m in (("bracket", parts.tip_bracket(ds)), ("hanger", parts.magnet_hanger(ds)), ("cup", parts.magnet_cup(ds))):
        v, f = parts.mesh(m)
        t = trimesh.Trimesh(v, f)
        assert t.is_watertight and t.volume > 100, name
    # the hanger, magnet and cup clear the bracket over their whole swing, hanging free or pushed up the slot
    fixed = parts.tip_bracket(ds)
    moving = parts.magnet_hanger(ds) + parts.magnet(ds) + parts.magnet_cup(ds)
    ax = ds.axle()
    for deg in range(0, 121, 10):                        # 0: straight under the gripper (-x5), 90: straight ahead (+z5)
        a = np.radians(deg)
        Z = -np.array([-np.cos(a), 0.0, np.sin(a)])      # hanger up, in frame 5
        Y = np.array([0.0, 1.0, 0.0]); X = np.cross(Y, Z)
        for lift in (0.0, ds.slot):
            M = np.c_[np.column_stack([X, Y, Z]), ax + Z * lift]
            hit = (fixed ^ moving.transform(M)).volume()
            assert hit < 0.5, (deg, lift, hit)


def test_cup_fits_magnet_and_head():
    ds = h.Design()
    cup, mag = parts.magnet_cup(ds), parts.magnet(ds)
    assert (cup ^ mag).volume() < 0.5                    # the magnet slides into the sleeve
    hg = parts.magnet_hanger(ds)
    assert (cup ^ hg).volume() < 0.5                     # the sleeve stops below the hanger's foot
    import trimesh
    v, f = parts.mesh(cup); assert trimesh.Trimesh(v, f).is_watertight
    # a screw head on the pole: a disc of the head's size just under the face passes the throat
    my = ds.magnet_5()[1] - ds.axle()[1]
    head = parts.cyl_z(0.0, my, parts.HEAD_D / 2, -ds.hang - 2.6, -ds.hang)
    assert (cup ^ head).volume() < 0.5
    # the sleeve stays below the magnet's leads, 7.5 mm up its side
    assert parts.CUP_SLEEVE < 7.5 - 1.0


def test_t40_stacks_on_its_screws():
    import t40
    p = t40.T40()
    bad = {k: v for k, (v, ok) in p.checks().items() if not ok}
    assert not bad, bad
    import trimesh
    m = p.solid().to_mesh()
    assert trimesh.Trimesh(np.asarray(m.vert_properties)[:, :3], np.asarray(m.tri_verts)).is_watertight
    # the piece hangs in the cup with its head on the pole: the cup touches neither the cone nor the band, and the
    # play at the cup's rim lets the piece lean at most 3 deg
    ds = h.Design()
    my = ds.magnet_5()[1] - ds.axle()[1]
    z = p.sizes()
    piece = p.solid().translate([0.0, my, -ds.hang - z["head_top"]])
    assert (parts.magnet_cup(ds) ^ piece).volume() < 0.5
    f = parts.cup_fit(p)
    gap = f["r_tip"] + (f["skirt"] - f["head_h"]) * f["ta"] - (z["rt"] + (f["skirt"] - f["head_h"]) * f["ta"])
    printed = gap - parts.HOLE_SHRINK / 2
    assert 0.2 <= printed <= 0.5 and np.degrees(np.arctan(printed / f["skirt"])) < 3.0
    # the sleeve as printed: 0.1 to 0.3 mm over the measured magnet
    bore = parts.MAGNET_OD + parts.SLEEVE_PLAY + parts.HOLE_SHRINK - parts.HOLE_SHRINK
    assert 0.1 <= bore - parts.MAGNET_OD <= 0.3


def test_slot_and_hang_fit():
    ds = h.Design()
    assert ds.hang - h.MAGNET_H - parts.FOOT_T > ds.slot + parts.SLOT_W / 2 + 1.5
    assert ds.overtravel < ds.slot


def test_every_square_and_slot_with_mat_v2_1():
    rig = h.Rig(layout=NEW)
    rows = rig.survey(h.Design())
    s = h.summary(rows)
    assert s["squares"] == 32 and s["slots"] == 22, s["failed"]
    assert s["min_tags"] >= 3                           # the tag correction needs 3 (square 4, far right corner)
    assert min(r["best"]["nb_clear"] for r in rows if r["best"]) > 20.0


if __name__ == "__main__":
    for k, f in list(globals().items()):
        if k.startswith("test_"):
            f(); print("PASS", k)
