"""Independent build123d reference for gripper_camera_bracket_45 (and, with theta=90, nut_af=4.3, rev 2.1).
build(theta, stage=N): N = 0 spec native steps, 1 +Bosses, 2 +LedgeRelief, 3 +CamHoles, 4 +NutPockets (full part).
Volumes: build(90.0, nut_af=4.3) = 2720.991 (rev 2.1), build(45.0, nut_af=4.3) = 3732.235.
Run: python3 full_model.py (needs build123d)."""
import math, sys, json
from build123d import *

P = dict(T=3.0, PT=2.4, PITCH=10.0, HOLE_M3=3.4, SERVO_FRONT=10.045, GAP=2.105,
         SERVO_END=4.4, TAB_IN_GAP=1.0, TAB_OUT=9.0, GUS=7.0,
         PL_W=31.15, SLOT_W=16.0, BH=25.03, BW=30.15, NOTCH_PITCH=24.18,
         BOSS_D=5.0, BOSS_L=3.6, CAM_HOLE=2.6, NUT_AF=4.4, NUT_D=1.8,
         PCB_T=0.97, RELIEF_D=6.0)

def build(theta=90.0, native_only=False, stage=4, LU=None, PL_ABOVE=16.0, slot_below_centre=4.5, nut_af=None, **ov):
    p = {**P, **ov}
    af = nut_af or p["NUT_AF"]
    th = math.radians(theta)
    ledge_h = p["PCB_T"] - 0.2
    c_b = p["SERVO_FRONT"] + p["GAP"]                 # back face x at Y=0
    xF = c_b + p["PT"] / math.sin(th)                  # front face x at Y=0
    # plate-local frame: x_l = plate normal (camera side), y_l = up the plate, z = Z
    if LU is None:
        LU = 15.5 - p["BH"] / 2 if theta == 90 else 9.0   # board lower edge along the plate
    uc = LU + p["BH"] / 2
    if theta == 90:
        xF = c_b + p["PT"];
    u_top = uc + PL_ABOVE
    W = p["PL_W"]
    # --- local solids (front face at x_l = 0) ---
    plate = Pos(-p["PT"]/2, (u_top - (-40))/2 - 40, 0) * Box(p["PT"], u_top + 40, W)
    slot_bot = uc - slot_below_centre
    slot = Pos(-p["PT"]/2, (slot_bot + u_top + 5)/2, 0) * Box(p["PT"] + 0.02, u_top + 5 - slot_bot, p["SLOT_W"])
    plate = plate - slot
    zs = (-p["NOTCH_PITCH"]/2, p["NOTCH_PITCH"]/2)
    us = (uc - p["BH"]/2, uc + p["BH"]/2)
    bosses = None
    for u in us:
        for z in zs:
            c = Pos(p["BOSS_L"]/2, u, z) * Rot(0, 0, 90) * Cylinder(p["BOSS_D"]/2, p["BOSS_L"])
            # cylinder axis along x_l: Cylinder is along Z -> rotate about Y
            c = Pos(p["BOSS_L"]/2, u, z) * Rot(0, 90, 0) * Cylinder(p["BOSS_D"]/2, p["BOSS_L"])
            bosses = c if bosses is None else bosses + c
    # ledge under the board's lower edge: x_l 0..BOSS_L+ledge_h, y_l up to LU, z +-NOTCH_PITCH/2
    ledge_n = p["BOSS_L"] + ledge_h
    ledge = Pos(ledge_n/2, (LU - 40)/2 + 0, 0) * Box(ledge_n, LU + 40, p["NOTCH_PITCH"])
    local = plate + ledge if (native_only or stage<1) else plate + bosses + ledge
    # washer reliefs at the lower screws (cut ledge back to boss face)
    for z in (() if (native_only or stage<2) else zs):
        local = local - Pos((p["BOSS_L"] + ledge_n + 1)/2, LU, z) * Rot(0, 90, 0) * Cylinder(p["RELIEF_D"]/2, ledge_n - p["BOSS_L"] + 1)
        # keep boss: re-add the boss itself (relief only removes ledge outside boss face)
    local = local if (native_only or stage<1) else local + bosses
    # screw holes and nut pockets
    for u in (() if (native_only or stage<3) else us):
        for z in zs:
            local = local - Pos((p["BOSS_L"] - p["PT"] - 1)/2 , u, z) * Rot(0, 90, 0) * Cylinder(p["CAM_HOLE"]/2, p["BOSS_L"] + p["PT"] + 2)
            hexs = Pos(-p["PT"] - 0.5, u, z) * Rot(0, 90, 0) * extrude(RegularPolygon(af/math.sqrt(3), 6, major_radius=True, rotation=30), p["NUT_D"] + 0.5)
            if stage>=4: local = local - hexs
    # orient local into global: rotate about Z by alpha = theta - 90, translate to (xF, 0)
    alpha = theta - 90.0
    glob = Pos(xF, 0, 0) * Rot(0, 0, alpha) * local
    # clip to Y >= 0 (bed)
    glob = glob & Pos(0, 100, 0) * Box(400, 200, 200)
    # tab: polygon in XY following the front-face line, extruded in Z
    y3 = p["T"]
    x_front_top = xF + y3 / math.tan(th) if theta != 90 else xF
    zlo, zhi = -(p["SERVO_END"] - p["TAB_IN_GAP"]), p["TAB_OUT"]
    xmin = -p["PITCH"]/2 - 4
    with BuildSketch(Plane.XY) as sk:
        with BuildLine():
            Polyline((xmin, 0), (xF, 0), (x_front_top, y3), (xmin, y3), close=True)
        make_face()
    tab = Pos(0, 0, zlo) * extrude(sk.sketch, zhi - zlo)
    # gusset at Z +6..+9: triangle on the tab top and plate back face
    gz0, gz1 = p["TAB_OUT"] - p["T"], p["TAB_OUT"]
    xb3 = c_b + (y3 / math.tan(th) if theta != 90 else 0)       # back face x at tab top
    if theta == 90:
        pts = ((xb3, y3), (xb3 - p["GUS"], y3), (xb3, y3 + p["GUS"]))
    else:
        G, H = 8.0, 10.0
        pts = ((xb3 - G, y3), (xb3, y3), (xb3 + H*math.cos(th), y3 + H*math.sin(th)))
    with BuildSketch(Plane.XY) as sk2:
        with BuildLine():
            Polyline(*pts, close=True)
        make_face()
    gus = Pos(0, 0, gz0) * extrude(sk2.sketch, gz1 - gz0)
    # ear holes
    part = glob + tab + gus
    for x in (-p["PITCH"]/2, p["PITCH"]/2):
        part = part - Pos(x, y3/2, 0) * Rot(90, 0, 0) * Cylinder(p["HOLE_M3"]/2, y3 + 2)
    part = Pos(0, 0, 0) * part
    return part, dict(xF=xF, c_b=c_b, uc=uc, LU=LU, u_top=u_top, theta=theta)

if __name__ == "__main__":
    for name, th in (("rev 2.1", 90.0), ("45 deg", 45.0)):
        part, info = build(th, nut_af=4.3)
        print(name, round(part.volume, 3), len(part.solids()), "solid(s)")
