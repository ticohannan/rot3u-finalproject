"""Draw the bring-up guide's figures (SVG) from one script, so they can be changed and redrawn.

    python bringup/figures/make_figures.py            # writes the .svg files next to this script
    python bringup/figures/make_figures.py out_dir    # writes them somewhere else (the check does this)

Needs numpy and matplotlib. The drawings are schematic: the link lengths are Sir Pinch-a-lot's
(113, 104, 97, 174 mm) only so that the proportions look like a ROT3U arm.
Copyright (c) 2026 Tico Hannan. BSD-3-Clause, see LICENSE.
"""
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Arc, Circle, FancyArrowPatch, Polygon, Rectangle  # noqa: E402

plt.rcParams.update({"svg.hashsalt": "rot3u-bringup", "font.size": 10, "font.family": "DejaVu Sans"})

INK, PART, AXIS, MEAS, SOFT = "#222222", "#5b6770", "#1f6fb2", "#c8501e", "#9aa5ad"
D1, R2, R3, TIP = 113.0, 104.0, 97.0, 174.0
POSE = (65.0, -75.0, -50.0)          # shoulder, elbow, wrist pitch (deg), as the guide defines them


def arm_points(pose=POSE):
    """Shoulder, elbow, wrist and jaw-tip positions (mm) in the arm's vertical plane."""
    a2 = np.radians(pose[0]); a3 = a2 + np.radians(pose[1]); a4 = a3 + np.radians(pose[2])
    s = np.array([0.0, D1])
    e = s + R2 * np.array([np.cos(a2), np.sin(a2)])
    w = e + R3 * np.array([np.cos(a3), np.sin(a3)])
    t = w + TIP * np.array([np.cos(a4), np.sin(a4)])
    return s, e, w, t, (a2, a3, a4)


def new_axes(w=7.4, h=4.6, xlim=(-130, 330), ylim=(-45, 290)):
    fig, ax = plt.subplots(figsize=(w, h))
    ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal"); ax.axis("off")
    return fig, ax


def arrow(ax, p, q, color=INK, lw=1.2, style="-|>", ls="-", scale=10):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle=style, mutation_scale=scale, color=color, lw=lw, ls=ls,
                                 shrinkA=0, shrinkB=0, zorder=6))


def turn_arrow(ax, c, r, a0, a1, color=AXIS, lw=1.4, head=6.0):
    """Arc from angle a0 to a1 (deg, counter-clockwise positive) with an arrowhead at a1."""
    lo, hi = min(a0, a1), max(a0, a1)
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=lo, theta2=hi, color=color, lw=lw, zorder=6))
    end = np.radians(a1); d = np.sign(a1 - a0)
    p = np.array(c) + r * np.array([np.cos(end), np.sin(end)])
    tang = d * np.array([-np.sin(end), np.cos(end)])
    arrow(ax, p - 0.02 * head * tang, p + head * tang, color=color, lw=lw)


def draw_arm(ax, pose=POSE, labels=True):
    s, e, w, t, (a2, a3, a4) = arm_points(pose)
    ax.plot([-125, 325], [0, 0], color=INK, lw=1.2)                       # table
    ax.add_patch(Rectangle((-125, -9), 450, 9, color="#e9ecee", zorder=0))
    ax.add_patch(Rectangle((-62, 0), 124, 24, color=PART, zorder=2))      # base platform
    ax.add_patch(Rectangle((-22, 24), 44, 80, color=PART, alpha=0.75, zorder=2))   # waist servo and bracket
    for p, q in ((s, e), (e, w)):
        ax.plot(*zip(p, q), color=PART, lw=13, solid_capstyle="round", zorder=3)
    u = np.array([np.cos(a4), np.sin(a4)]); n = np.array([-u[1], u[0]])
    body = w + 95 * u                                                      # gripper body, then two jaws
    ax.plot(*zip(w, body), color=PART, lw=11, solid_capstyle="round", zorder=3)
    for sgn in (+1, -1):
        ax.plot(*zip(body + sgn * 12 * n, t + sgn * 5 * n), color=PART, lw=4, solid_capstyle="round", zorder=3)
    for p in (s, e, w):
        ax.add_patch(Circle(p, 8.5, fc="white", ec=AXIS, lw=2, zorder=5))
        ax.add_patch(Circle(p, 1.8, color=AXIS, zorder=6))
    return s, e, w, t, (a2, a3, a4)


def fig_arm_joints(out):
    fig, ax = new_axes(w=8.4, xlim=(-250, 400), ylim=(-50, 300))
    s, e, w, t, (a2, a3, a4) = draw_arm(ax)
    ax.plot([0, 0], [0, 285], color=AXIS, lw=1, ls=(0, (6, 4)), zorder=1)            # base axis
    ax.add_patch(Arc((0, 270), 60, 16, theta1=200, theta2=160, color=AXIS, lw=1.4))
    arrow(ax, (27.5, 267.5), (29.5, 271.5), color=AXIS)
    u = np.array([np.cos(a4), np.sin(a4)])
    ax.plot(*zip(w - 30 * u, t + 34 * u), color=AXIS, lw=1, ls=(0, (6, 4)), zorder=1)  # roll axis
    c = w + 52 * u
    ax.add_patch(Arc(c, 18, 52, angle=np.degrees(a4), theta1=110, theta2=70, color=AXIS, lw=1.4, zorder=7))
    note = dict(fontsize=9.5, color=INK, va="center")
    labels = [((-245, 262), (-38, 270), "Joint 1: base (channel 0)\nturns the whole arm about\nthe vertical axis"),
              ((-245, 150), s - [11, -2], "Joint 2: shoulder (channel 1)\nraises and lowers\nthe upper arm"),
              ((75, 275), e + [5, 9], "Joint 3: elbow (channel 2)\nfolds the forearm"),
              ((215, 235), w + [8, 6], "Joint 4: wrist pitch (channel 3)\ntips the gripper up and down"),
              ((250, 150), c + [12, 4], "Joint 5: wrist roll (channel 4)\nturns the gripper about\nits own long axis"),
              ((262, 62), t + [6, 14], "Gripper (channel 5)\nopens and closes the jaws")]
    for (tx, ty), tip, text in labels:
        ax.text(tx, ty, text, ha="left", **note)
        x0 = tx + 150 if tx < 0 else tx - 5
        ax.plot([x0, tip[0]], [ty, tip[1]], color=SOFT, lw=0.8, zorder=1)
    ax.text(-245, -32, "Side view. Joints 2, 3 and 4 turn about axes that point out of the page (level, across the arm).",
            fontsize=9, color=INK)
    fig.savefig(out / "arm-joints.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def dimension(ax, p, q, text, off, color=MEAS, tpos=0.5, toff=10):
    """Dimension line between p and q, pushed sideways by off (mm) along the left normal of p->q."""
    p, q = np.array(p, float), np.array(q, float)
    u = (q - p) / np.linalg.norm(q - p); n = np.array([-u[1], u[0]])
    a, b = p + off * n, q + off * n
    for x, y in ((p, a), (q, b)):
        ax.plot(*zip(x + np.sign(off) * 4 * n, y + np.sign(off) * 4 * n), color=color, lw=0.8)
    arrow(ax, a, b, color=color, style="<|-|>", scale=9)
    m = a + tpos * (b - a) + np.sign(off) * toff * n
    ax.text(*m, text, color=color, fontsize=9.5, ha="center", va="center",
            bbox=dict(fc="white", ec="none", pad=1.2), zorder=8)


def fig_link_lengths(out):
    fig, ax = new_axes(w=8.4, xlim=(-150, 560), ylim=(-50, 300))
    s, e, w, t, _ = draw_arm(ax)
    dimension(ax, (0, 0), s, "ARM_D1", 82, toff=30)
    dimension(ax, s, e, "ARM_R2", 30, toff=30)
    dimension(ax, e, w, "ARM_R3", 30, toff=14)
    dimension(ax, w, t, "ARM_TIP", 34, toff=34)
    rows = [("ARM_D1", "table top to the shoulder axis,\nstraight up"), ("ARM_R2", "shoulder axis to elbow axis"),
            ("ARM_R3", "elbow axis to wrist-pitch axis"),
            ("ARM_TIP", "wrist-pitch axis to the jaw tips,\nalong the gripper, jaws closed")]
    y = 250
    for name, text in rows:
        ax.text(345, y, name, fontsize=9.5, color=MEAS, va="top", fontweight="bold")
        ax.text(425, y, text, fontsize=9.5, color=INK, va="top")
        y -= 52 if "\n" in text else 36
    ax.text(-145, -32, "Each circle is a joint axis seen end-on. Put the ruler on the centers of two circles, touching the arm.",
            fontsize=9, color=INK)
    fig.savefig(out / "link-lengths.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def fig_angle_conventions(out):
    fig, ax = new_axes(xlim=(-130, 345), ylim=(-45, 300))
    s, e, w, t, (a2, a3, a4) = draw_arm(ax)
    d2, d3, d4 = np.degrees([a2, a3, a4])
    ref = dict(color=SOFT, lw=1, ls=(0, (5, 4)), zorder=1)
    ax.plot([s[0], s[0] + 95], [s[1], s[1]], **ref)                         # horizontal through the shoulder
    for p, a in ((e, a2), (w, a3)):                                          # each link extended past its joint
        ax.plot([p[0], p[0] + 85 * np.cos(a)], [p[1], p[1] + 85 * np.sin(a)], **ref)
    turn_arrow(ax, s, 52, 0, d2, color=MEAS)
    turn_arrow(ax, e, 46, d2, d3, color=MEAS)
    turn_arrow(ax, w, 50, d3, d4, color=MEAS)
    lab = dict(color=MEAS, fontsize=10, va="center")
    ax.text(s[0] + 60, s[1] + 26, "θ2 = +65°", **lab)
    ax.text(e[0] + 52, e[1] + 26, "θ3 = −75°", **lab)
    ax.text(w[0] + 50, w[1] - 46, "θ4 = −50°", **lab)
    ax.text(s[0] + 100, s[1], "level = 0°", fontsize=8.5, color=PART, va="center")
    ax.text(e[0] + 62, e[1] + 78, "upper arm\nextended", fontsize=8.5, color=PART, va="center", ha="center")
    ax.text(w[0] + 90, w[1] - 14, "forearm\nextended", fontsize=8.5, color=PART, va="center", ha="left")
    turn_arrow(ax, (-78, 232), 26, 200, 330, color=AXIS)
    ax.text(-118, 270, "positive = counter-clockwise\nin this view (lifting)", fontsize=9, color=AXIS, va="center")
    ax.text(-118, -27, "Shoulder: upper arm above level. Elbow: forearm against the upper arm's line. "
            "Wrist: gripper against the forearm's line.", fontsize=9, color=INK)
    fig.savefig(out / "angle-conventions.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def fig_pulse_to_angle(out):
    us0, uspd, lo, hi = 408.8, 10.625, 530, 2470        # Sir Pinch-a-lot's shoulder, calibration of 2026-10-11
    pts = [(30, 725), (90, 1380), (102, 1480)]
    fig, ax = plt.subplots(figsize=(7.4, 4.4))
    th = np.array([-10, 200])
    ax.plot(th, us0 + uspd * th, color=AXIS, lw=2, label="fitted line: pulse = US0 + USPD × angle")
    ax.plot(*zip(*pts), "o", color=MEAS, ms=7, zorder=5, label="measured points (pulse sent, angle read)")
    for y, txt in ((lo, "MIN: lowest pulse the joint may be sent (soft limit)"), (hi, "MAX: highest pulse the joint may be sent (soft limit)")):
        ax.axhline(y, color=PART, lw=1, ls=(0, (5, 4)))
        ax.text(197 if y == lo else -7, y + 24, txt, fontsize=8.5, color=PART, ha="right" if y == lo else "left")
    ax.plot([0], [us0], "s", color=INK, ms=6, zorder=6)
    ax.annotate("US0 = 408.8 µs\n(the line's pulse at 0°)", (0, us0), (22, 190), fontsize=9, color=INK,
                arrowprops=dict(arrowstyle="-", color=INK, lw=0.8))
    ax.plot([120, 160, 160], [us0 + uspd * 120, us0 + uspd * 120, us0 + uspd * 160], color=INK, lw=1)
    ax.text(163, us0 + uspd * 138, "USPD = 10.625 µs per degree\n(the slope; a minus sign means\nthe servo turns the other way)", fontsize=9, color=INK, va="center")
    ax.set_xlabel("joint angle (degrees), as the guide defines it"); ax.set_ylabel("pulse sent to the servo (µs)")
    ax.set_xlim(-10, 200); ax.set_ylim(150, 2700); ax.grid(color="#e4e7e9", lw=0.6); ax.set_axisbelow(True)
    ax.legend(loc="upper left", fontsize=8.5, frameon=False, bbox_to_anchor=(0.0, 0.88))
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    fig.savefig(out / "pulse-to-angle.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def fig_play_and_direction(out):
    fig, ax = plt.subplots(figsize=(7.4, 4.2))
    x = np.array([1422.0, 1478.0]); gap = 18.0; slope = 1 / 10.6
    up = slope * (x - 1450 - gap / 2); dn = slope * (x - 1450 + gap / 2)
    ax.plot(x, up, color=AXIS, lw=2); ax.plot(x, dn, color=MEAS, lw=2)
    ax.text(1462, -1.5, "arrived with the pulse going UP\n(from below)", color=AXIS, fontsize=9.5, ha="left", va="top")
    ax.text(1407, 2.4, "arrived with the pulse going DOWN\n(from above)", color=MEAS, fontsize=9.5, ha="left", va="bottom")
    xa, xb = 1450 - gap / 2, 1450 + gap / 2
    ax.annotate("", (xb, 0), (xa, 0), arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=1.1))
    ax.text(xb + 1.5, -0.2, "full gap, in µs\n= 2 × half dead band", fontsize=9, ha="left", va="top", color=INK)
    ya, yb = slope * (-gap / 2), slope * (gap / 2)
    ax.annotate("", (1450, yb), (1450, ya), arrowprops=dict(arrowstyle="<|-|>", color=INK, lw=1.1))
    ax.text(1448.5, yb + 0.25, "same pulse,\ntwo resting angles", fontsize=9, ha="right", va="bottom", color=INK)
    ax.set_xlabel("pulse commanded (µs)"); ax.set_ylabel("angle the joint rests at (degrees)")
    ax.set_xlim(1405, 1500); ax.set_ylim(-3.6, 3.6); ax.grid(color="#e4e7e9", lw=0.6); ax.set_axisbelow(True)
    for sp in ("top", "right"):
        ax.spines[sp].set_visible(False)
    ax.set_title("Play in a joint: where it stops depends on the side it came from", fontsize=10.5, loc="left")
    fig.savefig(out / "play-and-direction.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def fig_chord_method(out):
    fig, ax = plt.subplots(figsize=(7.4, 3.9))
    ax.set_aspect("equal"); ax.axis("off"); ax.set_xlim(-40, 330); ax.set_ylim(-70, 130)
    R = 250.0; a0, a1 = np.radians(-10.6), np.radians(10.6)
    c = np.array([0.0, 30.0])
    p0 = c + R * np.array([np.cos(a0), np.sin(a0)]); p1 = c + R * np.array([np.cos(a1), np.sin(a1)])
    ax.add_patch(Arc(c, 2 * R, 2 * R, theta1=-20, theta2=20, color=SOFT, lw=1, ls=(0, (4, 4))))
    for p in (p0, p1):
        ax.plot(*zip(c, p), color=PART, lw=5, solid_capstyle="round", alpha=0.85)
        ax.plot(*p, "x", color=MEAS, ms=10, mew=2.2, zorder=6)
    ax.add_patch(Circle(c, 8, fc="white", ec=AXIS, lw=2, zorder=5)); ax.add_patch(Circle(c, 1.8, color=AXIS, zorder=6))
    ax.plot(*zip(p0, p1), color=MEAS, lw=1.6)
    ax.text(p0[0] + 10, c[1], "chord c:\nruler between\nthe two marks", color=MEAS, fontsize=9.5, va="center")
    turn_arrow(ax, c, 70, np.degrees(a0), np.degrees(a1), color=AXIS)
    ax.text(c[0] + 78, c[1], "θ", color=AXIS, fontsize=12, va="center")
    mid = c + 0.55 * R * np.array([np.cos(a1), np.sin(a1)])
    ax.text(mid[0] - 10, mid[1] + 16, "R: joint axis to the mark", fontsize=9.5, color=INK, ha="center")
    ax.text(c[0] - 34, c[1] - 26, "joint axis", fontsize=9, color=AXIS)
    ax.text(-36, -62, "θ = 2 × asin( c / (2 × R) )     Example: c = 92 mm, R = 250 mm  →  θ = 21.2°",
            fontsize=10.5, color=INK)
    fig.savefig(out / "chord-method.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def fig_table_frame(out):
    fig, ax = plt.subplots(figsize=(7.4, 5.0))
    ax.set_aspect("equal"); ax.axis("off"); ax.set_xlim(-13, 21); ax.set_ylim(-15, 16.5)
    ax.add_patch(Rectangle((-9, -13.5), 28, 27, fc="#fbfbf7", ec=PART, lw=1))
    for g in range(-9, 20):
        ax.plot([g, g], [-13.5, 13.5], color="#e3e6e8", lw=0.5, zorder=0)
    for g in np.arange(-13, 14):
        ax.plot([-9, 19], [g, g], color="#e3e6e8", lw=0.5, zorder=0)
    arrow(ax, (0, 0), (4, 0), color=INK); arrow(ax, (0, 0), (0, 4), color=INK)
    ax.text(4.3, 0.0, "paper +x", fontsize=9.5, va="center"); ax.text(0, 4.5, "paper +y", fontsize=9.5, ha="center")
    ax.plot(0, 0, "o", color=INK, ms=4); ax.text(-0.3, 0.4, "paper origin (0, 0)", fontsize=9, va="bottom", ha="right")
    b = np.array([-6.0, -5.0])
    ax.add_patch(Rectangle(b - [3.4, 4.0], 6.8, 8.0, fc=PART, alpha=0.25, ec=PART))
    ax.add_patch(Circle(b, 0.45, fc="white", ec=AXIS, lw=2, zorder=5)); ax.plot(*b, "+", color=AXIS, ms=9, mew=1.6, zorder=6)
    ax.text(b[0] + 0.6, b[1] - 4.5, "robot base; its base axis\nis at (bx, by) on the paper\n(here −6, −5 cm)", fontsize=9, color=AXIS, ha="center", va="top")
    blk = np.array([9.0, 3.0])
    ax.add_patch(Rectangle(blk - 1.25, 2.5, 2.5, fc=MEAS, alpha=0.8, ec=INK))
    ax.text(blk[0] + 1.7, blk[1] + 1.2, "block centered\nat (9, 3)", fontsize=9, color=MEAS, va="bottom")
    ax.plot(*zip(b, blk), color=PART, lw=5, alpha=0.7, solid_capstyle="round")
    ax.plot([b[0], b[0] + 13.5], [b[1], b[1]], color=AXIS, lw=1, ls=(0, (5, 4)))
    ang = np.degrees(np.arctan2(blk[1] - b[1], blk[0] - b[0]))
    turn_arrow(ax, b, 3.0, 0, ang, color=AXIS, head=0.5)
    ax.text(b[0] + 3.5, b[1] + 0.9, "θ1", color=AXIS, fontsize=11)
    ax.text(b[0] + 13.8, b[1], "base x axis\n(θ1 = 0)", color=AXIS, fontsize=8.5, va="center")
    ax.text(-12.5, 14.6, "Top view. The grid paper is taped to the table; the robot must not move on it.", fontsize=9.5)
    fig.savefig(out / "table-frame.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


def fig_camera_on_gripper(out):
    fig, ax = plt.subplots(figsize=(7.4, 3.9))
    ax.set_aspect("equal"); ax.axis("off"); ax.set_xlim(-190, 190); ax.set_ylim(-62, 110)
    ax.add_patch(Rectangle((-175, -20), 95, 40, color=PART, alpha=0.85))            # gripper servo and body
    ax.add_patch(Polygon([(-80, 16), (0, 5), (0, -5), (-80, -16)], color=PART, alpha=0.6))   # jaws, side view
    ax.plot([-185, 150], [0, 0], color=AXIS, lw=1, ls=(0, (6, 4)))
    ax.plot(0, 0, "o", color=MEAS, ms=6, zorder=6)
    ax.text(4, -13, "grasp point\n(origin of frame 5)", fontsize=9, color=MEAS, va="top")
    arrow(ax, (0, 0), (62, 0), color=AXIS, lw=1.6); ax.text(66, 4, "z5: forward, the way\nthe jaws point", fontsize=9, color=AXIS, va="bottom")
    arrow(ax, (0, 0), (0, 52), color=AXIS, lw=1.6); ax.text(4, 54, "x5: up", fontsize=9, color=AXIS)
    ax.text(-186, 92, "y5: to the robot's right (into the page in this view)", fontsize=9, color=AXIS, va="center")
    cam = np.array([-55.0, 35.0])
    ax.add_patch(Rectangle(cam - [16, 13], 16, 26, fc="#3a4a55", ec=INK))            # camera board
    ax.add_patch(Rectangle(cam - [0, 7], 9, 14, fc="#3a4a55", ec=INK))               # lens
    lens = cam + [9, 0]
    ax.add_patch(Polygon([lens, lens + [150, 62], lens + [150, -62]], color="#f2c94c", alpha=0.22, zorder=0))
    ax.plot(*lens, "o", color=INK, ms=4, zorder=7)
    ax.text(cam[0] - 20, cam[1] + 22, "camera", fontsize=9.5, ha="right")
    dimension(ax, (lens[0], 0), lens, "up", -20, toff=12)
    dimension(ax, lens + [0, 30], (0, lens[1] + 30), "behind (negative forward)", 0.01, toff=10)
    ax.plot([0, 0], [52, lens[1] + 34], color=MEAS, lw=0.8)
    ax.plot([lens[0], lens[0]], [lens[1], lens[1] + 34], color=MEAS, lw=0.8)
    ax.text(-186, -52, "pos_5 = (up, right, forward) of the lens center, in mm, measured from the grasp point "
            "with the gripper level and roll at 0.", fontsize=9)
    fig.savefig(out / "camera-on-gripper.svg", facecolor="white", bbox_inches="tight", metadata={"Date": None}); plt.close(fig)


FIGURES = [fig_arm_joints, fig_link_lengths, fig_angle_conventions, fig_pulse_to_angle, fig_play_and_direction,
           fig_chord_method, fig_table_frame, fig_camera_on_gripper]


def main(out_dir=None):
    out = Path(out_dir) if out_dir else Path(__file__).resolve().parent
    out.mkdir(parents=True, exist_ok=True)
    for f in FIGURES:
        f(out)
    return sorted(p.name for p in out.glob("*.svg"))


if __name__ == "__main__":
    print("\n".join(main(sys.argv[1] if len(sys.argv) > 1 else None)))
