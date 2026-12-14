"""Figures for the flip analysis (DD-GRAV GB-9). matplotlib, Agg backend, PNG output.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np

from .paths import go_sequence, sweep, tau4_vs_approach, zero_crossings, C1, C2, APPROACH_LIST

INK, INK2, GRID, SURF = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
BLUE, ORANGE, RED, BAND = "#2a78d6", "#eb6834", "#e34948", "#f0efec"


def _style(ax):
    ax.set_facecolor(SURF)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(axis="y", color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def _torque_panel(ax, x, y, band, title, xlabel=None, color=BLUE, label_flips=True):
    _style(ax)
    ax.axhspan(-band, band, color=BAND, zorder=0)
    ax.axhline(0, color=INK2, lw=0.8)
    ax.plot(x, y, color=color, lw=2)
    zc = zero_crossings(x, y)
    for z in zc:
        ax.plot(z, 0, "o", ms=8, mfc="white", mec=INK, mew=1.5, zorder=5)
        if label_flips:
            ax.annotate(f"flip at {z:.1f}°", (z, 0), xytext=(6, 8), textcoords="offset points", fontsize=8, color=INK)
    ax.set_title(title, loc="left", fontsize=9.5, color=INK)
    ax.set_ylabel("N·m", fontsize=8, color=INK2)
    if xlabel:
        ax.set_xlabel(xlabel, fontsize=8, color=INK2)
    return zc


def fig_go_sequence(arm, out, go=None):
    go = go or go_sequence(arm)
    x = np.arange(len(go["q"]))
    names = ["joint 2 shoulder", "joint 3 elbow", "joint 4 wrist pitch", "joint 5 roll"]
    fig, axs = plt.subplots(4, 1, figsize=(10, 8), sharex=True, facecolor=SURF)
    for jj, ax in enumerate(axs):
        j = jj + 1
        zc = _torque_panel(ax, x, go["tau"][:, j], arm.band_nm[j], "", label_flips=False)
        ax.set_title(names[jj] + (f": {len(zc)} flip(s)" if zc else ": no flip"), loc="left", fontsize=9.5, color=INK)
        for e in go["edges"][1:-1]:
            ax.axvline(e, color=GRID, lw=1, zorder=0)
    for k, name in enumerate(go["labels"]):
        axs[-1].text((go["edges"][k] + go["edges"][k + 1]) / 2, -0.25, name, transform=axs[-1].get_xaxis_transform(),
                     ha="center", va="top", fontsize=8, color=INK2)
    axs[-1].set_xticks([])
    fig.suptitle(f"Holding torque along an ik_demo pick and place (block at [15, 0], tower at [5, 5], "
                 f"approach {go['psi']}°, 15 g block while carried)", x=0.01, ha="left", fontsize=10.5, color=INK)
    fig.text(0.01, 0.005, "Gray band = near-zero band (placeholder). Open circle = sign change = backlash flip. "
             "Joint 1 (vertical axis) carries no gravity torque.", fontsize=8, color=INK2)
    fig.tight_layout(rect=(0, 0.03, 1, 0.97))
    fig.savefig(out, dpi=130)
    plt.close(fig)
    return go


def fig_tau4_vs_approach(arm, out):
    phi = np.linspace(-150, 60, 421)
    fig, ax = plt.subplots(figsize=(10, 3.8), facecolor=SURF)
    _style(ax)
    ax.axvspan(min(APPROACH_LIST), max(APPROACH_LIST), color="#eef4fc", zorder=0)
    ax.text(np.mean(APPROACH_LIST), 0.135, "ik_demo approach list\n(-90 to -55)", ha="center", fontsize=8, color=INK2)
    ax.axhspan(-arm.band_nm[3], arm.band_nm[3], color=BAND, zorder=0)
    ax.axhline(0, color=INK2, lw=0.8)
    flips = {}
    for roll, col, lab in ((0, BLUE, "roll A (theta5* = 0, gripper servo up)"),
                           (180, ORANGE, "roll B (theta5* = 180, servo toward the table)")):
        t = tau4_vs_approach(arm, phi, roll)
        ax.plot(phi, t, color=col, lw=2, label=lab)
        flips[roll] = zero_crossings(phi, t)
        for z in flips[roll]:
            ax.plot(z, 0, "o", ms=8, mfc="white", mec=col, mew=1.8, zorder=5)
            ax.annotate(f"{z:.1f}°", (z, 0), xytext=(4, -14 if roll else 8), textcoords="offset points", fontsize=8, color=INK)
    ax.set_xlabel("gripper approach angle phi = theta2* + theta3* + theta4* (deg; -90 = straight down)", fontsize=8, color=INK2)
    ax.set_ylabel("tau4 (N·m)", fontsize=8, color=INK2)
    ax.legend(frameon=False, fontsize=8, loc="lower right")
    ax.set_title("Wrist pitch: the flip sits at straight down. Positive = servo holds the gripper up",
                 loc="left", fontsize=10, color=INK)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)
    return flips


def fig_joint_maps(arm, out, go_q, psi=-75):
    lo, hi = arm.joint_limits_deg()
    t2 = np.linspace(lo[1], hi[1], 160)
    t3 = np.linspace(lo[2], hi[2], 140)
    T = np.full((2, len(t3), len(t2)), np.nan)
    for a, y in enumerate(t3):
        for b, x in enumerate(t2):
            t4 = psi - x - y
            if lo[3] <= t4 <= hi[3]:
                T[:, a, b] = arm.gravity_torque([0, x, y, t4, 0])[1:3]
    cmap = ListedColormap([RED, BAND, BLUE])
    fig, axs = plt.subplots(1, 2, figsize=(11, 4.6), facecolor=SURF, sharey=True)
    for j, ax in enumerate(axs):
        ax.set_facecolor(SURF)
        band = arm.band_nm[j + 1]
        cls = np.where(np.isnan(T[j]), np.nan, np.where(T[j] > band, 2, np.where(T[j] < -band, 0, 1)))
        ax.pcolormesh(t2, t3, cls, cmap=cmap, vmin=-0.5, vmax=2.5, shading="auto")
        ax.plot(go_q[:, 1], go_q[:, 2], color=INK, lw=1.6)
        ax.text(go_q[60, 1] + 3, go_q[60, 2], "pick-and-place path (carry leg leaves -75°)", fontsize=8, color=INK)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)
        ax.tick_params(colors=INK2, labelsize=8)
        ax.set_xlabel("theta2* shoulder (deg)", fontsize=8, color=INK2)
        ax.set_title(f"tau{j + 2} {'shoulder' if j == 0 else 'elbow'}", loc="left", fontsize=9.5, color=INK)
    axs[0].set_ylabel("theta3* elbow (deg)", fontsize=8, color=INK2)
    fig.legend(handles=[Patch(color=BLUE, label="servo pushes +theta"), Patch(color=BAND, label="near-zero band"),
                        Patch(color=RED, label="servo pushes -theta (flipped)")],
               loc="lower center", ncol=3, frameon=False, fontsize=8.5)
    fig.suptitle(f"Shoulder and elbow load face over the soft-limit box, approach {psi}°, roll A "
                 "(blank = wrist out of range)", x=0.01, ha="left", fontsize=10, color=INK)
    fig.tight_layout(rect=(0, 0.06, 1, 0.95))
    fig.savefig(out, dpi=130)
    plt.close(fig)


def fig_test_sweeps(arm, out):
    a, _, T1 = sweep(arm, C1)
    w, _, T2 = sweep(arm, C2, roll_deg=180.0, n=200)
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.6), facecolor=SURF)
    f = {"C1_tau2": _torque_panel(axs[0], a, T1[:, 1], arm.band_nm[1], "C1 shoulder sweep: tau2", "theta2* (deg)"),
         "C1_tau3": _torque_panel(axs[1], a, T1[:, 2], arm.band_nm[2], "C1 shoulder sweep: tau3", "theta2* (deg)"),
         "C2_tau4_rollB": _torque_panel(axs[2], w, T2[:, 3], arm.band_nm[3], "C2 wrist sweep, roll B: tau4", "theta4* (deg)")}
    fig.suptitle("Flip-test sweeps (C1: theta3* = -30, theta4* = -45, roll A;  C2: theta2* = 70, theta3* = -80, roll B)",
                 x=0.01, ha="left", fontsize=10, color=INK)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)
    return f
