"""Backlash and sag model driven by gravity torque (DD-GRAV GB-5, GB-6).

e_i = theta_actual - theta_commanded = -face_i * b_i / 2 - tau_i / k_i

face_i = sign(tau_i) while |tau_i| >= band_i; inside the band the last face is kept (history), because
gravity is too weak there to move the joint across its gap.

Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
import numpy as np


def predict_error(arm, tau_path, start_face=None):
    """Angle error (deg) along a path of holding torques (N x 5). start_face: the face assumed before
    the first sample outside the band (default 0 = gap centered)."""
    tau_path = np.atleast_2d(np.asarray(tau_path, float))
    face = np.zeros(tau_path.shape[1]) if start_face is None else np.asarray(start_face, float).copy()
    e = np.zeros_like(tau_path)
    for t, tau in enumerate(tau_path):
        outside = (np.abs(tau) >= arm.band_nm) & (tau != 0)
        face = np.where(outside, np.sign(tau), face)
        e[t] = -face * arm.b_deg / 2 - tau / arm.k_nm_per_deg
    return e


def loaded_face(arm, tau, j):
    """Which way the servo output pushes on joint j (0-based), in theta and in pulse terms."""
    if abs(tau) < arm.band_nm[j]:
        return "near zero: either face"
    s = np.sign(tau)
    th = "+theta" if s > 0 else "-theta"
    us = "+us" if s * np.sign(arm.USPD[j]) > 0 else "-us"
    side = "low" if s > 0 else "high"
    return f"servo pushes {th} ({us}); link rests on the {side}-theta face"


def corrected_command(arm, theta_desired_deg):
    """Feedforward for one pose: command theta_d - e(theta_d). Inside the band only the stiffness term
    is used. Returns (pulses, commanded theta*, predicted error)."""
    th = np.asarray(theta_desired_deg, float)
    tau = arm.gravity_torque(th)
    face = np.where(np.abs(tau) >= arm.band_nm, np.sign(tau), 0.0)
    e = -face * arm.b_deg / 2 - tau / arm.k_nm_per_deg
    cmd = th - e
    return arm.deg_to_us(cmd), cmd, e
