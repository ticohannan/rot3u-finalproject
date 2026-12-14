"""DD-GRAV GB-5 to GB-8: backlash model, paths and flip positions. Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
from pathlib import Path

import numpy as np

from gravbacklash import ArmModel, predict_error, corrected_command, loaded_face
from gravbacklash.paths import go_sequence, tau4_vs_approach, sweep, zero_crossings, ik_front_up, C1, C2, lowest_point_mm

ARM = Path(__file__).resolve().parent.parent / "arms" / "rot3u_sir_pinch_a_lot_revB.json"


def arm():
    return ArmModel(ARM)


def test_error_sign_and_hysteresis():
    """GB-5: positive torque puts the link on the low face; inside the band the last face is kept."""
    a = arm()
    b, k = a.b_deg[1], a.k_nm_per_deg[1]
    tau = np.zeros((4, 5))
    tau[:, 1] = [0.3, 0.01, -0.01, -0.3]          # band 0.02: the middle two keep the + face
    e = predict_error(a, tau)[:, 1]
    assert np.allclose(e, [-b / 2 - 0.3 / k, -b / 2 - 0.01 / k, -b / 2 + 0.01 / k, b / 2 + 0.3 / k])


def test_corrected_command_cancels_the_error():
    """GB-6: commanding theta_d - e(theta_d) gives theta_d back when the error is re-evaluated there."""
    a = arm()
    q = np.array([10, 60, -70, -60, 0], float)
    us, cmd, e = corrected_command(a, q)
    assert np.allclose(cmd + e, q)
    assert np.allclose(us, a.deg_to_us(cmd))
    assert "low-theta" in loaded_face(a, a.gravity_torque(q)[1], 1)


def test_ik_round_trip():
    """GB-7: the IK lands the grasp point where asked."""
    a = arm()
    q = ik_front_up(a, 200.0, 30.0, 12.5, -75)
    assert q is not None
    assert np.allclose(a.frames(q)[5][:3, 3] * 1000, [200, 30, 12.5], atol=1e-6)


def test_pick_and_place_does_not_flip():
    """GB-8: on the reference pick and place no pitch joint changes face (docs/method.md section 3)."""
    go = go_sequence(arm())
    assert go["psi"] == -75
    tau = go["tau"]
    assert np.all(tau[:, 1:4] > 0.02)
    assert np.all(np.abs(tau[:, 4]) < 0.01)


def test_wrist_flip_at_straight_down():
    """GB-8: tau4 crosses zero at phi -93.3 (roll A) and -81.8 (roll B)."""
    phi = np.linspace(-150, 60, 2101)
    assert np.allclose(zero_crossings(phi, tau4_vs_approach(arm(), phi, 0)), [-93.3], atol=0.1)
    assert np.allclose(zero_crossings(phi, tau4_vs_approach(arm(), phi, 180)), [-81.8], atol=0.1)


def test_flip_test_sweeps():
    """GB-8: C1 flips tau2 at 112.6 and tau3 at 134.7; C2 (roll B) flips tau4 at -71.8; both clear the table."""
    a = arm()
    ang, q1, t1 = sweep(a, C1, n=1401)
    assert np.allclose(zero_crossings(ang, t1[:, 1]), [112.6], atol=0.1)
    assert np.allclose(zero_crossings(ang, t1[:, 2]), [134.7], atol=0.1)
    w, q2, t2 = sweep(a, C2, roll_deg=180.0, n=1001)
    assert np.allclose(zero_crossings(w, t2[:, 3]), [-71.8], atol=0.1)
    assert min(lowest_point_mm(a, q) for q in q1) > 50
    assert min(lowest_point_mm(a, q) for q in q2) > 20
