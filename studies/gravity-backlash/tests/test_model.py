"""DD-GRAV GB-1 to GB-4: arm file, kinematics, gravity torque. Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import copy
import json
import tempfile
from pathlib import Path

import numpy as np

from gravbacklash import ArmModel

ARM = Path(__file__).resolve().parent.parent / "arms" / "rot3u_sir_pinch_a_lot_revB.json"


def arm():
    return ArmModel(ARM)


def test_arm_file_format():
    """GB-1: every arm file in arms/ loads and has the required fields and units."""
    for f in sorted(ARM.parent.glob("*.json")):
        a = ArmModel(f)
        d = json.loads(f.read_text())
        assert d["units"]["mass"] == "kg" and d["units"]["length"] == "m"
        assert a.link_mass.shape == (5,) and np.all(a.link_mass > 0)
        assert a.link_com.shape == (5, 3) and np.all(np.abs(a.link_com) < 0.5)
        for L in d["links"]:
            I = np.array(L["inertia_about_com"])
            assert I.shape == (3, 3) and np.allclose(I, I.T, atol=1e-12)
            assert np.all(np.linalg.eigvalsh(I) > 0)
        assert all(len(d["backlash"][k]) == 5 for k in ("b_deg", "k_nm_per_deg", "band_nm"))


def test_arm_file_rejects_wrong_format():
    """GB-1: a file without the format tag is refused."""
    d = json.loads(ARM.read_text())
    bad = copy.deepcopy(d)
    bad["format"] = "something else"
    with tempfile.TemporaryDirectory() as t:
        p = Path(t) / "bad.json"
        p.write_text(json.dumps(bad))
        try:
            ArmModel(p)
        except ValueError:
            return
    raise AssertionError("wrong format accepted")


def test_forward_kinematics_matches_dh_document():
    """GB-2: grasp point at home (371, 0, 113) mm and at the worked pose (15.5, 15.5, -2.26) mm."""
    a = arm()
    assert np.allclose(a.frames([0, 0, 0, 0, 0])[5][:3, 3] * 1000, [371, 0, 113], atol=1e-9)
    assert np.allclose(a.frames([45, 45, -90, -90, -90])[5][:3, 3] * 1000, [15.5, 15.5, -2.258], atol=1e-3)


def test_hand_calculation_home():
    """GB-3: home pose against the hand calculation in docs/method.md section 2."""
    assert np.allclose(arm().gravity_torque([0, 0, 0, 0, 0]), [0.0, 0.7922, 0.4111, 0.1446, 0.0156], atol=5e-4)


def test_hand_calculation_worked_pose():
    """GB-3: worked pose [45, 45, -90, -90, -90] against the hand calculation."""
    assert np.allclose(arm().gravity_torque([45, 45, -90, -90, -90]),
                       [0.0, 0.3392, 0.0695, -0.1177, -0.0103], atol=5e-4)


def test_jacobian_equals_potential_gradient():
    """GB-3: J^T m g agrees with dP/dq at random poses."""
    a = arm()
    rng = np.random.default_rng(0)
    for _ in range(100):
        q = rng.uniform(-180, 180, 5)
        assert np.max(np.abs(a.gravity_torque(q) - a.gravity_torque_numeric(q))) < 1e-6


def test_base_joint_carries_no_gravity_torque():
    """GB-3: joint 1 has a vertical axis."""
    a = arm()
    rng = np.random.default_rng(1)
    for _ in range(50):
        assert abs(a.gravity_torque(rng.uniform(-180, 180, 5))[0]) < 1e-12


def test_payload_adds_its_own_torque():
    """GB-4: 100 g at the grasp point adds m g times its horizontal lever to each pitch joint."""
    a = arm()
    t0 = a.gravity_torque([0, 0, 0, 0, 0])
    a.set_payload(0.1)
    t1 = a.gravity_torque([0, 0, 0, 0, 0])
    lever = np.array([0.371, 0.267, 0.170])          # o5 from the shoulder, elbow and wrist axes
    assert np.allclose(t1[1:4] - t0[1:4], 0.1 * 9.81 * lever, atol=1e-9)
    a.set_payload(0.0)
    assert np.allclose(a.gravity_torque([0, 0, 0, 0, 0]), t0)


def test_limits_from_calibration():
    """GB-4: soft limits in degrees from the pulse limits (robot_config.h, 2026-10-11)."""
    lo, hi = arm().joint_limits_deg()
    assert np.allclose(lo, [-86.74, 11.41, -145.67, -85.55, 0.0], atol=0.01)
    assert np.allclose(hi, [91.22, 193.995, -17.08, -0.945, 180.0], atol=0.01)
