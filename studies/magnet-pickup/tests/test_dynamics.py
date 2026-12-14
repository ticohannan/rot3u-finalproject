"""Tether, heating and switching checks (DD-MAG MP-8..MP-10). Copyright (c) 2026, Tico Hannan. BSD-3-Clause."""
import math

import numpy as np

from magpick import dynamics


def test_pendulum_under_constant_acceleration():
    # undamped, constant a: swings about -atan(a/g) with that amplitude, so the peak angle is twice it
    t, th, om, fac = dynamics.swing(0.035, 10.0, 0.5, np.array([1e6]), t_end=2.0, damping_ratio=0.0)
    assert abs(np.abs(th).max() - 2 * math.atan(0.5 / 9.81)) < 1e-4


def test_swing_stays_small_load():
    t, th, om, fac = dynamics.swing(0.035, 0.1, 1.5, np.array([0.05, 0.1, 0.15]), t_end=3.0)
    assert fac.max() < 1.2 and th.shape[1] == 3


def test_release_time_and_decay():
    R, L, i0 = 22.7, 0.054, 0.247
    t = dynamics.release_time(i0, R, L, 0.25, clamp_volts=0.0)
    assert abs(t - L / R * math.log(2.0)) < 1e-9             # force ~ i^2: quarter force at half current
    assert dynamics.release_time(i0, R, L, 0.25, 12.7) < dynamics.release_time(i0, R, L, 0.25, 0.7)
    assert dynamics.turn_off(np.array([1.0]), i0, R, L)[0] == 0.0


def test_thermal_steady_state():
    t, T = dynamics.temperature_rise(1.0, 10.0, 1000.0, on_s=1e9, period_s=2e9, t_end=6000.0)
    assert abs(T[-1] - dynamics.steady_rise(1.0, 1000.0)) < 0.02 * T[-1]


def test_peel():
    assert abs(dynamics.peel_accel(0.6, 1.0, 6.0, 12.0) - 0.6 * 1.0 / (0.006 * 12.0)) < 1e-9
