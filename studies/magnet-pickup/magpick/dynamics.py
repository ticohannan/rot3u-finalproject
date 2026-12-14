"""Tether swing, coil heating and coil switching (DD-MAG MP-8..MP-10).

Small lumped models: a pendulum on a moving pivot, one thermal mass cooled by still air, and an
R-L circuit with a clamp. SI units unless a name says otherwise.
Copyright (c) 2026, Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations

import math

import numpy as np

G = 9.81


# --------------------------------------------------------------------------- tether
def pivot_accel(t, speed, accel, travel):
    """Acceleration of the gripper (m/s^2) at time t for a straight move: ramp up, cruise, ramp
    down. t and travel may be arrays (they broadcast)."""
    t = np.asarray(t, float)
    travel = np.asarray(travel, float)
    t_ramp = np.where(speed ** 2 / accel > travel, np.sqrt(travel / accel), speed / accel)
    t_cruise = np.maximum(0.0, (travel - accel * t_ramp ** 2) / speed)
    a = np.where((t >= 0) & (t < t_ramp), accel, 0.0)
    return a - np.where((t >= t_ramp + t_cruise) & (t < 2 * t_ramp + t_cruise), accel, 0.0)


def move_time(speed, accel, travel):
    travel = np.asarray(travel, float)
    t_ramp = np.where(speed ** 2 / accel > travel, np.sqrt(travel / accel), speed / accel)
    return 2 * t_ramp + np.maximum(0.0, (travel - accel * t_ramp ** 2) / speed)


def swing(length_m, speed, accel, travel, t_end=4.0, damping_ratio=0.02, dt=5e-4):
    """Pendulum of length `length_m` (pivot at the gripper, mass at the load's centre of mass)
    during one straight move; `travel` may be an array of move lengths (m), solved together.
    Returns t, angle (rad), angular rate, and the load factor: the pull along the tether divided by
    the load's weight (what the magnet joint must carry). Arrays are (time, ...travel)."""
    w0 = math.sqrt(G / length_m)
    travel = np.asarray(travel, float)

    def rhs(t, th, om):
        a = pivot_accel(t, speed, accel, travel)
        return om, -(G / length_m) * np.sin(th) - (a / length_m) * np.cos(th) - 2 * damping_ratio * w0 * om

    n = int(round(t_end / dt)) + 1
    t = np.arange(n) * dt
    th = np.zeros((n,) + travel.shape)
    om = np.zeros_like(th)
    for k in range(n - 1):                       # classical Runge-Kutta, fixed step
        a1, b1 = rhs(t[k], th[k], om[k])
        a2, b2 = rhs(t[k] + dt / 2, th[k] + dt / 2 * a1, om[k] + dt / 2 * b1)
        a3, b3 = rhs(t[k] + dt / 2, th[k] + dt / 2 * a2, om[k] + dt / 2 * b2)
        a4, b4 = rhs(t[k] + dt, th[k] + dt * a3, om[k] + dt * b3)
        th[k + 1] = th[k] + dt / 6 * (a1 + 2 * a2 + 2 * a3 + a4)
        om[k + 1] = om[k] + dt / 6 * (b1 + 2 * b2 + 2 * b3 + b4)
    a = pivot_accel(t.reshape((n,) + (1,) * travel.ndim), speed, accel, travel)
    factor = (G * np.cos(th) - a * np.sin(th) + length_m * om ** 2) / G
    return t, th, om, factor


def peel_accel(force_N, contact_radius_mm, load_g, com_below_contact_mm):
    """Sideways acceleration (m/s^2) at which a load held on a small flat contact starts to tip off
    a magnet that cannot swing: holding force x contact radius = load x acceleration x lever."""
    return force_N * contact_radius_mm / (load_g * 1e-3 * com_below_contact_mm)


# --------------------------------------------------------------------------- heating
def thermal_parameters(mass_g, surface_mm2, h=12.0, c=0.45):
    """Heat capacity (J/K) and loss (W/K) of a small magnet in still air.
    h: combined convection + radiation, W/(m^2 K), about 10-15 for a part this size (assumption).
    c: specific heat of the steel-copper mix, J/(g K)."""
    return mass_g * c, h * surface_mm2 * 1e-6


def temperature_rise(power_W, mass_g, surface_mm2, on_s, period_s, t_end=1800.0, h=12.0, c=0.45, n=3600):
    """Temperature rise (K) over time for a magnet switched on for on_s every period_s."""
    C, hA = thermal_parameters(mass_g, surface_mm2, h, c)
    t = np.linspace(0.0, t_end, n)
    dt = t[1] - t[0]
    T = np.zeros(n)
    for k in range(1, n):
        on = (t[k] % period_s) < on_s
        T[k] = T[k - 1] + dt * ((power_W if on else 0.0) - hA * T[k - 1]) / C
    return t, T


def steady_rise(power_W, surface_mm2, duty=1.0, h=12.0):
    return duty * power_W / (h * surface_mm2 * 1e-6)


def cylinder_surface_mm2(d, height):
    return math.pi * d * height + 2 * math.pi * (d / 2) ** 2


# --------------------------------------------------------------------------- switching
def turn_on(t, volts, R, L):
    return volts / R * (1 - np.exp(-np.asarray(t) * R / L))


def turn_off(t, i0, R, L, clamp_volts=0.7):
    """Coil current after the switch opens, with a clamp across the coil (diode: 0.7 V; diode plus
    zener: 0.7 + Vz). L di/dt = -(R i + Vclamp) until the current reaches zero."""
    t = np.asarray(t, float)
    i = (i0 + clamp_volts / R) * np.exp(-t * R / L) - clamp_volts / R
    return np.maximum(i, 0.0)


def release_time(i0, R, L, force_ratio, clamp_volts=0.7):
    """Time (s) for the force to fall from its holding value to `force_ratio` of it (for example
    weight / holding force), taking force proportional to current squared."""
    i_target = i0 * math.sqrt(force_ratio)
    return L / R * math.log((i0 + clamp_volts / R) / (i_target + clamp_volts / R))


def stored_energy(i0, L):
    return 0.5 * L * i0 ** 2
