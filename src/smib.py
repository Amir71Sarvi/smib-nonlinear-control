"""
Single-machine infinite-bus (SMIB) model, controllers and performance metrics.

Swing equation (per unit):
    d(delta)/dt = omega
    d(omega)/dt = (P_M - Pmax*sin(delta) - D*omega + u) / M

A flood-induced outage is modeled as a sudden drop of Pmax from PMAX_PRE = 1.8
to a smaller post-outage value. The rotor angle cannot jump, so every run starts
at the pre-outage equilibrium (DELTA_0, 0) and the new target is
delta* = arcsin(P_M / Pmax).

Controllers (see README, Section 2.3 and 2.4):
    "open" : u = 0
    "A"    : u = -k*omega                                  (speed feedback)
    "B"    : u = -k*omega - k_delta*(delta - delta*)       (speed + angle feedback)
    "FL"   : u = Pmax*sin(delta) - P_M + D*omega
                 + M*(-k1*(delta - delta*) - k2*omega)     (feedback linearization)

All scripts in ../scripts import this module, so the model is defined only here.
"""

import numpy as np
from scipy.integrate import solve_ivp

# ---------------- System parameters (Table 1 of the report) ----------------
H = 5.0                          # inertia constant [s]
OMEGA_S = 2 * np.pi * 60         # synchronous speed [rad/s]
M = 2 * H / OMEGA_S              # inertia coefficient (= 0.02653)
P_M = 0.8                        # mechanical power [pu]
D = 0.0                          # damping (baseline: none)
PMAX_PRE = 1.8                   # maximum power before the flood [pu]
DELTA_0 = np.arcsin(P_M / PMAX_PRE)   # pre-outage equilibrium = initial angle (26.39 deg)

# ---------------- Baseline controller gains ----------------
K = 0.1                          # speed-feedback gain (Controllers A and B)
K_DELTA = 2.0                    # angle-feedback gain (Controller B); global result needs K_DELTA > Pmax
FL_POLES = (-3.0, -3.0)          # closed-loop poles for feedback linearization

# ---------------- Outage scenarios (Table 2 of the report) ----------------
SCENARIOS = [("Mild", 1.4), ("Severe", 1.0), ("Near-critical", 0.9),
             ("Pushed", 0.802), ("Critical", 0.7)]

CASES = ("open", "A", "B", "FL")


def equilibrium(pmax):
    """Stable post-outage equilibrium delta* [rad]. Exists only if Pmax > P_M."""
    if pmax <= P_M:
        raise ValueError(f"Pmax = {pmax} <= P_M = {P_M}: no equilibrium exists.")
    return np.arcsin(P_M / pmax)


def fl_gains(poles):
    """Gains k1, k2 that place the poles of  y'' + k2*y' + k1*y = 0  at `poles`.

    (s - s1)(s - s2) = s^2 - (s1 + s2) s + s1*s2   ->   k1 = s1*s2,  k2 = -(s1 + s2).
    Works for real poles, e.g. (-3, -3), and complex pairs, e.g. (-3+3j, -3-3j).
    """
    s1, s2 = poles
    return float(np.real(s1 * s2)), float(np.real(-(s1 + s2)))


def control(case, delta, omega, pmax, k=K, k_delta=K_DELTA, poles=FL_POLES):
    """Control input u [pu]. Works on scalars and on numpy arrays."""
    if case == "open":
        return np.zeros_like(np.asarray(omega, dtype=float))
    if case == "A":
        return -k * omega
    delta_star = equilibrium(pmax)          # B and FL need the post-outage target
    if case == "B":
        return -k * omega - k_delta * (delta - delta_star)
    if case == "FL":
        k1, k2 = fl_gains(poles)
        alpha = pmax * np.sin(delta) - P_M + D * omega    # cancels the nonlinearity
        v = -k1 * (delta - delta_star) - k2 * omega       # pole placement on y'' = v
        return alpha + M * v                              # beta(x) = M
    raise ValueError(f"Unknown case {case!r}; use one of {CASES}.")


def swing(t, x, case, pmax, k, k_delta, poles):
    """Right-hand side of the closed-loop swing equation, x = [delta, omega]."""
    delta, omega = x
    u = control(case, delta, omega, pmax, k, k_delta, poles)
    return [omega, (P_M - pmax * np.sin(delta) - D * omega + u) / M]


def simulate(case, pmax, T=20.0, n_points=20001, k=K, k_delta=K_DELTA,
             poles=FL_POLES, rtol=1e-10, atol=1e-10):
    """Simulate the outage from (DELTA_0, 0) and return t, delta, omega, u.

    delta and omega are in rad and rad/s; u is recomputed from the solution.
    """
    t_eval = np.linspace(0.0, T, n_points)
    sol = solve_ivp(swing, (0.0, T), [DELTA_0, 0.0],
                    args=(case, pmax, k, k_delta, poles),
                    t_eval=t_eval, rtol=rtol, atol=atol)
    delta, omega = sol.y
    u = control(case, delta, omega, pmax, k, k_delta, poles)
    return sol.t, delta, omega, u


def metrics(t, delta, u, pmax):
    """Performance metrics used in the report (Section 3).

    Returns a dict with
        outcome : "settles", "sustained oscillation", "loses synchronism" or
                  "no equilibrium (loses synchronism)"
        os      : overshoot (delta_peak - delta*) / (delta* - delta_0) * 100 [%], or None
        ts      : 2% settling time [s], or None if it never settles in the run
        u_max   : peak |u| [pu]
    Loss of synchronism means delta passed 180 deg (pole slipping).
    """
    u_max = float(np.max(np.abs(u)))
    if pmax <= P_M:
        return dict(outcome="no equilibrium (loses synchronism)", os=None, ts=None, u_max=u_max)
    if np.max(delta) > np.pi:
        return dict(outcome="loses synchronism", os=None, ts=None, u_max=u_max)

    delta_star = equilibrium(pmax)
    jump = delta_star - DELTA_0
    os = max(0.0, (np.max(delta) - delta_star) / jump * 100)
    outside = np.where(np.abs(delta - delta_star) > 0.02 * abs(jump))[0]
    if len(outside) == 0:
        ts = 0.0
    elif outside[-1] == len(t) - 1:
        ts = None                                  # still outside the band at the end
    else:
        ts = float(t[outside[-1] + 1])
    outcome = "settles" if ts is not None else "sustained oscillation"
    return dict(outcome=outcome, os=float(os), ts=ts, u_max=u_max)
