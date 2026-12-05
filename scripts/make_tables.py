"""
Regenerate Tables 2, 3 and 4 of the report.

Usage (from the repository root):
    python scripts/make_tables.py

Prints each table and writes it to results/ as CSV and as Markdown:
    table2_scenarios     outage scenarios, post-outage equilibria and their open-loop eigenvalues
    table3_metrics       outcome, overshoot, settling time, peak effort (all controllers)
    table4_fl_poles      feedback linearization at Pmax = 0.802 for several pole choices
"""

import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import numpy as np

import smib

OUT = ROOT / "results"
T_MET = 20.0                     # metrics are computed from 20 s runs
LAB = {"open": "Open loop", "A": "A", "B": "B", "FL": "FL"}


def fmt(x, digits):
    """Format a number for the tables; None -> '--', 0 -> '0'."""
    if x is None:
        return "--"
    # np.round (as in the original scripts): e.g. the FL settling time is 1.945 on the
    # 0.0005 s grid, while the exact 2% crossing of (1+3t)e^(-3t) is 1.9446 s -> 1.94.
    x = float(np.round(x, digits))
    if x == 0:
        return "0"
    return f"{x:.{digits}f}"


def write(name, header, rows):
    """Save one table as CSV and Markdown, and print it."""
    with open(OUT / f"{name}.csv", "w", newline="", encoding="utf-8") as f:
        csv.writer(f).writerows([header] + rows)
    md = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    md += ["| " + " | ".join(r) + " |" for r in rows]
    (OUT / f"{name}.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print(f"\n{name}"); print("\n".join(md))


def open_loop_eigs(pmax, delta_e):
    """Eigenvalues of the open-loop Jacobian at (delta_e, 0):  A = [[0, 1], [-Pmax cos(delta_e)/M, -D/M]]."""
    A = np.array([[0.0, 1.0],
                  [-pmax * np.cos(delta_e) / smib.M, -smib.D / smib.M]])
    return np.linalg.eigvals(A)


def fmt_eigs(eigs):
    """Eigenvalues and the type of equilibrium they give, e.g. '±4.76j (center)', '±4.76 (saddle)'."""
    re, im = np.real(eigs), np.imag(eigs)
    if np.all(np.abs(re) < 1e-9):
        return f"±{np.max(np.abs(im)):.2f}j (center)"
    if np.all(np.abs(im) < 1e-9) and re.min() < 0 < re.max():
        txt = f"±{np.max(np.abs(re)):.2f}" if np.isclose(re[0], -re[1]) else f"{re[0]:.2f}, {re[1]:.2f}"
        return txt + " (saddle)"
    kind = "stable" if np.all(re < 0) else "unstable"
    shape = "focus" if np.any(np.abs(im) > 1e-9) else "node"
    return ", ".join(f"{e:.2f}" for e in eigs) + f" ({kind} {shape})"


def table2():
    rows = []
    for name, pmax in smib.SCENARIOS:
        if pmax <= smib.P_M:
            rows.append([name, f"{pmax}", "none (Pmax < Pm)", "--", "--"])
            continue
        ds = smib.equilibrium(pmax)
        rows.append([name, f"{pmax}", f"{np.rad2deg(ds):.2f}",
                     fmt_eigs(open_loop_eigs(pmax, ds)),
                     fmt_eigs(open_loop_eigs(pmax, np.pi - ds))])
    write("table2_scenarios", ["Scenario", "Post-outage Pmax", "delta* (deg)",
                               "Eigenvalues at delta* (1/s)", "Eigenvalues at pi - delta* (1/s)"], rows)


def metric_row(pmax, case, k=smib.K, poles=smib.FL_POLES, n_points=20001, tol=1e-10):
    t, delta, omega, u = smib.simulate(case, pmax, T=T_MET, n_points=n_points, k=k,
                                       poles=poles, rtol=tol, atol=tol)
    return smib.metrics(t, delta, u, pmax)


def table3():
    rows = []
    for _, pmax in smib.SCENARIOS:
        if pmax <= smib.P_M:
            # No equilibrium: B and FL are undefined. Check that open loop and A both slip.
            for case in ("open", "A"):
                m = metric_row(pmax, case, n_points=2001, tol=1e-9)
                assert m["outcome"].startswith("no equilibrium"), m
            rows.append([f"{pmax}", "All", "no equilibrium (loses synchronism)", "--", "--", "--"])
            continue
        cases = [("open", smib.K), ("A", 0.1)]
        if pmax == 0.802:
            cases += [("A", 0.2), ("A", 0.3)]          # larger gains for the pushed case
        cases += [("B", smib.K), ("FL", smib.K)]
        for case, k in cases:
            if case == "FL":   # FL rows use a finer grid, as in the original fl_metrics.py
                m = metric_row(pmax, case, n_points=40001, tol=1e-11)
            else:
                m = metric_row(pmax, case, k=k)
            label = f"A, k={k}" if case == "A" else LAB[case]
            # Peak effort is reported only for runs that stay in synchronism (open loop: u = 0)
            u_max = 0.0 if case == "open" else (None if m["outcome"] == "loses synchronism" else m["u_max"])
            rows.append([f"{pmax}", label, m["outcome"], fmt(m["os"], 1),
                         fmt(m["ts"], 2), fmt(u_max, 2)])
    write("table3_metrics", ["Pmax", "Controller", "Outcome", "OS (%)", "ts (s)", "max|u| (pu)"], rows)


def table4():
    pmax = 0.802
    pole_sets = [((-1, -1), "-1, -1"), ((-2, -2), "-2, -2"), ((-3, -3), "-3, -3"),
                 ((-5, -5), "-5, -5"), ((-10, -10), "-10, -10"), ((-3 + 3j, -3 - 3j), "-3 ± 3j")]
    rows = []
    for poles, label in pole_sets:
        k1, k2 = smib.fl_gains(poles)
        m = metric_row(pmax, "FL", poles=poles, n_points=40001, tol=1e-11)
        rows.append([label, f"{k1:g}", f"{k2:g}", m["outcome"], fmt(m["os"], 1),
                     fmt(m["ts"], 2), fmt(m["u_max"], 2)])
    write("table4_fl_poles", ["Poles s", "k1", "k2", "Outcome", "OS (%)", "ts (s)", "max|u| (pu)"], rows)


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    table2()
    table3()
    table4()
