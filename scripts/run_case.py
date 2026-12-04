"""
Run one scenario, print its metrics and plot delta, omega and u.

Usage (from the repository root):
    python scripts/run_case.py                          # Controller A, Pmax = 1.0
    python scripts/run_case.py --case B --pmax 0.802
    python scripts/run_case.py --case A --pmax 0.802 --k 0.2
    python scripts/run_case.py --case FL --pmax 0.9 --poles -5 -5
    python scripts/run_case.py --case open --pmax 1.4 --save results/open_1p4.png

Cases: open (u = 0), A (speed feedback), B (speed + angle feedback),
FL (feedback linearization). B and FL need Pmax > Pm = 0.8.
"""

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import numpy as np

import smib


def main():
    p = argparse.ArgumentParser(description="Simulate one SMIB outage scenario.")
    p.add_argument("--case", choices=smib.CASES, default="A")
    p.add_argument("--pmax", type=float, default=1.0,
                   help="post-outage Pmax: 1.4, 1.0, 0.9, 0.802 (0.7 has no equilibrium)")
    p.add_argument("--k", type=float, default=smib.K, help="speed gain (A and B)")
    p.add_argument("--k-delta", type=float, default=smib.K_DELTA, help="angle gain (B)")
    p.add_argument("--poles", type=float, nargs=2, default=list(smib.FL_POLES),
                   metavar=("S1", "S2"), help="real FL closed-loop poles, e.g. -3 -3")
    p.add_argument("--T", type=float, default=20.0, help="simulation time [s]")
    p.add_argument("--save", help="save the plot to this file instead of showing it")
    a = p.parse_args()

    if a.pmax <= smib.P_M and a.case in ("B", "FL"):
        sys.exit(f"Pmax = {a.pmax} <= Pm = {smib.P_M}: no equilibrium, so B and FL are "
                 "undefined. Only 'open' and 'A' can be simulated.")

    t, delta, omega, u = smib.simulate(a.case, a.pmax, T=a.T, k=a.k,
                                       k_delta=a.k_delta, poles=tuple(a.poles))
    m = smib.metrics(t, delta, u, a.pmax)

    print(f"Case {a.case}, Pmax = {a.pmax}")
    if a.pmax > smib.P_M:
        print(f"  delta*             = {np.rad2deg(smib.equilibrium(a.pmax)):.2f} deg")
    print(f"  outcome            = {m['outcome']}")
    if m["os"] is not None:
        print(f"  overshoot          = {m['os']:.1f} %")
        ts = "none within the run" if m["ts"] is None else f"{m['ts']:.2f} s"
        print(f"  settling time (2%) = {ts}")
    print(f"  peak |u|           = {m['u_max']:.3f} pu")

    import matplotlib
    if a.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(6, 6), sharex=True)
    a1.plot(t, np.rad2deg(delta))
    if a.pmax > smib.P_M:
        a1.axhline(np.rad2deg(smib.equilibrium(a.pmax)), color="k", ls="--", lw=0.8)
    a1.set_ylabel("delta [deg]"); a1.set_title(f"Case {a.case}, Pmax = {a.pmax}"); a1.grid()
    a2.plot(t, omega); a2.set_ylabel("omega [rad/s]"); a2.grid()
    a3.plot(t, u); a3.set_ylabel("u [pu]"); a3.set_xlabel("t [s]"); a3.grid()
    fig.tight_layout()
    if a.save:
        Path(a.save).parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(a.save, dpi=150)
        print(f"saved {a.save}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
