"""
Regenerate Figures 1-4 of the report.

Usage (from the repository root):
    python scripts/make_figures.py

Writes each figure twice:
    results/figures/<name>.pdf   vector version (used in the LaTeX report)
    docs/figures/<name>.png      raster version (shown in the README and website)
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import numpy as np
import matplotlib
matplotlib.use("Agg")                     # no window; just save files
import matplotlib.pyplot as plt

import smib

PDF_DIR = ROOT / "results" / "figures"
PNG_DIR = ROOT / "docs" / "figures"
T_FIG = 10.0          # figures 1, 2 and 4 show 10 s
N_FIG = 6000          # samples per run

plt.rcParams.update({"font.size": 10, "font.family": "serif", "mathtext.fontset": "cm"})


def run(case, pmax, k=smib.K, T=T_FIG, poles=smib.FL_POLES):
    """Simulate one case; return t [s], delta [deg], omega [rad/s], u [pu]."""
    t, delta, omega, u = smib.simulate(case, pmax, T=T, n_points=N_FIG, k=k, poles=poles)
    return t, np.rad2deg(delta), omega, u


def save(fig, name):
    fig.tight_layout()
    fig.savefig(PDF_DIR / f"{name}.pdf", metadata={"CreationDate": None})  # no timestamp: reruns give identical files
    fig.savefig(PNG_DIR / f"{name}.png", dpi=200)
    plt.close(fig)
    print(f"saved {name}.pdf and {name}.png")


def three_panel(t, d, w, u, color, label, ds_deg, name):
    """delta, omega and u stacked vertically (Figures 1 and 4)."""
    fig, (a1, a2, a3) = plt.subplots(3, 1, figsize=(6, 6), sharex=True)
    a1.plot(t, d, c=color, lw=1.8, label=label)
    a1.axhline(ds_deg, c="k", ls="--", lw=0.9, label=rf"$\delta^*={ds_deg:.2f}^\circ$")
    a1.set_ylabel(r"$\delta$ [deg]"); a1.grid(alpha=0.3); a1.legend(fontsize=9, loc="lower right")
    a2.plot(t, w, c=color, lw=1.8)
    a2.set_ylabel(r"$\omega$ [rad/s]"); a2.grid(alpha=0.3)
    a3.plot(t, u, c=color, lw=1.8)
    a3.set(xlabel="$t$ [s]", ylabel="$u$ [pu]"); a3.grid(alpha=0.3)
    save(fig, name)


def fig_mild():
    """Figure 1: mild outage Pmax = 1.4, Controller A (k = 0.1)."""
    pmax = 1.4
    t, d, w, u = run("A", pmax)
    three_panel(t, d, w, u, "tab:blue", "Controller A ($k=0.1$)",
                np.rad2deg(smib.equilibrium(pmax)), "fig_pmax1p4")


def fig_severe():
    """Figure 2: severe outage Pmax = 1.0, open loop vs. Controller A."""
    pmax = 1.0
    fig, ax = plt.subplots(figsize=(6, 3.2))
    t, d, _, _ = run("open", pmax)
    ax.plot(t, d, ":", c="gray", lw=1.6, label="Open loop ($u=0$)")
    t, d, _, _ = run("A", pmax, k=0.1)
    ax.plot(t, d, "-", c="tab:blue", lw=1.8, label="Controller A ($k=0.1$)")
    ds = np.rad2deg(smib.equilibrium(pmax))
    ax.axhline(ds, c="k", ls="--", lw=0.9, label=rf"$\delta^*={ds:.2f}^\circ$")
    ax.set(xlabel="$t$ [s]", ylabel=r"$\delta$ [deg]"); ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="lower right")
    save(fig, "fig_pmax1p0")


def fig_pushed():
    """Figure 3: pushed outage Pmax = 0.802, Controller A with k = 0.1/0.2/0.3 and Controller B."""
    pmax, T = 0.802, 20.0
    ds = np.rad2deg(smib.equilibrium(pmax))
    fig, ax = plt.subplots(figsize=(6.2, 3.6))
    t, d, _, _ = run("A", pmax, k=0.10, T=T)
    ax.plot(t, d, "-", c="tab:red", lw=1.6, label="A, $k=0.10$ (loses synchronism)")
    for k, c, ls in [(0.2, "tab:green", "--"), (0.3, "tab:purple", "-.")]:
        t, d, _, _ = run("A", pmax, k=k, T=T)
        ax.plot(t, d, ls, c=c, lw=1.6, label=f"A, $k={k}$")
    t, d, _, _ = run("B", pmax, k=0.1, T=T)
    ax.plot(t, d, "-", c="tab:blue", lw=1.8, label=r"B, $k=0.1,\ k_\delta=2$")
    ax.axhline(ds, c="k", ls="--", lw=0.9, label=rf"$\delta^*={ds:.2f}^\circ$")
    ax.axhline(180 - ds, c="k", ls=":", lw=0.9, label=rf"$\pi-\delta^*={180 - ds:.2f}^\circ$")
    ax.set_ylim(0, 200); ax.set_xlim(0, T)        # the k = 0.10 curve keeps growing past 200 deg
    ax.set(xlabel="$t$ [s]", ylabel=r"$\delta$ [deg]"); ax.grid(alpha=0.3)
    ax.legend(fontsize=7.5, loc="lower right", ncol=2)
    save(fig, "fig_pmax0p802")


def fig_fl():
    """Figure 4: feedback linearization, Pmax = 1.0, poles at -3, -3."""
    pmax = 1.0
    t, d, w, u = run("FL", pmax)
    three_panel(t, d, w, u, "tab:green", "FL (poles $-3,-3$)",
                np.rad2deg(smib.equilibrium(pmax)), "fig_fl_pmax1p0")
    print(f"  FL at Pmax = 1.0: u(0) = {u[0]:.3f} pu, min u = {u.min():.3f} pu")


if __name__ == "__main__":
    PDF_DIR.mkdir(parents=True, exist_ok=True)
    PNG_DIR.mkdir(parents=True, exist_ok=True)
    fig_mild()
    fig_severe()
    fig_pushed()
    fig_fl()
