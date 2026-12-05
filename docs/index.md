---
layout: default
title: SMIB Nonlinear Control
---

**ME 7673 – Advanced Mechanical System Control, final project** · Amirhossein Ghorbansarvi · Louisiana State University

**Code:** [https://github.com/Amir71Sarvi/smib-nonlinear-control](https://github.com/Amir71Sarvi/smib-nonlinear-control) ·
**Report:** [ME7673_Report.pdf](ME7673_Report.pdf) ·
**Slides:** [ME7673_Slides.pdf](ME7673_Slides.pdf) ·
**Midterm proposal:** [ME7673_Midterm_Proposal.pdf](ME7673_Midterm_Proposal.pdf)

A flood that takes a substation out of service lowers the maximum power $$P_{\max}$$ that a generator can deliver to the grid, and the rotor may lose synchronism. The event is modeled as a sudden drop of $$P_{\max}$$ in the single-machine infinite-bus (SMIB) swing equation. Two Lyapunov-based controllers are designed: a speed-feedback controller (A), which is locally asymptotically stable and needs no knowledge of $$P_{\max}$$, and a speed-plus-angle controller (B), which is globally asymptotically stable when $$k_\delta > P_{\max}$$. Both are compared with the open loop and a feedback-linearization (FL) benchmark for outages of increasing severity, using overshoot, settling time and peak control effort.

**Quick start** (details in [Section 5](#5-installation-and-usage)):

```bash
git clone https://github.com/Amir71Sarvi/smib-nonlinear-control.git
cd smib-nonlinear-control
python -m venv .venv
# Windows: .venv\Scripts\activate      macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt
python scripts/make_figures.py      # Figures 1-4
python scripts/make_tables.py       # Tables 2-4
```

## Contents
1. [Project description](#1-project-description)
2. [Theory and methods](#2-theory-and-methods)
3. [Results](#3-results)
4. [Repository structure](#4-repository-structure)
5. [Installation and usage](#5-installation-and-usage)
6. [AI use and contributions](#6-ai-use-and-contributions)
7. [References](#7-references)

---

## 1. Project description

A flood that takes a substation out of service removes a transmission path between a generator and the grid, which lowers the maximum electrical power the generator can deliver, $$P_{\max}$$. The mechanical power from the turbine does not change, so the rotor is suddenly out of balance and begins to swing. If the swing is too large, the machine falls out of step with the grid (loss of synchronism, or pole slipping).

In this project, feedback controllers are designed to bring the rotor to its new equilibrium after such an outage, and their performance is compared for outages of increasing severity:

- **Controller A** (speed feedback): Lyapunov-based, local guarantee, needs no knowledge of the outage.
- **Controller B** (speed + angle feedback): Lyapunov-based, global guarantee for $$k_\delta > P_{\max}$$, needs the post-outage $$P_{\max}$$.
- **Benchmark:** input–state feedback linearization with pole placement.

**Connection to the midterm proposal.** The NSF-style midterm proposal, [*Lyapunov-Based Rotor-Speed Stabilization Following Flood-Induced Substation Outages*](ME7673_Midterm_Proposal.pdf), proposed three tasks: (1) model flood-induced outages as a drop of $$P_{\max}$$ in the SMIB swing equation, (2) design the rotor-speed feedback law $$u = -k\omega$$, and (3) prove local asymptotic stability with the transient-energy Lyapunov function and LaSalle's invariance principle, and identify severe outages where the feedback law may be insufficient. This project carries out all three (Controller A, Sections 2.1–2.3) and goes beyond the proposal in three ways: Controller B, which adds angle feedback and makes the result global for $$k_\delta > P_{\max}$$; a feedback-linearization benchmark; and a quantitative comparison over five outage scenarios, including the near-limit case $$P_{\max} = 0.802$$, where Controller A with the baseline gain loses synchronism. The proposal's longer-term direction, stability-aware power-system restoration, is outside the scope of this project.

---

## 2. Theory and methods

### 2.1 Nonlinear model

The generator is modeled as a single machine connected to an infinite bus. With rotor angle $$\delta$$ and speed deviation $$\omega$$, the swing equation is

$$
\dot\delta = \omega, \qquad
\dot\omega = \frac{1}{M}\left(P_m - P_{\max}\sin\delta - D\omega + u\right)
\qquad\qquad (1)
$$

where $$P_m$$ is the mechanical power, $$P_{\max}\sin\delta$$ is the electrical power, $$D$$ is the damping coefficient, and $$u$$ is the control input. The inertia coefficient is $$M = 2H/\omega_s$$.

**Assumptions:** classical SMIB model (constant voltage behind transient reactance, infinite bus), constant mechanical power during the transient, no damping in the baseline ($$D=0$$), and the outage acts instantly as a step change of $$P_{\max}$$.

**Table 1. Model parameters** (per unit unless noted).

| Symbol | Meaning | Value |
|---|---|---|
| $$H$$ | Inertia constant | 5 s |
| $$\omega_s$$ | Synchronous speed | $$2\pi\cdot 60$$ rad/s |
| $$M$$ | Inertia coefficient, $$2H/\omega_s$$ | 0.02653 |
| $$P_m$$ | Mechanical power | 0.8 |
| $$D$$ | Damping (baseline) | 0 |
| $$P_{\max,\text{pre}}$$ | Pre-outage maximum power | 1.8 |

### 2.2 Equilibria and the outage

At equilibrium $$\omega = 0$$ and $$\dot\omega = 0$$, so with $$u = 0$$, $$P_m = P_{\max}\sin\delta$$. This gives a stable equilibrium and, next to it, an unstable one:

$$
\delta^* = \arcsin\left(\frac{P_m}{P_{\max}}\right), \qquad \pi - \delta^* .
\qquad\qquad (2)
$$

Before the flood, $$P_{\max} = 1.8$$ and the rotor sits at $$\delta_0 = \arcsin(0.8/1.8) = 26.39^\circ$$. The flood drops $$P_{\max}$$ suddenly. The rotor angle cannot jump, so every simulation starts from $$(\delta, \omega) = (\delta_0, 0)$$ while the new target is $$\delta^*$$. If $$P_{\max} < P_m$$, no equilibrium exists.

**Stability question.** After the outage, the rotor starts at the pre-outage state $$(\delta_0, 0)$$. The question is whether a feedback law makes the new equilibrium $$(\delta^*, 0)$$ asymptotically stable, and whether this guarantee is local, so that convergence from $$(\delta_0, 0)$$ depends on how far the outage moves the equilibrium, or global.

**Classification of the open-loop equilibria.** Linearizing (1) with $$u = 0$$ at an equilibrium $$(\delta_e, 0)$$ gives the Jacobian and characteristic equation

$$
A = \begin{bmatrix} 0 & 1 \\ -\dfrac{P_{\max}\cos\delta_e}{M} & -\dfrac{D}{M} \end{bmatrix},
\qquad
\lambda^2 + \frac{D}{M}\lambda + \frac{P_{\max}\cos\delta_e}{M} = 0 .
$$

- **At $$\delta^*$$:** $$\cos\delta^* > 0$$ because $$0 < \delta^* < \pi/2$$. With $$D = 0$$ the eigenvalues are $$\lambda = \pm j\sqrt{P_{\max}\cos\delta^*/M}$$, a **center**. Linearization alone is inconclusive here; the energy function $$V$$ of Section 2.3 has $$\dot V = -D\omega^2 = 0$$, so the rotor moves on closed level curves of $$V$$ around $$\delta^*$$. The open-loop equilibrium is therefore **stable but not asymptotically stable**, which is the sustained oscillation of the open loop in Table 3. With $$D > 0$$ both eigenvalues have negative real parts and $$\delta^*$$ becomes locally asymptotically stable.
- **At $$\pi - \delta^*$$:** $$\cos(\pi - \delta^*) = -\cos\delta^* < 0$$, so the eigenvalues are real with opposite signs, $$\lambda = \pm\sqrt{P_{\max}\cos\delta^*/M}$$ for $$D = 0$$ (one stays positive for any $$D \ge 0$$). This is a **saddle**, hence **unstable**; trajectories that pass beyond it lose synchronism.

**Table 2. Outage scenarios, equilibria and open-loop eigenvalues** (generated by `scripts/make_tables.py`).

| Scenario | Post-outage $$P_{\max}$$ | $$\delta^*$$ | Eigenvalues at $$\delta^*$$ (1/s) | Eigenvalues at $$\pi - \delta^*$$ (1/s) |
|---|---|---|---|---|
| Mild | 1.4 | 34.85° | ±6.58j (center) | ±6.58 (saddle) |
| Severe | 1.0 | 53.13° | ±4.76j (center) | ±4.76 (saddle) |
| Near-critical | 0.9 | 62.73° | ±3.94j (center) | ±3.94 (saddle) |
| Pushed | 0.802 | 85.95° | ±1.46j (center) | ±1.46 (saddle) |
| Critical | 0.7 | none ($$P_{\max} < P_m$$) | -- | -- |

### 2.3 Controller design (Lyapunov-based)

Four cases are compared on the plant (1): the open loop ($$u = 0$$), Controllers A and B, and feedback linearization (Section 2.4).

#### Controller A: speed feedback

Controller A adds damping only. It uses the speed deviation $$\omega$$ and needs no knowledge of $$P_{\max}$$ or $$\delta^*$$:

$$
u = -k\omega, \qquad k > 0 .
\qquad\qquad (3)
$$

**Lyapunov function.** The total energy of the rotor: kinetic energy plus a potential energy $$U(\delta)$$ that is zero at $$\delta^*$$,

$$
V(\delta,\omega) = \tfrac12 M\omega^2 + U(\delta), \qquad
U(\delta) = P_{\max}(\cos\delta^* - \cos\delta) - P_m(\delta - \delta^*) .
$$

**Positive definiteness.** The kinetic term is non-negative and zero only when $$\omega = 0$$. For the potential term, $$U(\delta^*) = 0$$ and

$$
U'(\delta) = P_{\max}\sin\delta - P_m, \qquad U''(\delta) = P_{\max}\cos\delta .
$$

At the equilibrium, $$U'(\delta^*) = 0$$ because $$P_{\max}\sin\delta^* = P_m$$, and $$U''(\delta^*) = P_{\max}\cos\delta^* > 0$$ because $$0 < \delta^* < \pi/2$$. So $$\delta^*$$ is a local minimum of $$U$$, and $$V$$ is positive definite in a neighborhood of $$(\delta^*, 0)$$.

**Derivative.** Along trajectories of (1), using $$\dot\delta = \omega$$,

$$
\dot V = M\omega\dot\omega + U'(\delta)\dot\delta
= \omega\left(P_m - P_{\max}\sin\delta - D\omega + u\right) + \left(P_{\max}\sin\delta - P_m\right)\omega
= -D\omega^2 + u\omega .
$$

With $$u = -k\omega$$,

$$
\dot V = -(D + k)\,\omega^2 \le 0 .
$$

**Asymptotic stability.** $$\dot V$$ is only negative semidefinite: it is zero whenever $$\omega = 0$$, even if $$\delta \ne \delta^*$$. Lyapunov's theorem gives stability, and convergence follows from LaSalle's invariance principle. A trajectory that stays in the set where $$\omega = 0$$ has $$\omega \equiv 0$$, so $$\dot\omega = 0$$, which requires $$P_{\max}\sin\delta = P_m$$, i.e. $$\delta = \delta^*$$ in the neighborhood considered. The only invariant set is the equilibrium itself, so $$(\delta^*, 0)$$ is **locally asymptotically stable**.

The result is local because $$U$$ has a maximum at the unstable equilibrium $$\pi - \delta^*$$, where $$U'' < 0$$. The guarantee holds only while the rotor stays on the near side of this point.

#### Controller B: speed plus angle feedback

Controller B adds a virtual spring that pulls the rotor toward $$\delta^*$$. It uses $$\delta$$, $$\omega$$ and the target $$\delta^*$$, so it requires knowledge of the post-outage $$P_{\max}$$:

$$
u = -k\omega - k_\delta(\delta - \delta^*), \qquad k, k_\delta > 0 .
\qquad\qquad (4)
$$

**Lyapunov function.** The same structure as for Controller A, with a new potential $$U_2(\delta)$$ equal to $$U(\delta)$$ plus the energy stored in the virtual spring:

$$
V_2(\delta,\omega) = \tfrac12 M\omega^2 + U_2(\delta), \qquad
U_2(\delta) = P_{\max}(\cos\delta^* - \cos\delta) - P_m(\delta - \delta^*) + \tfrac12 k_\delta(\delta - \delta^*)^2 ,
$$

$$
U_2'(\delta) = P_{\max}\sin\delta - P_m + k_\delta(\delta - \delta^*), \qquad
U_2''(\delta) = P_{\max}\cos\delta + k_\delta .
$$

**Derivative.** Following the same steps as for Controller A,

$$
\dot V_2 = M\omega\dot\omega + U_2'(\delta)\,\omega = -D\omega^2 + u\omega + k_\delta(\delta - \delta^*)\,\omega .
$$

Substituting (4), the angle term of the controller cancels the spring term exactly:

$$
\dot V_2 = -D\omega^2 - k\omega^2 - k_\delta(\delta - \delta^*)\omega + k_\delta(\delta - \delta^*)\omega = -(D + k)\,\omega^2 \le 0 .
$$

**Positive definiteness.** $$U_2(\delta^*) = 0$$ and $$U_2'(\delta^*) = 0$$. Since $$\cos\delta \ge -1$$,

$$
U_2''(\delta) = P_{\max}\cos\delta + k_\delta \ \ge\ k_\delta - P_{\max} > 0 \quad \text{for every } \delta, \text{ if } k_\delta > P_{\max} .
$$

$$U_2$$ is then strictly convex, so $$\delta^*$$ is its only minimum and $$U_2(\delta) > 0$$ for every $$\delta \ne \delta^*$$. The quadratic spring term also makes $$U_2 \to \infty$$ as $$\vert \delta\vert  \to \infty$$. Therefore $$V_2$$ is positive definite and radially unbounded on the whole $$(\delta, \omega)$$ plane.

**Global asymptotic stability.** On the set where $$\omega = 0$$, a trajectory with $$\omega \equiv 0$$ must have $$\dot\omega = 0$$, i.e. $$P_m - P_{\max}\sin\delta - k_\delta(\delta - \delta^*) = -U_2'(\delta) = 0$$. Because $$U_2$$ is strictly convex, the only solution is $$\delta = \delta^*$$. By LaSalle's invariance principle, $$(\delta^*, 0)$$ is **globally asymptotically stable** when $$k_\delta > P_{\max}$$. Here $$\delta$$ is treated as a real number rather than an angle on a circle.

### 2.4 Baseline controller: feedback linearization

The benchmark is obtained by input–state feedback linearization, following the course lecture notes [9] (see also [6]), in four steps: (1) define an output $$y = h(x)$$, (2) differentiate $$y$$ until the input $$u$$ appears, (3) choose $$u = \alpha(x) + \beta(x)v$$ so that the system becomes linear, and (4) design the new input $$v$$ by pole placement.

**State-space form.** The states are shifted to the new equilibrium, $$x_1 = \delta - \delta^*$$ and $$x_2 = \omega$$, and (1) takes the form $$\dot x = f(x) + g(x)u$$ with

$$
f(x) = \begin{bmatrix} x_2 \\ \dfrac{1}{M}\left[P_m - P_{\max}\sin(x_1 + \delta^*) - Dx_2\right] \end{bmatrix}, \qquad
g(x) = \begin{bmatrix} 0 \\ \dfrac{1}{M} \end{bmatrix}.
$$

**Step 1: output.** The goal is $$\delta - \delta^* \to 0$$, so $$y = h(x) = x_1$$.

**Step 2: Lie derivatives.** With $$\partial h/\partial x = [1 \ \ 0]$$, $$L_f h = x_2$$ and $$L_g h = 0$$, so the input does not appear in $$\dot y$$ and $$y$$ is differentiated once more. With $$\partial(L_f h)/\partial x = [0 \ \ 1]$$,

$$
L_f^2 h = \frac{1}{M}\left[P_m - P_{\max}\sin(x_1 + \delta^*) - Dx_2\right], \qquad
L_g L_f h = \frac{1}{M} \ne 0, \qquad
\ddot y = L_f^2 h + (L_g L_f h)\,u .
$$

The input appears after two derivatives, so the relative degree is $$r = 2 = n$$ and there are **no zero dynamics**.

**Step 3: linearizing control.** Choosing $$u$$ so that $$\ddot y = v$$,

$$
u = \underbrace{-\frac{L_f^2 h}{L_g L_f h}}_{\alpha(x)} + \underbrace{\frac{1}{L_g L_f h}}_{\beta(x)} v, \qquad
\alpha(x) = P_{\max}\sin\delta - P_m + D\omega, \qquad \beta(x) = M .
$$

**Step 4: pole placement.** With $$z = [y \ \ \dot y]^T$$, the system $$\ddot y = v$$ is a double integrator, $$\dot z = Az + Bv$$. The state feedback $$v = -k_1 z_1 - k_2 z_2$$ gives the characteristic polynomial $$s^2 + k_2 s + k_1$$. For closed-loop poles at $$s = -p_1$$ and $$s = -p_2$$: $$k_1 = p_1 p_2$$ and $$k_2 = p_1 + p_2$$.

**Final controller.** In the original variables,

$$
u = P_{\max}\sin\delta - P_m + D\omega + M\left[-k_1(\delta - \delta^*) - k_2\omega\right] .
\qquad\qquad (5)
$$

Substituting into (1), all nonlinear terms cancel and the closed loop becomes $$\ddot x_1 + k_2\dot x_1 + k_1 x_1 = 0$$, a mass–spring–damper that is stable for any $$p_1, p_2 > 0$$, **provided the value of $$P_{\max}$$ used in $$\alpha(x)$$ and $$\delta^*$$ is exact**.

### 2.5 Simulation setup and evaluation metrics

The closed loop is simulated in Python (NumPy [10], SciPy [8], Matplotlib [11]) with `scipy.integrate.solve_ivp` (relative and absolute tolerance $$10^{-10}$$; $$10^{-11}$$ for the feedback-linearization metrics), starting from $$(\delta_0, 0)$$ with the post-outage $$P_{\max}$$. Baseline gains: $$k = 0.1$$, $$k_\delta = 2$$; FL poles at $$s = -3, -3$$ ($$k_1 = 9$$, $$k_2 = 6$$). Metrics are computed from 20 s runs:

- **Outcome:** whether the rotor settles at $$\delta^*$$, keeps oscillating, or loses synchronism ($$\delta$$ passes $$180^\circ$$).
- **Overshoot:** $$\text{OS} = \dfrac{\delta_{\text{peak}} - \delta^*}{\delta^* - \delta_0} \times 100\%$$.
- **Settling time $$t_s$$:** the time after which $$\vert \delta - \delta^*\vert  \le 0.02\,\vert \delta^* - \delta_0\vert $$ for the rest of the run.
- **Peak control effort:** $$\max\vert u\vert $$.

The metrics are implemented in `metrics()` in [`src/smib.py`](https://github.com/Amir71Sarvi/smib-nonlinear-control/blob/main/src/smib.py).

**Fair comparison.** All four cases use the same plant, parameters, initial condition $$(\delta_0, 0)$$, outage scenarios, simulation length and metric definitions. The controller gains are fixed baselines, not tuned to equal control effort, so peak effort is reported next to overshoot and settling time, and the effect of the gains is examined separately ($$k = 0.2, 0.3$$ for Controller A in Table 3; pole locations for feedback linearization in Table 4).

### 2.6 Robustness considerations

All results in Section 3 assume an exact model. The following points follow from the closed-loop equilibrium equations and were not simulated:

- **Uncertain post-outage $$P_{\max}$$.** Controller A uses only $$\omega$$ and no model parameters, so whenever it settles, it settles at the true equilibrium with $$u \to 0$$. Controller B and feedback linearization compute $$\delta^*$$ (and, for feedback linearization, the cancellation term) from $$P_{\max}$$. If the value they use is wrong, they settle at the **wrong angle** and keep applying a non-zero control input. For Controller B the equilibrium stays unique and globally attractive when $$k_\delta > P_{\max}$$, but it is no longer $$\delta^*$$.
- **Constant disturbances** (for example, an error in $$P_m$$). The same pattern holds: Controller A settles at the true equilibrium of the disturbed plant with $$u \to 0$$, while Controller B and feedback linearization settle away from it with persistent control effort.
- **Measurement noise and input limits** were not tested. The simulations assume exact measurements of $$\delta$$ and $$\omega$$ and an unconstrained input (peak efforts reach 2.08 pu in Table 3 and 2.31 pu in Table 4).
- **Future work.** Removing the offset of Controller B and feedback linearization would need an additional mechanism, such as online estimation of $$P_{\max}$$ (adaptive control) or integral action.

---

## 3. Results

All figures and tables below are regenerated by the scripts in [`scripts/`](https://github.com/Amir71Sarvi/smib-nonlinear-control/tree/main/scripts/) (see [Section 5](#5-installation-and-usage)).

### 3.1 Mild outage, $$P_{\max} = 1.4$$

The rotor angle rises from $$26.39^\circ$$, overshoots to about $$38^\circ$$, and settles at $$\delta^* = 34.85^\circ$$. The speed deviation rises as the rotor accelerates toward the new angle, swings negative on the overshoot, and returns to zero. The control input $$u = -k\omega$$ mirrors $$\omega$$, with a peak magnitude of about 0.07 pu.

![Figure 1](figures/fig_pmax1p4.png)

**Figure 1.** Mild outage ($$P_{\max} = 1.4$$), Controller A: rotor angle $$\delta$$, speed deviation $$\omega$$, and control input $$u$$.

### 3.2 Severe outage, $$P_{\max} = 1.0$$

Without control, nothing removes energy from the rotor, so it swings between about $$26^\circ$$ and $$88^\circ$$ indefinitely. With $$k = 0.1$$, the rotor overshoots to about $$61^\circ$$ and settles at $$\delta^* = 53.13^\circ$$.

![Figure 2](figures/fig_pmax1p0.png)

**Figure 2.** Rotor angle after a severe outage ($$P_{\max} = 1.0$$): open loop versus Controller A.

### 3.3 Pushing the outage: $$P_{\max} = 0.802$$

With $$P_{\max} = 0.802$$, just above $$P_m = 0.8$$, the new equilibrium is $$\delta^* \approx 86^\circ$$ and the unstable equilibrium is at $$\pi - \delta^* \approx 94^\circ$$, so only about $$8^\circ$$ separate them.

- **Open loop and Controller A with $$k = 0.1$$ lose synchronism.** The rotor passes the unstable equilibrium and $$\delta$$ grows without bound (pole slipping).
- **Increasing $$k$$ to 0.2 or 0.3 lets Controller A hold synchronism**, and the rotor settles at $$\delta^*$$.
- **Controller B with $$k = 0.1$$ and $$k_\delta = 2$$ settles at $$\delta^*$$**, even though the rotor briefly passes $$94^\circ$$, consistent with its global stability for $$k_\delta > P_{\max}$$.

![Figure 3](figures/fig_pmax0p802.png)

**Figure 3.** Rotor angle for the pushed outage ($$P_{\max} = 0.802$$). The vertical axis is clipped at $$200^\circ$$; the $$k = 0.10$$ trajectory continues to grow without bound.

### 3.4 Summary of performance metrics

**Table 3.** Performance metrics for all scenarios. Baseline gains $$k = 0.1$$, $$k_\delta = 2$$; FL poles at $$-3, -3$$. (Generated by `scripts/make_tables.py` → `results/table3_metrics.csv`.)

| Pmax | Controller | Outcome | OS (%) | ts (s) | Peak effort (pu) |
|---|---|---|---|---|---|
| 1.4 | Open loop | sustained oscillation | 103.6 | -- | 0 |
| 1.4 | A, k=0.1 | settles | 40.3 | 2.08 | 0.07 |
| 1.4 | B | settles | 58.2 | 2.08 | 0.30 |
| 1.4 | FL | settles | 0 | 1.94 | 0.15 |
| 1.0 | Open loop | sustained oscillation | 129.7 | -- | 0 |
| 1.0 | A, k=0.1 | settles | 31.0 | 1.75 | 0.15 |
| 1.0 | B | settles | 56.6 | 2.02 | 0.93 |
| 1.0 | FL | settles | 0 | 1.94 | 0.29 |
| 0.9 | Open loop | loses synchronism | -- | -- | 0 |
| 0.9 | A, k=0.1 | settles | 26.6 | 2.09 | 0.18 |
| 0.9 | B | settles | 56.2 | 2.07 | 1.27 |
| 0.9 | FL | settles | 0 | 1.94 | 0.31 |
| 0.802 | Open loop | loses synchronism | -- | -- | 0 |
| 0.802 | A, k=0.1 | loses synchronism | -- | -- | -- |
| 0.802 | A, k=0.2 | settles | 0 | 6.05 | 0.29 |
| 0.802 | A, k=0.3 | settles | 0 | 9.81 | 0.34 |
| 0.802 | B | settles | 56.1 | 1.94 | 2.08 |
| 0.802 | FL | settles | 0 | 1.94 | 0.30 |
| 0.7 | All | no equilibrium (loses synchronism) | -- | -- | -- |

**Open loop.** With $$D = 0$$ nothing removes energy, so the rotor never settles. It oscillates indefinitely for $$P_{\max} = 1.4$$ and $$1.0$$, and loses synchronism for $$P_{\max} = 0.9$$ and below.

**Controller A.** With $$k = 0.1$$ it settles in about 2 s for $$P_{\max} = 1.4$$, $$1.0$$ and $$0.9$$, with the smallest control effort of all controllers. It loses synchronism at $$P_{\max} = 0.802$$; raising $$k$$ to 0.2 or 0.3 restores stability with no overshoot, but settling becomes slower (6.05 s and 9.81 s).

**Controller B.** It settles in every scenario with $$P_{\max} > P_m$$, in about 2 s, consistent with $$k_\delta = 2 > P_{\max}$$. The price is a larger overshoot (about 56–58%) and a much larger control effort, which grows as the outage becomes more severe, from 0.30 pu at $$P_{\max} = 1.4$$ to 2.08 pu at $$P_{\max} = 0.802$$.

**Critical case, $$P_{\max} = 0.7$$.** Since $$P_{\max} < P_m$$, no equilibrium exists and no controller can hold synchronism. Controller B and feedback linearization are not defined because $$\delta^*$$ does not exist.

### 3.5 Feedback linearization

**Across scenarios.** With poles at $$-3, -3$$, feedback linearization settles in every scenario with $$P_{\max} > P_m$$, including $$P_{\max} = 0.802$$ where Controller A with $$k = 0.1$$ fails (Table 3). Because the nonlinearity is cancelled exactly, the closed loop is the same linear system in every scenario: overshoot (0%) and settling time (1.94 s) do not change with $$P_{\max}$$. Only the control effort changes, from 0.15 pu at $$P_{\max} = 1.4$$ to about 0.30 pu for the more severe outages. Figure 4 shows the response for $$P_{\max} = 1.0$$: the rotor moves to $$\delta^*$$ without overshoot, and the control input starts at about $$-0.24$$ pu because the cancellation term $$P_{\max}\sin\delta_0 - P_m$$ is non-zero at $$t = 0$$.

![Figure 4](figures/fig_fl_pmax1p0.png)

**Figure 4.** Feedback linearization at $$P_{\max} = 1.0$$ with poles at $$-3, -3$$: rotor angle $$\delta$$, speed deviation $$\omega$$, and control input $$u$$.

**Effect of the poles.** Table 4 repeats the $$P_{\max} = 0.802$$ case for different pole locations.

**Table 4.** Feedback linearization at $$P_{\max} = 0.802$$ for different closed-loop poles. (Generated by `scripts/make_tables.py` → `results/table4_fl_poles.csv`.)

| Poles s | k1 | k2 | Outcome | OS (%) | ts (s) | Peak effort (pu) |
|---|---|---|---|---|---|---|
| -1, -1 | 1 | 2 | settles | 0 | 5.83 | 0.42 |
| -2, -2 | 4 | 4 | settles | 0 | 2.92 | 0.36 |
| -3, -3 | 9 | 6 | settles | 0 | 1.94 | 0.30 |
| -5, -5 | 25 | 10 | settles | 0 | 1.17 | 0.26 |
| -10, -10 | 100 | 20 | settles | 0 | 0.58 | 2.31 |
| -3 ± 3j | 18 | 6 | settles | 4.3 | 1.41 | 0.21 |

- **Faster poles give faster settling**, from 5.83 s at $$-1, -1$$ to 0.58 s at $$-10, -10$$.
- **The effort is not monotonic in the pole location.** For slow poles, the rotor stays far from $$\delta^*$$ for a long time, so the cancellation term $$P_{\max}\sin\delta - P_m$$ stays large. For very fast poles, the term $$Mv$$ dominates: at $$-10, -10$$ the initial effort jumps to 2.31 pu.
- **Complex poles ($$-3 \pm 3j$$) give a small overshoot (4.3%)** but settle faster than $$-3, -3$$ and need the least effort of all choices tested.

**Dependence on $$P_{\max}$$.** These results assume that feedback linearization knows the post-outage $$P_{\max}$$ exactly, since both the cancellation term $$P_{\max}\sin\delta$$ and the target $$\delta^*$$ are computed from it. After a flood, the exact value of $$P_{\max}$$ is not known. If the value used by the controller is wrong, the cancellation is incomplete, the rotor settles at an incorrect angle, and the controller keeps injecting power indefinitely. Controller A does not use $$P_{\max}$$ at all, so whenever it settles, it settles at the true equilibrium with $$u \to 0$$. Feedback linearization is therefore faster and cleaner when the model is exact, while Controller A is the one that can be trusted when it is not.

### 3.6 Conclusions and limitations

Controller A ($$u = -k\omega$$) is the simplest and needs no knowledge of $$P_{\max}$$; it settled in about 2 s with the smallest control effort for $$P_{\max} = 1.4$$, $$1.0$$ and $$0.9$$, but its stability guarantee is local, and at $$P_{\max} = 0.802$$ the baseline gain $$k = 0.1$$ was not enough to hold synchronism, while $$k = 0.2$$ or $$0.3$$ was. Controller B adds angle feedback and is globally asymptotically stable for $$k_\delta > P_{\max}$$; it settled in every scenario with an equilibrium, but with larger overshoot and a control effort four to seven times that of Controller A. Feedback linearization gave the same fast response without overshoot in every scenario, with the trade-off between speed and effort set by the choice of poles, but it relies on the exact post-outage $$P_{\max}$$, which is not known after a flood. When $$P_{\max} < P_m$$, no equilibrium exists and none of the controllers can prevent loss of synchronism.

**Limitations.** The study uses the classical lossless SMIB model with $$D = 0$$, an ideal unconstrained control input, and a single step change of $$P_{\max}$$; the global result for Controller B treats $$\delta$$ as a real number rather than an angle on a circle. Robustness to an uncertain $$P_{\max}$$, disturbances, measurement noise and input limits is discussed in Section 2.6 but not simulated.

---

## 4. Repository structure

```
smib-nonlinear-control/
├── src/
│   └── smib.py              # model, parameters, controllers (open, A, B, FL), simulate(), metrics()
├── scripts/
│   ├── make_figures.py      # regenerates Figures 1-4
│   ├── make_tables.py       # regenerates Tables 2-4
│   └── run_case.py          # runs any single case from the command line, prints metrics, plots
├── results/
│   ├── figures/             # Figures 1-4 as PDF (used in the LaTeX report)
│   └── table*.csv / .md     # Tables 2-4
├── docs/
│   ├── index.md             # project website (GitHub Pages)
│   ├── figures/             # Figures 1-4 as PNG (README and website)
│   ├── ME7673_Report.pdf    # written report
│   ├── ME7673_Slides.pdf    # presentation slides
│   ├── ME7673_Midterm_Proposal.pdf  # NSF-style midterm proposal
│   └── report/main.tex      # LaTeX source of the report
├── requirements.txt         # pinned dependencies
└── README.md
```

All model equations and parameters live in [`src/smib.py`](https://github.com/Amir71Sarvi/smib-nonlinear-control/blob/main/src/smib.py); the scripts import it, so the model is defined in one place. To compile the LaTeX report, create a `figures` folder next to `docs/report/main.tex` and copy the PDF figures from `results/figures/` into it.

---

## 5. Installation and usage

**Tested with:** Python 3.14.7 on Windows 11, numpy 2.5.5, scipy 1.18.1, matplotlib 3.11.2 (pinned in [`requirements.txt`](https://github.com/Amir71Sarvi/smib-nonlinear-control/blob/main/requirements.txt)).

### Install

```bash
git clone https://github.com/Amir71Sarvi/smib-nonlinear-control.git
cd smib-nonlinear-control
python -m venv .venv
# Windows (PowerShell):  .venv\Scripts\activate
# macOS / Linux:         source .venv/bin/activate
pip install -r requirements.txt
```

### Reproduce every figure and table

Run from the repository root:

| Command | Produces | Report item |
|---|---|---|
| `python scripts/make_figures.py` | `results/figures/fig_pmax1p4.pdf`, `docs/figures/fig_pmax1p4.png` | Figure 1 |
| | `results/figures/fig_pmax1p0.pdf`, `docs/figures/fig_pmax1p0.png` | Figure 2 |
| | `results/figures/fig_pmax0p802.pdf`, `docs/figures/fig_pmax0p802.png` | Figure 3 |
| | `results/figures/fig_fl_pmax1p0.pdf`, `docs/figures/fig_fl_pmax1p0.png` | Figure 4 |
| `python scripts/make_tables.py` | `results/table2_scenarios.csv/.md` | Table 2 |
| | `results/table3_metrics.csv/.md` | Table 3 |
| | `results/table4_fl_poles.csv/.md` | Table 4 |

Table 1 lists the fixed model parameters, defined at the top of `src/smib.py`. `make_figures.py` takes a few seconds; `make_tables.py` takes about a minute.

### Run a single case

```bash
python scripts/run_case.py                                # Controller A, Pmax = 1.0
python scripts/run_case.py --case B --pmax 0.802          # Controller B, pushed outage
python scripts/run_case.py --case A --pmax 0.802 --k 0.2  # larger speed gain
python scripts/run_case.py --case FL --pmax 0.9 --poles -5 -5
python scripts/run_case.py --case open --pmax 1.4 --save results/open_1p4.png
```

Options: `--case {open,A,B,FL}`, `--pmax`, `--k`, `--k-delta`, `--poles S1 S2`, `--T` (default 20 s), `--save FILE`. The script prints $$\delta^*$$, the outcome, overshoot, settling time and peak effort, then plots $$\delta$$, $$\omega$$ and $$u$$.

---

## 6. AI use and contributions

The sources and the role of AI assistance for each part of the project:

- **Lyapunov analysis.** The Lyapunov function is the conventional transient-energy candidate from the power-system stability literature [7]. I worked through the stability analysis for both controllers (positive definiteness, the derivative along trajectories, and LaSalle's invariance principle).
- **Controller A.** The speed-feedback law $$u = -k\omega$$ is a standard, convenient choice that adds damping without requiring knowledge of the outage. It was already part of the midterm proposal.
- **Controller B.** AI helped me identify the additional angle-feedback (virtual-spring) term $$-k_\delta(\delta - \delta^*)$$ added to Controller A.
- **Feedback linearization (benchmark).** I derived the benchmark controller following the ME 7673 lecture notes and course materials from this semester [9].
- **Code, repository and website (Claude Code, Anthropic).** Claude Code helped set up the simulation code (metrics, figures and tables) and the repository: it organized the scripts into the shared module `src/smib.py` and the scripts in `scripts/`, pinned the dependencies, checked that the code reproduces every figure and table in the report, and set up this README and the GitHub Pages website. I also asked Claude Code to add the linearization-based classification of the open-loop equilibria (Section 2.2) and the robustness discussion (Section 2.6).

---

## 7. References

**Background and motivation** (from the midterm proposal)

1. W. Li, E. A. Martínez Ceseña, L. S. Cunningham, M. Panteli, D. M. Schultz, S. Mander, C. K. Gan, and P. Mancarella, "Assessing power system resilience to floods: A geo-referenced statistical model for substation inundation failures," in *2022 IEEE PES Innovative Smart Grid Technologies Conference Europe (ISGT-Europe)*, IEEE, 2022, pp. 1–5.
2. A. R. Sobbouhi and A. Vahedi, "Transient stability prediction of power system; a review on methods, classification and considerations," *Electric Power Systems Research*, vol. 190, p. 106853, 2021.
3. H. H. Alhelou, M.-E. Hamedani-Golshan, R. Zamani, E. Heydarian-Forushani, and P. Siano, "Challenges and opportunities of load frequency control in conventional, modern and future smart power systems: A comprehensive review," *Energies*, vol. 11, no. 10, p. 2497, 2018.
4. Y. Z. Sun, X. Li, M. Zhao, and Y. H. Song, "New Lyapunov function for transient stability analysis and control of power systems with excitation control," *Electric Power Systems Research*, vol. 57, no. 2, pp. 123–131, 2001.
5. H. Hijazi, T. W. K. Mak, and P. Van Hentenryck, "Power system restoration with transient stability," in *Proceedings of the AAAI Conference on Artificial Intelligence*, vol. 29, no. 1, 2015.

**Theory and tools**

6. H. K. Khalil, *Nonlinear Systems*, 3rd ed. Upper Saddle River, NJ: Prentice Hall, 2002. (Lyapunov stability, LaSalle's invariance principle, feedback linearization.)
7. P. Kundur, *Power System Stability and Control*. New York: McGraw-Hill, 1994. (Swing equation and the SMIB model.)
8. P. Virtanen et al., "SciPy 1.0: Fundamental algorithms for scientific computing in Python," *Nature Methods*, vol. 17, pp. 261–272, 2020. (`solve_ivp`.)
9. ME 7673 Advanced Mechanical System Control, lecture notes and course materials, Louisiana State University, Fall 2026. (Feedback linearization.)
10. C. R. Harris et al., "Array programming with NumPy," *Nature*, vol. 585, pp. 357–362, 2020.
11. J. D. Hunter, "Matplotlib: A 2D graphics environment," *Computing in Science & Engineering*, vol. 9, no. 3, pp. 90–95, 2007.
