---
layout: default
title: SMIB Nonlinear Control
---

ME7673 final project: Lyapunov-based control of a single-machine infinite-bus (SMIB) power system after a line outage, compared against feedback linearization.

> **Status:** work in progress (final version: December 4).

**Contents:**
[Project description](#1-project-description) ·
[Theory and methods](#2-theory-and-methods) ·
[Results](#3-results) ·
[Repository structure](#4-repository-structure) ·
[Installation and usage](#5-installation-and-usage) ·
[AI use](#6-ai-use-and-contributions) ·
[References](#7-references)

## 1. Project description
_System, goals, and connection to the midterm proposal. To be added._

## 2. Theory and methods

### 2.1 Nonlinear model
The classical SMIB swing equation, shown here as the starting point (final state equations, assumptions, and parameters to be added):

$$
\dot{\delta} = \omega, \qquad
M\,\dot{\omega} = P_m - D\,\omega - \frac{E\,V}{X}\sin\delta
$$

where $$\delta$$ is the rotor angle, $$\omega$$ the speed deviation, $$M$$ the inertia constant, $$D$$ the damping coefficient, $$P_m$$ the mechanical power, and $$X$$ the line reactance (which changes after the line outage).

### 2.2 Equilibria and stability analysis
_Open-loop equilibria, Lyapunov function, local vs. global results. To be added._

### 2.3 Controller design
_Lyapunov-based controllers (speed feedback; speed + angle feedback) and their stability justification. To be added._

### 2.4 Baseline controller
_Feedback linearization. To be added._

### 2.5 Evaluation metrics
_To be added._

## 3. Results
_Figures, tables, and discussion. To be added._

<!-- To show a figure, save it in docs/figures/ and add a line like:
![Rotor angle after the line outage](figures/rotor_angle.png)
-->

## 4. Repository structure
- [`src/`](https://github.com/Amir71Sarvi/smib-nonlinear-control/tree/main/src): model and controllers
- [`scripts/`](https://github.com/Amir71Sarvi/smib-nonlinear-control/tree/main/scripts): scripts that reproduce each result
- [`results/`](https://github.com/Amir71Sarvi/smib-nonlinear-control/tree/main/results): saved figures and data
- [`docs/`](https://github.com/Amir71Sarvi/smib-nonlinear-control/tree/main/docs): this website, theory write-up, and figures

## 5. Installation and usage
_Software versions, dependencies, and commands to reproduce every figure. To be added._

## 6. AI use and contributions
- Claude Code: environment and repository setup (installing Git, cloning, creating folders, README skeleton, GitHub Pages website setup).
- _More to be added._

## 7. References
_To be added._
