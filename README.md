# Furuta Pendulum: Hybrid Control, Optimal Benchmarking & Real-Time HIL Digital Twin

![Status](https://img.shields.io/badge/Status-Near%20Completion-blue)
![Control](https://img.shields.io/badge/Control-PID%2BPD%20%7C%20Pole%20Placement%20%7C%20LQR-brightgreen)
![Hybrid](https://img.shields.io/badge/Supervisory-MATLAB%20Stateflow-orange)
![HIL](https://img.shields.io/badge/HIL%20Target-Arduino%20%7C%20Simulink%20%7C%20Digital%20Twin-red)

> **Executive Summary:** End-to-end modelling, hybrid control design, and **Hardware-in-the-Loop (HIL)** implementation of an underactuated, open-loop unstable **Furuta (Rotary Inverted) Pendulum** running on an **Arduino** hardware target via MATLAB/Simulink. The system integrates an energy-based **Swing-Up** controller with full-state and classical stabilizing controllers (**LQR, Pole Placement, PID, and PID+PD**) managed by a **MATLAB Stateflow** supervisory state machine, synchronized in real time with a **3D Digital Twin & Telemetry Dashboard**.

<!-- ![Furuta Pendulum HIL Dashboard](media/dashboard_hil.png) -->

---

## 1. System Modelling & Stability Analysis
* **Nonlinear Dynamics:** Derived coupled equations of motion for arm angle ($\theta_0$) and pendulum angle ($\theta_1$) via the **Euler-Lagrange** formulation, validated against a **Simscape Multibody** 3D model.
* **Linearization & State-Space:** Linearized around the upright unstable equilibrium ($\theta_1 = 0$) to verify open-loop eigenvalues, **controllability**, and **observability**.

---

## 2. Hybrid Control Architecture (Stateflow) & Arduino HIL
* **Supervisory Stateflow Logic:**
  1. **Swing-Up State:** Executes an energy-based control law to pump energy from the downward hanging position into the upright capture region.
  2. **Stabilization State:** Transitions automatically when $\vert{}\theta_1\vert{}$ and $\vert{}\dot{\theta}_1\vert{}$ enter the capture bounds, engaging the active stabilizing controller.
  3. **Safety Fallback (`SafeStop`):** Automatically reverts to Swing-Up or triggers a Safe-Stop if $\vert{}\theta_1\vert{}$ or arm displacement exceeds safety bounds.
* **Arduino Real-Time HIL & Digital Twin:** Executes the Simulink/Stateflow loop directly against the physical **Arduino** target, motor, and dual encoders (≥ 360 PPR pendulum encoder), driving a live telemetry dashboard ($\theta_0$, $\theta_1$, control effort $u$, active state) alongside a synchronized **3D Digital Twin**.

---

## 3. Controller Design Parameters

| Design Parameter | LQR (Optimal) | Pole Placement (PP) | PID (Original) | PID + PD (Arm Stabilized) |
| :--- | :---: | :---: | :---: | :---: |
| **Feedback States** | Full 4 States | Full 4 States | Pendulum ($\theta_1$) only | Pendulum ($\theta_1$) + Arm ($\theta_0$) |
| **Controller Gains** | `[-0.141, 1.411, -0.107, 0.155]` | `[-0.172, 1.556, -0.122, 0.172]` | `Kp=0.57, Ki=1.23, Kd=0.05` | `Kp=1.4, Ki=0.1, Kd=0.15` <br> `K_th=-0.10, K_dth=-0.08` |
| **Closed-Loop Poles** | `-37.1, -10.9, -6.4, -2.8` | `LQR Poles × 1.05` | `-45, -7, -0.2` + **2 poles at 0** | All Strictly Negative |
| **PWM Deadzone** | `10` | `3` | — | — |

---

## 4. Simulation Benchmarking & Key Engineering Insights

| Performance Metric | LQR | Pole Placement (PP) | PID (Original) | PID + PD |
| :--- | :---: | :---: | :---: | :---: |
| **Settling Time ($\Vert{}\theta_1\Vert{} < 0.5^\circ$)** | `0.43 s` | **`0.41 s`** | ❌ `SafeStop` at `4.4 s` | `0.60 s` |
| **Max Arm Displacement** | **`0.24 rad`** | **`0.24 rad`** | ❌ `> 5 rad` (Drift) | `0.29 rad` |
| **Peak Actuator Torque** | **`0.20 N·m`** | `0.22 N·m` | — | **`0.20 N·m`** |
| **Robustness (`1°` Encoder Offset)** | **`0.93 s`** (Arm offset: `0.17 rad`) | — | — | `1.31 s` (Arm offset: `0.37 rad`) |

### Key Takeaways
* **Why Single-Loop PID Failed:** Controlling only $\theta_1$ left two closed-loop poles at the origin, causing unbounded arm drift (`> 5 rad`) that triggered the Stateflow `SafeStop` after `4.4 s`.
* **PID + PD Mitigation:** Adding a secondary PD feedback loop on the arm ($\theta_0, \dot{\theta}_0$) shifted all poles into the left half-plane, achieving full stabilization in `0.60 s`.
* **Optimal Control Advantage:** **LQR** and **Pole Placement** delivered the fastest settling times (`0.43 s` and `0.41 s`) and tightest arm confinement (`0.24 rad`), with **LQR** offering the best balance of minimal torque (`0.20 N·m`) and superior robustness against a `1°` encoder offset (`0.93 s` recovery vs. `1.31 s` for PID+PD).

---

## 5. Repository Structure

```text
furuta-pendulum-hybrid-control-hil/
├── simulation/        # MATLAB / Simulink / Simscape models & Stateflow hybrid logic
├── dashboard_hil/     # Real-time Arduino HIL target, GUI Dashboard & 3D Digital Twin
├── hardware_cad/      # Mechanical CAD & electrical wiring schematics
├── docs/              # Technical report, Euler-Lagrange derivation & benchmarking plots
├── media/             # Hardware photos, dashboard screenshots & demo video
└── README.md          # Engineering dossier
