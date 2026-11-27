# UAV Roll and Pitch Estimation Using an Extended Kalman Filter (EKF)

An Extended Kalman Filter (EKF) implementation in **GNU Octave / MATLAB** for unmanned aerial vehicle (UAV) roll ($\phi$) and pitch ($\theta$) attitude estimation via 6-axis IMU (tri-axial gyroscope + tri-axial accelerometer) sensor fusion.

Developed as a mini-project for **EN4594 – Autonomous Systems** (University of Moratuwa).

---

## Overview

MEMS inertial sensors suffer from complementary error characteristics:
* **Gyroscope:** Provides smooth, high-bandwidth angular velocity readings, but integrating internal biases causes unbounded orientation drift over time.
* **Accelerometer:** Provides a drift-free vertical tilt reference via Earth's gravity in steady flight, but is heavily corrupted by high-frequency propeller vibrations.

This project implements a 4-state EKF ($\mathbf{x} = [\phi, \theta, b_p, b_q]^T$) that uses full 3-axis nonlinear $Z$-$Y$-$X$ rotational kinematics ($p, q, r$) for state prediction and gravity-derived tilt angles for measurement updates, enabling drift-free tracking and online estimation of hidden roll/pitch gyroscope biases.

---

## Key Features
* **First-Principles Modeling:** Full nonlinear Euler rate kinematics retaining $r$ for kinematic consistency, exact analytical $4 \times 4$ process Jacobian $\mathbf{F}$, and body-frame gravity measurement model.
* **Reproducible Simulation:** 60-second flight maneuver sampled at $100\,\text{Hz}$ ($\Delta t = 0.01\,\text{s}$) with fixed RNG seed (`1`), injected gyroscope biases ($+0.5^\circ/\text{s}$ roll, $-0.3^\circ/\text{s}$ pitch), and $0.5\,\text{m/s}^2$ accelerometer noise.
* **Baseline Benchmarking:** Compared directly against **Accelerometer-only**, **Gyroscope-only** (initialized at true angles), and a **Complementary Filter** ($\alpha = 0.98$).
* **Cross-Platform Script:** Runs cleanly in **GNU Octave** (v4.4–v11+) and **MATLAB**.

---

## Results Summary ($t \ge 2\,\text{s}$, in Degrees)

| Method | RMSE Roll ($^\circ$) | RMSE Pitch ($^\circ$) | Max Error Roll ($^\circ$) | Max Error Pitch ($^\circ$) |
| :--- | :---: | :---: | :---: | :---: |
| Accelerometer only | 2.9247 | 2.9595 | 10.6465 | 11.6884 |
| Gyroscope only | 17.8937 | 10.0044 | 30.6981 | 17.1722 |
| Complementary filter ($\alpha = 0.98$) | 0.3851 | 0.3046 | 1.0453 | 1.1897 |
| **Extended Kalman Filter (EKF)** | **0.6637** | **0.6783** | **2.6700** | **2.7414** |

* **RMSE Reduction:** Cuts steady-state RMSE by **>77%** compared to the noisy accelerometer and **93–96%** compared to open-loop gyroscope integration.
* **Online Bias Convergence:** Starting from $0^\circ/\text{s}$, the EKF converges within $3\text{--}5\,\text{s}$ to **$+0.591^\circ/\text{s}$** (true: $+0.500^\circ/\text{s}$) and **$-0.341^\circ/\text{s}$** (true: $-0.300^\circ/\text{s}$).

<p align="center">
  <img src="report/EKF_media/figure_6.png" width="48%" alt="Roll Comparison"/>
  <img src="report/EKF_media/figure_9.png" width="48%" alt="Pitch Error"/>
</p>

---

## How to Run

### Using GNU Octave or MATLAB
1. Clone this repository:
   ```bash
   git clone https://github.com/<your-username>/uav-roll-pitch-ekf.git
   cd uav-roll-pitch-ekf/src
   ```
2. Open **GNU Octave** (or **MATLAB**) and run:
   ```matlab
   UAV_Attitude_EKF
   ```
3. The script prints the steady-state RMSE table and bias estimates to the console and generates all 10 diagnostic figures (automatically saved to `EKF_media/` if Step 9 is included).

---

## Repository Structure

```text
├── src/UAV_Attitude_EKF.m               # Complete Octave/MATLAB simulation & EKF script
└── report/
    ├── main.tex                         # LaTeX source of the project report
    ├── EKF_media/                       # Simulation plots and error metrics table
    └── UAV_Roll_Pitch_EKF_Report.pdf    # Final compiled report
```

Read the full mathematical derivations, implementation details, and analysis in the **[Final Project Report (PDF)](report/UAV_Roll_Pitch_EKF_Report.pdf)**.
