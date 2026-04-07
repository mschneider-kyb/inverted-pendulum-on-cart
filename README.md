# Inverted Pendulum on Cart: Advanced Control Suite

This repository features a high-fidelity simulation and control benchmark for the **Inverted Pendulum on a Cart**. It demonstrates the transition from classical cascaded control to modern Nonlinear Model Predictive Control (NMPC).

## 🚀 Project Overview

The objective is to stabilize the pendulum in its upright (unstable) equilibrium from non-equilibrium initial conditions. The project highlights the performance differences between different linear and nonlinear control strategies.

## 🏗 Mathematical Modeling

### 1. Nonlinear Equations of Motion

The dynamic behavior of the cart-pendulum system, derived via the **Lagrange-formalism (2nd kind)** and extended by viscous friction terms, is described by the following coupled second-order differential equations:

$$(M + m)\ddot{x} + mL\ddot{\theta}\cos\theta - mL\dot{\theta}^2\sin\theta + d\dot{x} = u$$
$$mL^2\ddot{\theta} + mL\ddot{x}\cos\theta - mgL\sin\theta + b\dot{\theta} = 0$$

Where:

* $M, m$: Masses of the cart and pendulum.
* $L$: Distance to the center of mass of the pendulum.
* $d, b$: Damping coefficients for cart translation and pendulum rotation.
* $u$: Control force applied to the cart.

### 2. Nonlinear State-Space Representation

To implement the controllers and the numerical integration (`ode45`), the system is transformed into a first-order nonlinear state-space model. With the state vector $y = [x, \dot{x}, \theta, \dot{\theta}]^T$, the system is defined as:

$$\dot{y} = \begin{bmatrix} \dot{y}_1 \\ \dot{y}_2 \\ \dot{y}_3 \\ \dot{y}_4 \end{bmatrix} = \begin{bmatrix} \dot{x} \\ \ddot{x} \\ \dot{\theta} \\ \ddot{\theta} \end{bmatrix} = f(y, u)$$

By solving the equations of motion for the accelerations $\ddot{x}$ and $\ddot{\theta}$, we can obtain the explicit form used in the simulation.

To implement the linear controllers (LQR), the system was linearized around the unstable equilibrium ($\theta = \pi$) using a **first-order Taylor series expansion**.

## 🛠 Control Architectures

### 1. Nonlinear Model Predictive Control (NMPC)

* **Formulation:** Solves an Optimal Control Problem (OCP) at each sampling step.
* **Numerical Method:** Uses **Multiple Shooting** for robust convergence.
* **Stability:** Features a **Terminal Equality Constraint (TEC)** ($z_N = 0$) to ensure the system reaches the target state.
* **Solver:** Powered by **CasADi** and **IPOPT** with a **Warmstart** strategy for real-time performance.

### 2. Cascaded PD Control

* Implemented as a **dual-loop kaskadenregelung**.
* The **inner loop** regulates the pendulum angle $\theta$.
* The **outer loop** controls the cart position $x$ to ensure the system remains within the physical workspace.

### 3. Linear Quadratic Regulator (LQR)

* An optimal full-state feedback controller based on the linearized model, providing a baseline for optimal linear performance.

## 📊 Results & Visualization

### Controller Benchmark

The comparison shows the trade-offs between control effort, settling time, and robustness against nonlinearities.

![Controller Comparison](data/plots/controller_comparison.png)

### System Animation

#### PD Control

![PD Control Animation](data/plots/pendulum_animation_pd.gif)

#### LQR Control

![LQR Control Animation](data/plots/pendulum_animation_lqr.gif)

#### MPC Control

![MPC Control Animation](data/plots/pendulum_animation_mpc.gif)

## 📁 Repository Structure

* `main.m`: Main simulation script and benchmark execution.
* `init_params.m`: Script to load physical model parameters (masses, lengths, friction).
* `setup_mpc.m`: Symbolic OCP definition using CasADi.
* `controller_mpc.m`: NMPC solver execution.
* `nonlinear_model.m`: Nonlinear plant dynamics.
* `functions/`: Library containing LQR, Cascaded PD, and plotting utilities.

## ⚙️ Installation & Usage

1. **Clone** the repository.
2. **Install CasADi:** Download the [CasADi binaries](https://web.casadi.org/get/) and add the folder to your MATLAB path.
3. **Initialize Parameters:** Run `init_params.m` to load the system constants into the workspace.
4. **Run Simulation:** Execute `main.m` to run the controllers and generate the comparison plots.
