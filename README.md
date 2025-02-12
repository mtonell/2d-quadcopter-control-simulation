# Planar Quadrotor Control Simulation

This repository contains a custom, physics-based simulation of a 2D (planar) quadrotor drone built entirely in MATLAB. The simulation implements a structured **Proportional-Derivative (PD) control architecture** designed to autonomously track dynamic parametric trajectories. 

The core physics are modeled using state-space differential equations and integrated numerically using `ode45`.

## Features
- **Dynamic Trajectory Generation:** The drone computes and tracks smooth kinematics for complex paths, including:
  - **Figure-8 (Lemniscate)**
  - **Diamond**
  - **Sine Wave**
  - **Straight Line**
  - **Step Input**
- **Custom State-Space Model:** The physics engine operates on a rigorously defined state vector: `[y, y_dot, z, z_dot, phi, phi_dot]`.
- **Thrust & Torque Control:** The cascaded PD controller minimizes positional and angular errors to calculate the exact structural `thrust` and `torque` required at any given moment.
- **Real-time Visualization:** A highly optimized plotting engine renders the drone tracking the reference paths in both 3D and 2D views, alongside live telemetry graphs plotting position and attitude over time.

## Media & Results

### 1. The Figure-8 (Lemniscate) Trajectory
![Figure 8 Tracking](media/figure8.gif)

### 2. The Diamond Trajectory
![Diamond Tracking](media/diamond.gif)

### 3. The Sine Wave Trajectory
![Sine Tracking](media/sine.gif)

## How to Run

1. Open MATLAB and navigate to the repository directory.
2. Open the main configuration script: `simulate_quadrotor.m`.
3. To switch between the different paths, simply modify the `selected_path` variable:
   ```matlab
   selected_path = 'figure8';   % A continuous Lemniscate
   selected_path = 'diamond';   % A sharp-cornered diamond
   selected_path = 'sine';      % A smooth sine wave
   selected_path = 'line';      % A straight line
   selected_path = 'step';      % A simple step input
   ```
4. Click **Run**. The engine will solve the physics equations and then automatically launch the visualizer. At the end of the simulation, it will automatically save a `.gif` of the flight path directly to your folder.

## Code Architecture
- `simulate_quadrotor.m`: The primary entry point. It initializes the `config` struct containing the drone's physical parameters and PD gains, and triggers the ODE solver.
- `quadrotor_dynamics.m`: The core physics engine containing the rigid-body equations of motion and the flight controller logic.
- `TrajectoryGenerator.m`: A static class that computes the required `[pos, vel, acc]` kinematics for any given trajectory at time $t$.
- `visualize_trajectory.m`: The telemetry and visualization pipeline.
- `DroneModel.m` & `DroneKinematics.m`: Handle the 3D geometry mapping and transformations required to render the quadrotor realistically.
