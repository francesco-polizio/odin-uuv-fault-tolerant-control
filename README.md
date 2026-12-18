# Fault-Tolerant Control Allocation – ODIN AUV/UUV

Individual academic project implementing and comparing fault-tolerant control allocation strategies for the **6-DOF, 8-thruster ODIN Autonomous Underwater Vehicle (AUV)** in **MATLAB/Simulink**.

---

## Overview

The simulation compares three fault-tolerant control allocation approaches under thruster fault conditions:
- **Weighted Pseudoinverse** (`ODIN_control_weighted_pseudoinv_faults.slx`)
- **Optimization / Quadratic Programming – Formulation 1** (`ODIN_control_optimization_faults.slx` + `solve_allocation_qp.m`)
- **Optimization / Quadratic Programming – Formulation 2** (`ODIN_control_optimization2_faults.slx` + `solve_allocation_qp2.m`)

Dynamic matrices (`C_RB.m`, `C_A.m`, `D.m`, `G.m`), reference trajectories (`generate_trajectory_spiral.m`, `generate_trajectory_paper.m`), allocation matrix analysis (`alloc_mat_analysis.mlx`), and 3D visualization (`animationODIN.m`, `animation_view.m`, `ODIN.stl`) are all included.

---

## Main Files

| File | Description |
| :--- | :--- |
| `ODIN_main.m` | Main entry point for parameter setup and simulation |
| `ODIN_control_weighted_pseudoinv_faults.slx` | Simulink model with weighted pseudoinverse allocation under faults |
| `ODIN_control_optimization_faults.slx` | Simulink model with QP-based allocation (`solve_allocation_qp.m`) |
| `ODIN_control_optimization2_faults.slx` | Alternative QP-based formulation (`solve_allocation_qp2.m`) |
| `C_RB.m`, `C_A.m`, `D.m`, `G.m` | Rigid-body Coriolis, added-mass Coriolis, damping, and restoring forces matrices |
| `generate_trajectory_spiral.m` / `generate_trajectory_paper.m` | Reference trajectory generators |
| `alloc_mat_analysis.mlx` | Allocation matrix analysis (MATLAB Live Script) |
| `plotting.m`, `trajectory_plot.m`, `diff_traj_plotting.m` | Post-processing and comparison plots |
| `animationODIN.m`, `animation_view.m`, `ODIN.stl` | 3D vehicle animation |

---

## Visuals & Results

![ODIN AUV Render](ODIN-render.png)

*(Optional: add screenshots of your plots from `plotting.m` / `trajectory_plot.m` inside `figures/` and link them here with `![Trajectory Comparison](figures/trajectory_comparison.png)`)*

---

## Requirements & How to Run

- **Software:** MATLAB / Simulink (R2024b)
- **Required Toolboxes:**
  - MATLAB
  - Simulink
  - Optimization Toolbox

### Steps
1. Open MATLAB and set this repository folder as the Current Folder.
2. Run `ODIN_main.m` to load the vehicle parameters and initialize the workspace.
3. Open one of the three `.slx` models and run the simulation.
4. Run `plotting.m`, `trajectory_plot.m`, or `diff_traj_plotting.m` to inspect the results.

---

## License

This project is released under the [MIT License](LICENSE).
