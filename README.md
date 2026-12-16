# 6-DOF Quadcopter Trajectory & Cascaded PID Simulation

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Domain](https://img.shields.io/badge/Domain-Flight_Dynamics_%26_Control-1F4E78?style=for-the-badge)
![Control](https://img.shields.io/badge/Control-Cascaded_PID-2E7D32?style=for-the-badge)

A Python rigid-body flight dynamics simulation modeling a 6-degree-of-freedom (6-DOF) quadcopter tracking a 3D forward-climbing trajectory using nested position and attitude PID controllers.

## Repository Structure

```text
Python-Quadcopter-PID/
├── README.md
├── LICENSE
├── requirements.txt
├── quadcopter_pid_sim.py
└── quadcopter_trajectory_dashboard.png
```

## Vehicle Parameters & Control Architecture

- **Airframe Mass & Geometry:** $m = 1.0\text{ kg}$, rotor arm length $L = 0.25\text{ m}$, gravity $g = 9.81\text{ m/s}^2$.
- **Principal Moments of Inertia:** $I_{xx} = 0.015\text{ kg}\cdot\text{m}^2$, $I_{yy} = 0.015\text{ kg}\cdot\text{m}^2$, $I_{zz} = 0.030\text{ kg}\cdot\text{m}^2$.
- **Kinematics & Rotation:** Body-to-inertial transformation computed via ZYX Euler angle rotation matrix $R = R_z(\psi) R_y(\theta) R_x(\phi)$ integrated at $100\text{ Hz}$ ($\Delta t = 0.01\text{ s}$) over $12.0\text{ s}$.
- **Cascaded PID Loop:** Outer-loop position controller converts 3D waypoint errors into desired collective thrust $U_1$ and target roll/pitch angles $(\phi_d, \theta_d)$; inner-loop attitude controller computes body moments $(\tau_\phi, \tau_\theta, \tau_\psi)$.

## Quick Start

```bash
pip install -r requirements.txt
python3 quadcopter_pid_sim.py
```

## Simulation Output

![3D Quadcopter Trajectory Tracking Dashboard](quadcopter_trajectory_dashboard.png)

## Sample Console Output

```text
============================================================
  6-DOF QUADCOPTER CASCADED PID TRAJECTORY SIMULATION
============================================================
Duration: 12.0 s @ 100 Hz (dt = 0.01 s)
Axis RMSE (m) -> X: 0.0396 | Y: 0.1989 | Z: 0.0137
Total 3D Tracking RMSE : 0.2033 m
Peak Collective Thrust : 11.17 N
Saved trajectory dashboard to: quadcopter_trajectory_dashboard.png
```

## Tracking Performance Summary

| Axis / Metric | Output Value | Control Behavior |
| :--- | :--- | :--- |
| **Longitudinal ($X$) RMSE** | `0.0396 m` | Tight forward-velocity tracking along the $0.50\text{ m/s}$ ramp |
| **Lateral ($Y$) RMSE** | `0.1989 m` | Smooth sinusoidal S-maneuver tracking with bounded roll response |
| **Altitude ($Z$) RMSE** | `0.0137 m` | Minimal steady-state climb error under outer-loop integral action |
| **Total 3D RMSE / Peak Thrust** | `0.2033 m` / `11.17 N` | Stable coupled attitude-position convergence within `1.14x` hover weight |

## License

[MIT](LICENSE)
