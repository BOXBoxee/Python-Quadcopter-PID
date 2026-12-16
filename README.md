# 6-DOF Quadcopter Flight Dynamics, Control Allocation & Cascaded PID Suite

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Domain](https://img.shields.io/badge/Domain-Flight_Dynamics_%26_Control-1F4E78?style=for-the-badge)
![Control](https://img.shields.io/badge/Architecture-Cascaded_PID_%2B_X--Frame_Mixer-2E7D32?style=for-the-badge)

A modular Python 6-degree-of-freedom (6-DOF) rigid-body quadcopter simulation suite featuring X-frame rotor control allocation with RPM saturation, filtered derivative-on-measurement cascaded PID loops, deterministic crosswind gusts, IMU sensor noise, and multi-mission transient/tracking benchmarking.

## Repository Architecture

```text
Python-Quadcopter-PID/
├── README.md
├── LICENSE
├── requirements.txt
├── run_flight_suite.py
├── quadsim/
│   ├── __init__.py
│   ├── dynamics.py          # 6-DOF ZYX Euler rigid-body kinematics & aerodynamic drag
│   ├── mixer.py             # X-frame 4-rotor allocation matrix & RPM saturation limits
│   ├── controllers.py       # Anti-windup PID with low-pass filtered derivative-on-measurement
│   ├── disturbances.py      # Crosswind gust profiles & Gaussian IMU state noise
│   └── metrics.py           # 3D RMSE, control effort, rise time, overshoot & settling metrics
├── data/
│   └── helical_mission_telemetry.csv
├── quadcopter_trajectory_dashboard.png
└── quadcopter_actuation_disturbance.png
```

## Modeling & Control Formulation

### 1. Airframe & Propulsion Parameters
- **Rigid-Body Inertia:** Mass $m = 1.0\text{ kg}$, rotor arm length $L = 0.25\text{ m}$, gravity $g = 9.81\text{ m/s}^2$, diagonal inertia tensor $\mathbf{I} = \text{diag}(0.015, 0.015, 0.030)\text{ kg}\cdot\text{m}^2$.
- **Aerodynamic Damping:** Linear translational drag coefficients $c_d = (0.12, 0.12, 0.20)\text{ N}\cdot\text{s/m}$ integrated at $200\text{ Hz}$ ($\Delta t = 0.005\text{ s}$).
- **Rotor Propulsion Limits:** Thrust constant $k_T = 1.2 \times 10^{-5}\text{ N/(rad/s)}^2$, drag torque constant $k_Q = 2.4 \times 10^{-7}\text{ N}\cdot\text{m/(rad/s)}^2$, bounded within $\omega \in [100, 950]\text{ rad/s}$ ($955\text{–}9072\text{ RPM}$).

### 2. X-Frame Control Allocation Matrix
Virtual collective thrust $U_1$ and body moments $(\tau_\phi, \tau_\theta, \tau_\psi)$ map to individual squared rotor speeds $\boldsymbol{\omega}^2 = [\omega_1^2, \omega_2^2, \omega_3^2, \omega_4^2]^T$ with moment arm $d = L / \sqrt{2}$:

$$\begin{bmatrix} U_1 \\ \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix} = \begin{bmatrix} k_T & k_T & k_T & k_T \\ d\,k_T & -d\,k_T & -d\,k_T & d\,k_T \\ -d\,k_T & -d\,k_T & d\,k_T & d\,k_T \\ -k_Q & k_Q & -k_Q & k_Q \end{bmatrix} \begin{bmatrix} \omega_1^2 \\ \omega_2^2 \\ \omega_3^2 \\ \omega_4^2 \end{bmatrix}$$

### 3. Filtered Cascaded PID & Disturbance Rejection
- **Outer-Loop Position Controller:** Generates desired inertial accelerations $\ddot{\mathbf{r}}_d$ from noisy position measurements ($\sigma_{\text{pos}} = 6\text{ mm}$) and resolves desired thrust $U_{1,\text{cmd}}$ and Euler attitude commands $(\phi_d, \theta_d)$ via ZYX rotation inversion.
- **Inner-Loop Attitude Controller:** Tracks $(\phi_d, \theta_d, \psi_d)$ using noisy IMU attitude feedback ($\sigma_{\text{att}} = 3\text{ mrad}$) with a first-order low-pass filter on the measurement derivative ($\tau_f = 15\text{ ms}$) to eliminate setpoint kick and high-frequency motor chatter.

## Quick Start

```bash
pip install -r requirements.txt
python3 run_flight_suite.py
```

## Simulation Dashboards

### 1. 3D Helical Climb & Crosswind Gust Rejection
![3D Quadcopter Trajectory Tracking Dashboard](quadcopter_trajectory_dashboard.png)

### 2. X-Frame Rotor Speed Allocation, Step Transient & Waypoint Circuit
![X-Frame Rotor Allocation and Step Response](quadcopter_actuation_disturbance.png)

## Benchmark Results

```text
==========================================================================
  6-DOF QUADCOPTER FLIGHT DYNAMICS, MIXER & CASCADED PID BENCHMARK SUITE
==========================================================================
[Mission 1: Helical Climb + 2.2N Gust] 3D RMSE: 0.8203 m | Peak Err: 1.0227 m | Peak RPM: 7689 | Effort: 1514.7
  Axis RMSE (m) -> X: 0.5782 | Y: 0.5761 | Z: 0.0809 | Peak Thrust: 13.54 N
[Mission 2: Altitude Step (0 -> 2.5m)] Rise Time: 0.860 s | Overshoot: 11.90% | Settling (2%): 8.000 s
[Mission 3: Square Waypoint Circuit  ] 3D RMSE: 1.2706 m | Peak RPM: 9072 | Effort: 1264.4
Exported: data/helical_mission_telemetry.csv, quadcopter_trajectory_dashboard.png, quadcopter_actuation_disturbance.png
```

| Benchmark Mission | Key Performance Metrics | Engineering Takeaway |
| :--- | :--- | :--- |
| **1. Helical Climb + $2.2\text{ N}$ Crosswind Gust** | 3D RMSE: `0.8203 m` ($Z$ RMSE: `0.0809 m`) · Peak Thrust: `13.54 N` · Peak Speed: `7689 RPM` | Integral roll compensation rejects a $2.2\text{ N}$ lateral gust window ($5\text{–}8\text{ s}$) without saturating rotors |
| **2. 3D Altitude Step ($0 \rightarrow 2.5\text{ m}$)** | Rise Time: `0.860 s` · Overshoot: `11.90%` · $2\%$ Settling Time: `8.000 s` | Derivative-on-measurement prevents initial thrust spike while maintaining underdamped climb damping |
| **3. Square Waypoint Circuit ($2.5\text{ m} \times 2.5\text{ m}$)** | 3D RMSE: `1.2706 m` · Peak Speed: `9072 RPM` · Control Effort: `1264.4` | Sharp $90^\circ$ corner transitions briefly hit the `9072 RPM` hardware actuator ceiling while preserving attitude stability |

## References

1. Beard, R. W., & McLain, T. W. (2012). *Small Unmanned Aircraft: Theory and Practice*. Princeton University Press.
2. Mahony, R., Kumar, V., & Corke, P. (2012). Multirotor aerial vehicles: Modeling, estimation, and control of quadrotor. *IEEE Robotics & Automation Magazine*, 19(3), 20–32.

## License

[MIT](LICENSE)
