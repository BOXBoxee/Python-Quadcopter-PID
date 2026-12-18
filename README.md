# 6-DOF Quadcopter Simulation & Cascaded PID

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Domain](https://img.shields.io/badge/Domain-Flight_Dynamics_%26_Control-1F4E78?style=for-the-badge)
![Control](https://img.shields.io/badge/Architecture-Cascaded_PID_%2B_X--Frame_Mixer-2E7D32?style=for-the-badge)

I built this 6-DOF quadcopter simulation in Python to get a better feel for flight dynamics, motor mixing, and PID tuning while still learning how to code. It models an X-frame quadcopter with 4 separate rotors and RPM limits, cascaded PID loops, crosswind gusts, noisy sensor readings, and three test flights to see how well it follows a path.

## What's Inside the Repo

```text
Python-Quadcopter-PID/
├── README.md
├── LICENSE
├── requirements.txt
├── run_flight_suite.py
├── quadsim/
│   ├── __init__.py
│   ├── dynamics.py          # 6-DOF ZYX Euler motion equations and basic air drag
│   ├── mixer.py             # X-frame 4-rotor mixer and RPM limits
│   ├── controllers.py       # PID loops with anti-windup and filtered derivative
│   ├── disturbances.py      # Crosswind gusts and random IMU sensor noise
│   └── metrics.py           # 3D RMSE, effort, rise time, overshoot, and settling time
├── data/
│   └── helical_mission_telemetry.csv
├── quadcopter_trajectory_dashboard.png
└── quadcopter_actuation_disturbance.png
```

## How the Model and Controller Work

### 1. Drone & Motor Setup
- **Size and weight:** Mass $m = 1.0\text{ kg}$, arm length $L = 0.25\text{ m}$, gravity $g = 9.81\text{ m/s}^2$, and diagonal inertia $\mathbf{I} = \text{diag}(0.015, 0.015, 0.030)\text{ kg}\cdot\text{m}^2$.
- **Air drag and step size:** Linear drag coefficients $c_d = (0.12, 0.12, 0.20)\text{ N}\cdot\text{s/m}$, integrated at $200\text{ Hz}$ ($\Delta t = 0.005\text{ s}$).
- **Motor limits:** Thrust constant $k_T = 1.2 \times 10^{-5}\text{ N/(rad/s)}^2$, drag torque constant $k_Q = 2.4 \times 10^{-7}\text{ N}\cdot\text{m/(rad/s)}^2$, and rotor speed clamped to $\omega \in [100, 950]\text{ rad/s}$ (`955` to `9072 RPM`).

### 2. X-Frame Motor Mixing
To convert total thrust $U_1$ and body torques $(\tau_\phi, \tau_\theta, \tau_\psi)$ into the 4 squared rotor speeds $\boldsymbol{\omega}^2 = [\omega_1^2, \omega_2^2, \omega_3^2, \omega_4^2]^T$, the mixer uses moment arm $d = L / \sqrt{2}$:

$$\begin{bmatrix} U_1 \\ \tau_\phi \\ \tau_\theta \\ \tau_\psi \end{bmatrix} = \begin{bmatrix} k_T & k_T & k_T & k_T \\ d\,k_T & -d\,k_T & -d\,k_T & d\,k_T \\ -d\,k_T & -d\,k_T & d\,k_T & d\,k_T \\ -k_Q & k_Q & -k_Q & k_Q \end{bmatrix} \begin{bmatrix} \omega_1^2 \\ \omega_2^2 \\ \omega_3^2 \\ \omega_4^2 \end{bmatrix}$$

### 3. Cascaded PID Loops & Sensor Noise
- **Outer loop (position):** Reads noisy position measurements ($\sigma_{\text{pos}} = 6\text{ mm}$), computes the desired accelerations $\ddot{\mathbf{r}}_d$, and solves for target thrust $U_{1,\text{cmd}}$ and Euler angles $(\phi_d, \theta_d)$ by inverting the ZYX rotation.
- **Inner loop (attitude):** Tracks $(\phi_d, \theta_d, \psi_d)$ using noisy IMU angle readings ($\sigma_{\text{att}} = 3\text{ mrad}$). The derivative term uses a first-order low-pass filter ($\tau_f = 15\text{ ms}$) taken on the measurement instead of the error, which stops sudden setpoint spikes and cuts down high-frequency motor chatter.

## How to Run It

```bash
pip install -r requirements.txt
python3 run_flight_suite.py
```

## Plots

### 1. 3D Helical Climb with Crosswind Gust
![3D Quadcopter Trajectory Tracking Dashboard](quadcopter_trajectory_dashboard.png)

### 2. Rotor RPMs, Step Response & Square Waypoint Loop
![X-Frame Rotor Allocation and Step Response](quadcopter_actuation_disturbance.png)

## Test Flight Results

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

| Test Flight | Numbers | What Happened |
| :--- | :--- | :--- |
| **1. Helical Climb + $2.2\text{ N}$ Crosswind Gust** | 3D RMSE: `0.8203 m` ($Z$ RMSE: `0.0809 m`) · Peak Thrust: `13.54 N` · Peak Speed: `7689 RPM` | The integral term adds roll to fight the $2.2\text{ N}$ side gust (5 to 8 s) without maxing out the motors. |
| **2. Altitude Step (0 to $2.5\text{ m}$)** | Rise Time: `0.860 s` · Overshoot: `11.90%` · $2\%$ Settling Time: `8.000 s` | Taking the derivative on the measurement avoids a sudden thrust spike at the start, with some overshoot before it settles. |
| **3. Square Waypoint Loop ($2.5\text{ m} \times 2.5\text{ m}$)** | 3D RMSE: `1.2706 m` · Peak Speed: `9072 RPM` · Control Effort: `1264.4` | Sharp $90^\circ$ corners briefly hit the `9072 RPM` motor limit, though the quadcopter stays stable and finishes the loop. |

## References

1. Beard, R. W., & McLain, T. W. (2012). *Small Unmanned Aircraft: Theory and Practice*. Princeton University Press.
2. Mahony, R., Kumar, V., & Corke, P. (2012). Multirotor aerial vehicles: Modeling, estimation, and control of quadrotor. *IEEE Robotics & Automation Magazine*, 19(3), 20-32.

## License

[MIT](LICENSE)
