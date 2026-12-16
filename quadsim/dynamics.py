mkdir -p ~/Python-Quadcopter-PID/quadsim ~/Python-Quadcopter-PID/data
cd ~/Python-Quadcopter-PID

cat << 'EOF' > quadsim/__init__.py
"""6-DOF Quadcopter Flight Dynamics, Control Allocation & Disturbance Simulation Suite."""
EOF

cat << 'EOF' > quadsim/dynamics.py
from dataclasses import dataclass
import numpy as np


@dataclass
class QuadcopterParams:
    m: float = 1.0          # Airframe mass (kg)
    g: float = 9.81         # Gravity (m/s^2)
    L: float = 0.25         # Rotor arm length (m)
    Ixx: float = 0.015      # Roll inertia (kg*m^2)
    Iyy: float = 0.015      # Pitch inertia (kg*m^2)
    Izz: float = 0.030      # Yaw inertia (kg*m^2)
    k_t: float = 1.2e-5     # Thrust coefficient (N / (rad/s)^2)
    k_q: float = 2.4e-7     # Drag torque coefficient (N*m / (rad/s)^2)
    omega_min: float = 100.0  # Min rotor speed (rad/s)
    omega_max: float = 950.0  # Max rotor speed (rad/s)
    drag_coeffs: tuple[float, float, float] = (0.12, 0.12, 0.20)


def euler_to_rot_matrix(phi: float, theta: float, psi: float) -> np.ndarray:
    """Compute ZYX body-to-inertial rotation matrix R = Rz(psi) * Ry(theta) * Rx(phi)."""
    cp, sp = np.cos(phi), np.sin(phi)
    ct, st = np.cos(theta), np.sin(theta)
    cy, sy = np.cos(psi), np.sin(psi)
    return np.array([
        [cy * ct, cy * st * sp - sy * cp, cy * st * cp + sy * sp],
        [sy * ct, sy * st * sp + cy * cp, sy * st * cp - cy * sp],
        [-st,     ct * sp,                ct * cp],
    ])


def step_rigid_body(
    pos: np.ndarray,
    vel: np.ndarray,
    att: np.ndarray,
    omega: np.ndarray,
    u_actual: np.ndarray,
    wind_force: np.ndarray,
    params: QuadcopterParams,
    dt: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Advance 6-DOF rigid-body states with aerodynamic drag and external wind gusts."""
    u1, tau_phi, tau_theta, tau_psi = u_actual
    rot = euler_to_rot_matrix(att[0], att[1], att[2])
    aero_drag = -np.asarray(params.drag_coeffs) * vel
    acc = (rot @ np.array([0.0, 0.0, u1]) + aero_drag + wind_force) / params.m - np.array([0.0, 0.0, params.g])

    p, q, r = omega
    omega_dot = np.array([
        (tau_phi + (params.Iyy - params.Izz) * q * r) / params.Ixx,
        (tau_theta + (params.Izz - params.Ixx) * p * r) / params.Iyy,
        (tau_psi + (params.Ixx - params.Iyy) * p * q) / params.Izz,
    ])

    phi, theta, _ = att
    w_kin = np.array([
        [1.0, np.sin(phi) * np.tan(theta), np.cos(phi) * np.tan(theta)],
        [0.0, np.cos(phi),                -np.sin(phi)],
        [0.0, np.sin(phi) / np.cos(theta), np.cos(phi) / np.cos(theta)],
    ])

    vel_next = vel + acc * dt
    pos_next = pos + vel_next * dt
    omega_next = omega + omega_dot * dt
    att_next = att + (w_kin @ omega_next) * dt
    return pos_next, vel_next, att_next, omega_next
EOF
