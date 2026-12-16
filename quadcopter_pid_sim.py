"""
6-DOF Rigid-Body Quadcopter Dynamics & Cascaded PID Trajectory Simulation.

Models translational and rotational rigid-body kinematics using ZYX Euler
angles and controls 3D forward-flight trajectory tracking via nested outer-loop
position PID and inner-loop attitude PID controllers.
"""

from dataclasses import dataclass
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


@dataclass
class QuadcopterParams:
    m: float = 1.0        # Mass (kg)
    g: float = 9.81       # Gravitational acceleration (m/s^2)
    L: float = 0.25       # Rotor arm length (m)
    Ixx: float = 0.015    # Roll moment of inertia (kg*m^2)
    Iyy: float = 0.015    # Pitch moment of inertia (kg*m^2)
    Izz: float = 0.030    # Yaw moment of inertia (kg*m^2)


class PIDController:
    def __init__(self, kp: np.ndarray, ki: np.ndarray, kd: np.ndarray, integral_limit: float = 5.0):
        self.kp = np.asarray(kp, dtype=float)
        self.ki = np.asarray(ki, dtype=float)
        self.kd = np.asarray(kd, dtype=float)
        self.integral_limit = integral_limit
        self.integral = np.zeros_like(self.kp)
        self.prev_error = np.zeros_like(self.kp)

    def update(self, error: np.ndarray, dt: float) -> np.ndarray:
        self.integral = np.clip(
            self.integral + error * dt,
            -self.integral_limit,
            self.integral_limit,
        )
        derivative = (error - self.prev_error) / dt
        self.prev_error = error.copy()
        return self.kp * error + self.ki * self.integral + self.kd * derivative


def euler_to_rot_matrix(phi: float, theta: float, psi: float) -> np.ndarray:
    """Compute ZYX body-to-inertial rotation matrix R = Rz(psi) * Ry(theta) * Rx(phi)."""
    c_phi, s_phi = np.cos(phi), np.sin(phi)
    c_th, s_th = np.cos(theta), np.sin(theta)
    c_psi, s_psi = np.cos(psi), np.sin(psi)

    return np.array([
        [c_psi * c_th, c_psi * s_th * s_phi - s_psi * c_phi, c_psi * s_th * c_phi + s_psi * s_phi],
        [s_psi * c_th, s_psi * s_th * s_phi + c_psi * c_phi, s_psi * s_th * c_phi - c_psi * s_phi],
        [-s_th,        c_th * s_phi,                         c_th * c_phi],
    ])


def reference_trajectory(t: float) -> tuple[np.ndarray, float]:
    """Generate smooth 3D forward climbing S-maneuver target position and yaw."""
    x_d = 0.50 * t
    y_d = 1.20 * np.sin(0.80 * t)
    z_d = 0.25 * t
    psi_d = 0.0
    return np.array([x_d, y_d, z_d]), psi_d


def run_simulation(dt: float = 0.01, t_total: float = 12.0) -> dict:
    params = QuadcopterParams()
    n_steps = int(round(t_total / dt)) + 1
    time = np.linspace(0.0, t_total, n_steps)

    pos_pid = PIDController(kp=[2.8, 2.8, 4.5], ki=[0.2, 0.2, 0.6], kd=[2.4, 2.4, 3.2])
    att_pid = PIDController(kp=[6.0, 6.0, 4.0], ki=[0.2, 0.2, 0.1], kd=[0.45, 0.45, 0.35])

    pos = np.zeros(3)
    vel = np.zeros(3)
    att = np.zeros(3)
    omega = np.zeros(3)

    pos_hist = np.zeros((n_steps, 3))
    ref_hist = np.zeros((n_steps, 3))
    att_hist = np.zeros((n_steps, 3))
    thrust_hist = np.zeros(n_steps)

    for i, t in enumerate(time):
        pos_d, psi_d = reference_trajectory(t)
        pos_hist[i] = pos
        ref_hist[i] = pos_d
        att_hist[i] = att

        acc_d = pos_pid.update(pos_d - pos, dt)

        tilt_cos = max(np.cos(att[0]) * np.cos(att[1]), 0.5)
        u1 = np.clip(params.m * (params.g + acc_d[2]) / tilt_cos, 0.0, 2.5 * params.m * params.g)
        thrust_hist[i] = u1

        sin_phi_d = np.clip(params.m * (acc_d[0] * np.sin(psi_d) - acc_d[1] * np.cos(psi_d)) / max(u1, 1e-6), -0.5, 0.5)
        phi_d = np.arcsin(sin_phi_d)

        sin_theta_d = np.clip(
            params.m * (acc_d[0] * np.cos(psi_d) + acc_d[1] * np.sin(psi_d)) / max(u1 * np.cos(phi_d), 1e-6),
            -0.5,
            0.5,
        )
        theta_d = np.arcsin(sin_theta_d)

        att_d = np.array([phi_d, theta_d, psi_d])
        torques = att_pid.update(att_d - att, dt)

        rot_mat = euler_to_rot_matrix(att[0], att[1], att[2])
        acc = (rot_mat @ np.array([0.0, 0.0, u1])) / params.m - np.array([0.0, 0.0, params.g])

        p, q, r = omega
        p_dot = (torques[0] + (params.Iyy - params.Izz) * q * r) / params.Ixx
        q_dot = (torques[1] + (params.Izz - params.Ixx) * p * r) / params.Iyy
        r_dot = (torques[2] + (params.Ixx - params.Iyy) * p * q) / params.Izz
        omega_dot = np.array([p_dot, q_dot, r_dot])

        phi, theta, _ = att
        w_kin = np.array([
            [1.0, np.sin(phi) * np.tan(theta), np.cos(phi) * np.tan(theta)],
            [0.0, np.cos(phi),                -np.sin(phi)],
            [0.0, np.sin(phi) / np.cos(theta), np.cos(phi) / np.cos(theta)],
        ])
        att_dot = w_kin @ omega

        vel = vel + acc * dt
        pos = pos + vel * dt
        omega = omega + omega_dot * dt
        att = att + att_dot * dt

    err = ref_hist - pos_hist
    rmse_xyz = np.sqrt(np.mean(err ** 2, axis=0))
    rmse_3d = float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))

    return {
        "time": time,
        "pos": pos_hist,
        "ref": ref_hist,
        "err": err,
        "att_deg": np.degrees(att_hist),
        "thrust": thrust_hist,
        "rmse_xyz": rmse_xyz,
        "rmse_3d": rmse_3d,
    }


def export_dashboard(results: dict, output_path: str = "quadcopter_trajectory_dashboard.png") -> None:
    fig = plt.figure(figsize=(13, 5.6), dpi=200)
    fig.patch.set_facecolor("white")

    ax1 = fig.add_subplot(1, 2, 1, projection="3d")
    ref = results["ref"]
    pos = results["pos"]
    ax1.plot(ref[:, 0], ref[:, 1], ref[:, 2], "--", color="#D95319", linewidth=1.8, label="Target Path")
    ax1.plot(pos[:, 0], pos[:, 1], pos[:, 2], "-", color="#0072BD", linewidth=2.0, label="Actual Quadcopter Path")
    ax1.scatter(pos[0, 0], pos[0, 1], pos[0, 2], color="#2E7D32", s=45, label="Start (0 s)")
    ax1.scatter(pos[-1, 0], pos[-1, 1], pos[-1, 2], color="#111111", s=45, label="End (12 s)")
    ax1.set_title("1. 3D Quadcopter Trajectory Tracking (Forward Mode)", fontweight="bold", pad=12)
    ax1.set_xlabel("X Position (m)")
    ax1.set_ylabel("Y Position (m)")
    ax1.set_zlabel("Altitude Z (m)")
    ax1.legend(loc="upper left", fontsize=8.5)

    ax2 = fig.add_subplot(2, 2, 2)
    t = results["time"]
    err = results["err"]
    ax2.plot(t, err[:, 0], label="X Error", linewidth=1.4)
    ax2.plot(t, err[:, 1], label="Y Error", linewidth=1.4)
    ax2.plot(t, err[:, 2], label="Z Error", linewidth=1.4)
    ax2.set_title(f"2. Position Tracking Error (3D RMSE = {results['rmse_3d']:.3f} m)", fontweight="bold")
    ax2.set_ylabel("Error (m)")
    ax2.grid(True, alpha=0.35)
    ax2.legend(loc="upper right", fontsize=8)

    ax3 = fig.add_subplot(2, 2, 4)
    att = results["att_deg"]
    ax3.plot(t, att[:, 0], label="Roll (phi)", linewidth=1.4)
    ax3.plot(t, att[:, 1], label="Pitch (theta)", linewidth=1.4)
    ax3.plot(t, att[:, 2], label="Yaw (psi)", linewidth=1.4)
    ax3.set_title("3. Inner-Loop Euler Attitude Response", fontweight="bold")
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("Angle (deg)")
    ax3.grid(True, alpha=0.35)
    ax3.legend(loc="upper right", fontsize=8)

    plt.tight_layout()
    fig.savefig(output_path, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    sim_results = run_simulation(dt=0.01, t_total=12.0)
    export_dashboard(sim_results)
    print("============================================================")
    print("  6-DOF QUADCOPTER CASCADED PID TRAJECTORY SIMULATION")
    print("============================================================")
    print("Duration: 12.0 s @ 100 Hz (dt = 0.01 s)")
    print(f"Axis RMSE (m) -> X: {sim_results['rmse_xyz'][0]:.4f} | Y: {sim_results['rmse_xyz'][1]:.4f} | Z: {sim_results['rmse_xyz'][2]:.4f}")
    print(f"Total 3D Tracking RMSE : {sim_results['rmse_3d']:.4f} m")
    print(f"Peak Collective Thrust : {np.max(sim_results['thrust']):.2f} N")
    print("Saved trajectory dashboard to: quadcopter_trajectory_dashboard.png")
