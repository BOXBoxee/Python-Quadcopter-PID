"""
Master 6-DOF Quadcopter Flight Dynamics, Control Allocation & Disturbance Suite.
Executes 3 benchmark missions, exports CSV telemetry, and generates 2 dashboards.
"""

import csv
import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from quadsim.dynamics import QuadcopterParams, step_rigid_body
from quadsim.mixer import XFrameMixer
from quadsim.controllers import FilteredPID
from quadsim.disturbances import EnvironmentDisturbance
from quadsim.metrics import compute_tracking_metrics, compute_step_metrics


def mission_reference(mission: str, t: float) -> tuple[np.ndarray, float]:
    if mission == "helical_gust":
        r = 1.35
        w = 0.75
        return np.array([r * np.cos(w * t) - r, r * np.sin(w * t), 0.30 * t]), 0.0
    if mission == "step_response":
        return np.array([2.0, -1.5, 2.5]), 0.0
    # Square waypoint circuit at 2.0 m altitude
    if t < 3.0:
        return np.array([2.5, 0.0, 2.0]), 0.0
    if t < 6.0:
        return np.array([2.5, 2.5, 2.0]), 0.0
    if t < 9.0:
        return np.array([0.0, 2.5, 2.0]), 0.0
    return np.array([0.0, 0.0, 2.0]), 0.0


def simulate_mission(mission: str, dt: float = 0.005, t_total: float = 12.0, wind: bool = True, noise: bool = True) -> dict:
    params = QuadcopterParams()
    mixer = XFrameMixer(params)
    env = EnvironmentDisturbance(enable_wind=wind, enable_noise=noise, seed=42)

    pos_pid = FilteredPID(kp=[3.4, 3.4, 5.8], ki=[0.45, 0.45, 1.1], kd=[2.7, 2.7, 3.6], tau_filter=0.025)
    att_pid = FilteredPID(kp=[7.8, 7.8, 4.5], ki=[0.30, 0.30, 0.15], kd=[0.55, 0.55, 0.40], tau_filter=0.015)

    n_steps = int(round(t_total / dt)) + 1
    time = np.linspace(0.0, t_total, n_steps)
    pos, vel, att, omega = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)

    pos_h, ref_h, att_h = np.zeros((n_steps, 3)), np.zeros((n_steps, 3)), np.zeros((n_steps, 3))
    u_h, rpm_h, wind_h = np.zeros((n_steps, 4)), np.zeros((n_steps, 4)), np.zeros((n_steps, 3))

    for i, t in enumerate(time):
        pos_d, psi_d = mission_reference(mission, t)
        pos_m, att_m = env.measure_state(pos, att)
        w_force = env.wind_force(t)

        pos_h[i], ref_h[i], att_h[i], wind_h[i] = pos, pos_d, att, w_force
        acc_d = pos_pid.update(pos_d, pos_m, dt)

        tilt_cos = max(np.cos(att_m[0]) * np.cos(att_m[1]), 0.5)
        u1_cmd = float(np.clip(params.m * (params.g + acc_d[2]) / tilt_cos, 0.0, 3.2 * params.m * params.g))
        phi_d = float(np.arcsin(np.clip(params.m * (acc_d[0] * np.sin(psi_d) - acc_d[1] * np.cos(psi_d)) / max(u1_cmd, 1e-6), -0.55, 0.55)))
        theta_d = float(np.arcsin(np.clip(params.m * (acc_d[0] * np.cos(psi_d) + acc_d[1] * np.sin(psi_d)) / max(u1_cmd * np.cos(phi_d), 1e-6), -0.55, 0.55)))

        torques_cmd = att_pid.update(np.array([phi_d, theta_d, psi_d]), att_m, dt)
        u_cmd = np.array([u1_cmd, torques_cmd[0], torques_cmd[1], torques_cmd[2]])
        rpm, u_act = mixer.allocate(u_cmd)

        u_h[i], rpm_h[i] = u_act, rpm
        pos, vel, att, omega = step_rigid_body(pos, vel, att, omega, u_act, w_force, params, dt)

    metrics = compute_tracking_metrics(time, ref_h, pos_h, u_h, rpm_h)
    return {"time": time, "pos": pos_h, "ref": ref_h, "err": ref_h - pos_h, "att_deg": np.degrees(att_h), "u": u_h, "rpm": rpm_h, "wind": wind_h, "metrics": metrics}


def save_csv_log(sim: dict, path: str = "data/helical_mission_telemetry.csv") -> None:
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "ref_x", "ref_y", "ref_z", "pos_x", "pos_y", "pos_z", "roll_deg", "pitch_deg", "yaw_deg", "wind_y_N", "rpm_1", "rpm_2", "rpm_3", "rpm_4"])
        for i in range(0, len(sim["time"]), 10):  # 20 Hz telemetry export
            writer.writerow([
                f"{sim['time'][i]:.3f}",
                *(f"{v:.4f}" for v in sim["ref"][i]),
                *(f"{v:.4f}" for v in sim["pos"][i]),
                *(f"{v:.3f}" for v in sim["att_deg"][i]),
                f"{sim['wind'][i, 1]:.3f}",
                *(f"{v:.1f}" for v in sim["rpm"][i]),
            ])


def export_dashboards(helical: dict, step: dict, square: dict) -> None:
    # Dashboard 1: Trajectory & Attitude Tracking
    fig1 = plt.figure(figsize=(13.5, 6.2), dpi=200)
    fig1.patch.set_facecolor("white")

    ax1 = fig1.add_subplot(1, 2, 1, projection="3d")
    ax1.plot(helical["ref"][:, 0], helical["ref"][:, 1], helical["ref"][:, 2], "--", color="#D95319", lw=1.7, label="Target Helix")
    ax1.plot(helical["pos"][:, 0], helical["pos"][:, 1], helical["pos"][:, 2], "-", color="#0072BD", lw=2.0, label="Actual Path (w/ Gust + Noise)")
    gust_mask = (helical["time"] >= 5.0) & (helical["time"] <= 8.0)
    ax1.plot(helical["pos"][gust_mask, 0], helical["pos"][gust_mask, 1], helical["pos"][gust_mask, 2], "-", color="#C62828", lw=2.6, label="2.2 N Crosswind Gust Zone")
    ax1.set_title("1. 3D Helical Climb & Crosswind Rejection", fontweight="bold", pad=10)
    ax1.set_xlabel("X (m)"); ax1.set_ylabel("Y (m)"); ax1.set_zlabel("Altitude Z (m)")
    ax1.legend(loc="upper left", fontsize=8)

    ax2 = fig1.add_subplot(2, 2, 2)
    t = helical["time"]
    ax2.axvspan(5.0, 8.0, color="#FFCDD2", alpha=0.45, label="Wind Gust (5-8 s)")
    ax2.plot(t, helical["err"][:, 0], label="X Error", lw=1.3)
    ax2.plot(t, helical["err"][:, 1], label="Y Error", lw=1.3)
    ax2.plot(t, helical["err"][:, 2], label="Z Error", lw=1.3)
    ax2.set_title(f"2. Helical Position Error (3D RMSE = {helical['metrics']['rmse_3d']:.3f} m)", fontweight="bold")
    ax2.set_ylabel("Error (m)"); ax2.grid(True, alpha=0.35); ax2.legend(loc="upper right", fontsize=8)

    ax3 = fig1.add_subplot(2, 2, 4)
    ax3.plot(t, helical["att_deg"][:, 0], label="Roll (phi)", lw=1.3)
    ax3.plot(t, helical["att_deg"][:, 1], label="Pitch (theta)", lw=1.3)
    ax3.plot(t, helical["att_deg"][:, 2], label="Yaw (psi)", lw=1.3)
    ax3.set_title("3. Inner-Loop Euler Attitude Response", fontweight="bold")
    ax3.set_xlabel("Time (s)"); ax3.set_ylabel("Angle (deg)"); ax3.grid(True, alpha=0.35); ax3.legend(loc="upper right", fontsize=8)

    plt.tight_layout()
    fig1.savefig("quadcopter_trajectory_dashboard.png", bbox_inches="tight")
    plt.close(fig1)

    # Dashboard 2: X-Frame Motor Allocation, Gust Disturbance & Step Response
    fig2, axes = plt.subplots(1, 3, figsize=(15.0, 4.4), dpi=200)
    fig2.patch.set_facecolor("white")

    for idx in range(4):
        axes[0].plot(t, helical["rpm"][:, idx], lw=1.1, label=f"Motor {idx + 1}")
    axes[0].axhline(9072, color="#B71C1C", ls="--", lw=1.0, label="Max RPM Limit")
    axes[0].set_title("1. X-Frame Motor Allocation (RPM)", fontweight="bold")
    axes[0].set_xlabel("Time (s)"); axes[0].set_ylabel("Rotor Speed (RPM)"); axes[0].grid(True, alpha=0.35); axes[0].legend(fontsize=7.5)

    axes[1].plot(step["time"], step["ref"][:, 2], "--", color="#555555", lw=1.4, label="Target Z (2.5 m)")
    axes[1].plot(step["time"], step["pos"][:, 2], color="#2E7D32", lw=2.0, label="Altitude Z")
    axes[1].plot(step["time"], step["pos"][:, 0], color="#0072BD", lw=1.6, label="Forward X (2.0 m)")
    axes[1].set_title("2. 3D Step Response Transient", fontweight="bold")
    axes[1].set_xlabel("Time (s)"); axes[1].set_ylabel("Position (m)"); axes[1].grid(True, alpha=0.35); axes[1].legend(fontsize=8)

    axes[2].plot(square["ref"][:, 0], square["ref"][:, 1], "--", color="#D95319", lw=1.6, label="Waypoint Circuit")
    axes[2].plot(square["pos"][:, 0], square["pos"][:, 1], color="#6A1B9A", lw=2.0, label="Tracked XY Path")
    axes[2].set_title(f"3. Waypoint Circuit (RMSE = {square['metrics']['rmse_3d']:.3f} m)", fontweight="bold")
    axes[2].set_xlabel("X Position (m)"); axes[2].set_ylabel("Y Position (m)"); axes[2].grid(True, alpha=0.35); axes[2].legend(fontsize=8)

    plt.tight_layout()
    fig2.savefig("quadcopter_actuation_disturbance.png", bbox_inches="tight")
    plt.close(fig2)


if __name__ == "__main__":
    helical = simulate_mission("helical_gust", dt=0.005, t_total=15.0, wind=True, noise=True)
    step = simulate_mission("step_response", dt=0.005, t_total=8.0, wind=False, noise=False)
    square = simulate_mission("square_circuit", dt=0.005, t_total=12.0, wind=False, noise=True)

    save_csv_log(helical)
    export_dashboards(helical, step, square)

    z_step = compute_step_metrics(step["time"], step["pos"][:, 2], target=2.5)
    hm = helical["metrics"]
    sm = square["metrics"]

    print("==========================================================================")
    print("  6-DOF QUADCOPTER FLIGHT DYNAMICS, MIXER & CASCADED PID BENCHMARK SUITE")
    print("==========================================================================")
    print(f"[Mission 1: Helical Climb + 2.2N Gust] 3D RMSE: {hm['rmse_3d']:.4f} m | Peak Err: {hm['peak_err_3d']:.4f} m | Peak RPM: {hm['peak_rpm']:.0f} | Effort: {hm['control_effort']:.1f}")
    print(f"  Axis RMSE (m) -> X: {hm['rmse_xyz'][0]:.4f} | Y: {hm['rmse_xyz'][1]:.4f} | Z: {hm['rmse_xyz'][2]:.4f} | Peak Thrust: {hm['peak_thrust']:.2f} N")
    print(f"[Mission 2: Altitude Step (0 -> 2.5m)] Rise Time: {z_step['rise_time']:.3f} s | Overshoot: {z_step['overshoot_pct']:.2f}% | Settling (2%): {z_step['settling_time']:.3f} s")
    print(f"[Mission 3: Square Waypoint Circuit  ] 3D RMSE: {sm['rmse_3d']:.4f} m | Peak RPM: {sm['peak_rpm']:.0f} | Effort: {sm['control_effort']:.1f}")
    print("Exported: data/helical_mission_telemetry.csv, quadcopter_trajectory_dashboard.png, quadcopter_actuation_disturbance.png")
