cat << 'EOF' > quadsim/metrics.py
import numpy as np


def compute_tracking_metrics(time: np.ndarray, ref: np.ndarray, pos: np.ndarray, u_hist: np.ndarray, rpm_hist: np.ndarray) -> dict:
    err = ref - pos
    rmse_xyz = np.sqrt(np.mean(err ** 2, axis=0))
    rmse_3d = float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))
    peak_err_3d = float(np.max(np.linalg.norm(err, axis=1)))
    dt = float(time[1] - time[0])
    control_effort = float(np.sum(u_hist ** 2) * dt)
    return {
        "rmse_xyz": rmse_xyz,
        "rmse_3d": rmse_3d,
        "peak_err_3d": peak_err_3d,
        "peak_thrust": float(np.max(u_hist[:, 0])),
        "peak_rpm": float(np.max(rpm_hist)),
        "control_effort": control_effort,
    }


def compute_step_metrics(time: np.ndarray, response: np.ndarray, target: float) -> dict:
    y10, y90 = 0.10 * target, 0.90 * target
    idx10 = np.argmax(response >= y10)
    idx90 = np.argmax(response >= y90)
    rise_time = float(time[idx90] - time[idx10]) if idx90 > idx10 else 0.0
    peak_val = float(np.max(response))
    overshoot_pct = max(0.0, (peak_val - target) / abs(target) * 100.0)
    within_band = np.abs(response - target) <= 0.02 * abs(target)
    settling_time = float(time[-1])
    for i in range(len(time)):
        if np.all(within_band[i:]):
            settling_time = float(time[i])
            break
    return {"rise_time": rise_time, "overshoot_pct": overshoot_pct, "settling_time": settling_time}
EOF
