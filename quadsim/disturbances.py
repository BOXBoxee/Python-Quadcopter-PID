cat << 'EOF' > quadsim/disturbances.py
import numpy as np


class EnvironmentDisturbance:
    """Deterministic crosswind gust generator and IMU sensor noise injector."""

    def __init__(self, enable_wind: bool = True, enable_noise: bool = True, seed: int = 42):
        self.enable_wind = enable_wind
        self.enable_noise = enable_noise
        self.rng = np.random.default_rng(seed)

    def wind_force(self, t: float) -> np.ndarray:
        if not self.enable_wind:
            return np.zeros(3)
        base_turbulence = np.array([
            0.18 * np.sin(1.7 * t),
            0.22 * np.cos(1.3 * t),
            0.10 * np.sin(2.1 * t),
        ])
        gust = np.zeros(3)
        if 5.0 <= t <= 8.0:
            ramp = np.sin(np.pi * (t - 5.0) / 3.0)
            gust = np.array([0.65 * ramp, 2.20 * ramp, -0.45 * ramp])
        return base_turbulence + gust

    def measure_state(self, pos: np.ndarray, att: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        if not self.enable_noise:
            return pos.copy(), att.copy()
        pos_meas = pos + self.rng.normal(0.0, 0.006, size=3)
        att_meas = att + self.rng.normal(0.0, 0.003, size=3)
        return pos_meas, att_meas
EOF
