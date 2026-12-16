cat << 'EOF' > quadsim/mixer.py
import numpy as np
from quadsim.dynamics import QuadcopterParams


class XFrameMixer:
    """Maps virtual control vector [U1, tau_phi, tau_theta, tau_psi] to 4 motor speeds."""

    def __init__(self, params: QuadcopterParams):
        self.params = params
        d = params.L / np.sqrt(2.0)
        kt, kq = params.k_t, params.k_q
        self.alloc_matrix = np.array([
            [kt,      kt,      kt,      kt],
            [d * kt, -d * kt, -d * kt,  d * kt],
            [-d * kt, -d * kt, d * kt,  d * kt],
            [-kq,     kq,     -kq,      kq],
        ])

    def allocate(self, u_cmd: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Solve motor speeds, enforce RPM saturation bounds, and return actual forces."""
        omega_sq = np.linalg.solve(self.alloc_matrix, u_cmd)
        omega_clipped = np.sqrt(np.clip(omega_sq, self.params.omega_min ** 2, self.params.omega_max ** 2))
        u_actual = self.alloc_matrix @ (omega_clipped ** 2)
        rpm = omega_clipped * (60.0 / (2.0 * np.pi))
        return rpm, u_actual
EOF

cat << 'EOF' > quadsim/controllers.py
import numpy as np


class FilteredPID:
    """Anti-windup PID with low-pass filtered derivative-on-measurement (no setpoint kick)."""

    def __init__(self, kp, ki, kd, tau_filter: float = 0.025, integral_limit: float = 5.0):
        self.kp = np.asarray(kp, dtype=float)
        self.ki = np.asarray(ki, dtype=float)
        self.kd = np.asarray(kd, dtype=float)
        self.tau_filter = tau_filter
        self.integral_limit = integral_limit
        self.integral = np.zeros_like(self.kp)
        self.prev_meas = None
        self.d_filtered = np.zeros_like(self.kp)

    def update(self, setpoint: np.ndarray, measurement: np.ndarray, dt: float) -> np.ndarray:
        error = setpoint - measurement
        self.integral = np.clip(self.integral + error * dt, -self.integral_limit, self.integral_limit)
        if self.prev_meas is None:
            raw_deriv = np.zeros_like(self.kp)
        else:
            raw_deriv = -(measurement - self.prev_meas) / dt
        self.prev_meas = measurement.copy()
        alpha = dt / (self.tau_filter + dt)
        self.d_filtered = alpha * raw_deriv + (1.0 - alpha) * self.d_filtered
        return self.kp * error + self.ki * self.integral + self.kd * self.d_filtered
EOF
