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
