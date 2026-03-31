"""
Simple physics simulation of a door swinging closed under gravity, with a
tilted hinge axis.
"""
import warnings
import numpy as np
from dataclasses import dataclass, field


@dataclass
class DoorParams:
    m: float = 20.0     # kg
    g: float = 9.81     # m/s²
    phi: float = 0.05        # rad, hinge tilt angle
    w: float = 0.9           # m, door width
    h: float = 2.1           # m, door height
    z_offset: float = 0.02   # m, gap between floor and door's lower edge at hinge
    theta_frame: float = 0.0 # rad, angle of door frame (theta=0 is gravitational minimum)
    frame_gap: float = 0.005 # m, clearance between door far edge and frame jamb at phi=0
    r: float = field(init=False)   # m, COM distance = w/2
    I: float = field(init=False)
    phi_max: float = field(init=False)    # rad, max phi before door hits floor mid-swing
    theta_floor: float = field(init=False) # rad, angle at which door hits floor (0 if it doesn't)

    def __post_init__(self) -> None:
        self.r = self.w / 2
        self.I = self.m * self.w ** 2 / 3
        self.phi_max = np.arcsin(self.z_offset / self.w)
        if self.phi > self.phi_max:
            warnings.warn(f"phi={self.phi:.4f} exceeds phi_max={self.phi_max:.4f}: door will hit floor mid-swing")
        c = self.z_offset * np.cos(self.phi) / (self.w * np.sin(self.phi)) if self.phi else np.inf
        self.theta_floor = float(np.arccos(c)) if c < 1.0 else 0.0


def simulate(
    params: DoorParams,
    theta0: float,
    time_step: float = 0.01,
    t_max: float = 10.0,
) -> tuple[np.ndarray, np.ndarray]:
    """Integrate door EOM via RK4. Returns (time, theta) arrays."""
    # EOM: θ̈ = -omega_sq * sin(θ),  same form as a simple pendulum
    omega_sq = params.m * params.g * params.r * np.sin(params.phi) / params.I

    def deriv(state: np.ndarray) -> np.ndarray:
        theta, theta_dot = state
        return np.array([theta_dot, -omega_sq * np.sin(theta)])

    def rk4(state: np.ndarray) -> np.ndarray:
        k1 = deriv(state)
        k2 = deriv(state + 0.5 * time_step * k1)
        k3 = deriv(state + 0.5 * time_step * k2)
        k4 = deriv(state + time_step * k3)
        return state + (time_step / 6) * (k1 + 2 * k2 + 2 * k3 + k4)

    theta_stop = max(params.theta_frame, params.theta_floor)
    n_steps = int(t_max / time_step)
    states = np.empty((n_steps, 2))
    states[0] = [theta0, 0.0]
    for i in range(1, n_steps):
        states[i] = rk4(states[i - 1])
        if states[i, 0] <= theta_stop:
            states[i, 0] = theta_stop
            n_steps = i + 1
            break

    return np.linspace(0, time_step * (n_steps - 1), n_steps), states[:n_steps, 0]


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--phi", type=float, default=0.05)
    parser.add_argument("--z-offset", type=float, default=0.02)
    args = parser.parse_args()

    p = DoorParams(phi=args.phi, z_offset=args.z_offset)
    t, theta = simulate(p, theta0=1.2)
    print(theta[0], theta[-1])
