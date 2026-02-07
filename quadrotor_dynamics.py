"""
Quadrotor Dynamic Model with Ground Effect
Based on: "Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control"

This module implements the full quadrotor dynamics incorporating ground effect.
"""

import numpy as np
from scipy.integrate import odeint
import matplotlib
matplotlib.use('Agg')  # Non-interactive backend
import matplotlib.pyplot as plt
from typing import Tuple, Callable, Optional
from ground_effect_models import QuadrotorEnhanced


class QuadrotorDynamics:
    """
    Complete quadrotor dynamics model with ground effect.
    Based on Euler-Lagrange formulation (equations 6-11 in the paper).
    """

    def __init__(self, mass: float, inertia: np.ndarray,
                 rotor_radius: float, rotor_separation: float,
                 arm_length: float, thrust_coeff: float, drag_coeff: float,
                 body_lift_coeff: float = 2.0):
        """
        Initialize quadrotor dynamics.

        Args:
            mass: Total mass of quadrotor [kg]
            inertia: 3x3 inertia matrix [kg·m²]
            rotor_radius: Radius of each rotor [m]
            rotor_separation: Distance between adjacent rotor axes [m]
            arm_length: Distance from center to rotor axis [m]
            thrust_coeff: Thrust coefficient k (T = k·ω²) [N·s²/rad²]
            drag_coeff: Drag coefficient c (Q = c·ω²) [N·m·s²/rad²]
            body_lift_coeff: Ground effect body lift coefficient K_b
        """
        self.m = mass
        self.J = inertia  # Inertia matrix
        self.g = 9.81  # Gravity [m/s²]

        # Rotor parameters
        self.R = rotor_radius
        self.d = rotor_separation
        self.L = arm_length  # Distance from center to rotor
        self.k = thrust_coeff
        self.c = drag_coeff

        # Ground effect model
        self.ge_model = QuadrotorEnhanced(rotor_radius, rotor_separation, body_lift_coeff)

        # Rotor positions in body frame (X configuration)
        # Rotor numbering:
        #     1
        #   4   2
        #     3
        self.rotor_positions = np.array([
            [self.L, 0, 0],      # Rotor 1 (front)
            [0, self.L, 0],      # Rotor 2 (right)
            [-self.L, 0, 0],     # Rotor 3 (back)
            [0, -self.L, 0]      # Rotor 4 (left)
        ])

    def rotation_matrix(self, phi: float, theta: float, psi: float) -> np.ndarray:
        """
        Compute rotation matrix from body frame to inertial frame.

        Args:
            phi: Roll angle [rad]
            theta: Pitch angle [rad]
            psi: Yaw angle [rad]

        Returns:
            3x3 rotation matrix
        """
        # ZYX Euler angles convention
        cphi = np.cos(phi)
        sphi = np.sin(phi)
        ctheta = np.cos(theta)
        stheta = np.sin(theta)
        cpsi = np.cos(psi)
        spsi = np.sin(psi)

        R = np.array([
            [ctheta*cpsi, sphi*stheta*cpsi - cphi*spsi, cphi*stheta*cpsi + sphi*spsi],
            [ctheta*spsi, sphi*stheta*spsi + cphi*cpsi, cphi*stheta*spsi - sphi*cpsi],
            [-stheta, sphi*ctheta, cphi*ctheta]
        ])

        return R

    def ground_effect_factor(self, z: float, rotor_idx: Optional[int] = None) -> float:
        """
        Calculate ground effect factor for a rotor at height z.

        Args:
            z: Height above ground [m]
            rotor_idx: Optional rotor index for partial ground effect

        Returns:
            Ground effect factor f_GE(z) where T_IGE = T_OGE * f_GE
        """
        if z <= 0 or z > 5 * self.R:  # Ground effect negligible beyond 5R
            return 1.0

        # Use enhanced model for full quadrotor or single rotor depending on context
        try:
            ratio = self.ge_model.thrust_ratio(z)
            return ratio
        except:
            return 1.0

    def rotor_thrust(self, omega: float, z_rotor: float) -> float:
        """
        Calculate thrust of a single rotor including ground effect.

        Args:
            omega: Rotor angular velocity [rad/s]
            z_rotor: Height of rotor above ground [m]

        Returns:
            Thrust force [N]
        """
        # Base thrust: T = k·ω²
        T_OGE = self.k * omega**2

        # Ground effect factor
        f_GE = self.ground_effect_factor(z_rotor)

        # Total thrust with ground effect
        T = T_OGE * f_GE

        return T

    def compute_forces_torques(self, omega: np.ndarray, z: float,
                               phi: float, theta: float) -> Tuple[float, np.ndarray]:
        """
        Compute total thrust and torques from rotor speeds.

        Args:
            omega: Array of 4 rotor angular velocities [rad/s]
            z: Height of quadrotor center [m]
            phi: Roll angle [rad]
            theta: Pitch angle [rad]

        Returns:
            Tuple of (total_thrust, torques_xyz)
        """
        # Calculate height of each rotor considering attitude
        # Simplified: assume small angles or use actual rotor positions
        rotor_heights = np.ones(4) * z

        # Individual rotor thrusts with ground effect
        T = np.array([self.rotor_thrust(omega[i], rotor_heights[i]) for i in range(4)])

        # Total thrust (in body z-direction)
        T_total = np.sum(T)

        # Torques (moments about body axes)
        # tau_phi (roll): difference between right and left rotors
        tau_phi = self.L * (T[1] - T[3])

        # tau_theta (pitch): difference between front and back rotors
        tau_theta = self.L * (T[0] - T[2])

        # tau_psi (yaw): reaction torques (rotors 1,3 CW; rotors 2,4 CCW)
        Q = self.c * omega**2
        tau_psi = -Q[0] + Q[1] - Q[2] + Q[3]

        torques = np.array([tau_phi, tau_theta, tau_psi])

        return T_total, torques

    def dynamics(self, state: np.ndarray, t: float, control: Callable) -> np.ndarray:
        """
        Compute state derivatives for quadrotor dynamics.

        State vector: [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]

        Args:
            state: Current state vector
            t: Current time [s]
            control: Control function that returns omega array given (state, t)

        Returns:
            State derivatives
        """
        # Unpack state
        x, y, z = state[0:3]
        vx, vy, vz = state[3:6]
        phi, theta, psi = state[6:9]
        p, q, r = state[9:12]

        # Get control inputs (rotor speeds)
        omega = control(state, t)

        # Compute forces and torques
        T, tau = self.compute_forces_torques(omega, z, phi, theta)

        # Rotation matrix
        R = self.rotation_matrix(phi, theta, psi)

        # Translational dynamics
        # m·acc = R·[0; 0; T] - [0; 0; m·g]
        F_body = np.array([0, 0, T])
        F_inertial = R @ F_body - np.array([0, 0, self.m * self.g])

        acc = F_inertial / self.m

        # Rotational dynamics (simplified, assuming diagonal inertia)
        Jxx, Jyy, Jzz = self.J[0, 0], self.J[1, 1], self.J[2, 2]

        # Angular accelerations
        p_dot = (tau[0] + (Jyy - Jzz) * q * r) / Jxx
        q_dot = (tau[1] + (Jzz - Jxx) * p * r) / Jyy
        r_dot = (tau[2] + (Jxx - Jyy) * p * q) / Jzz

        # Euler angle rates
        phi_dot = p + q * np.sin(phi) * np.tan(theta) + r * np.cos(phi) * np.tan(theta)
        theta_dot = q * np.cos(phi) - r * np.sin(phi)
        psi_dot = q * np.sin(phi) / np.cos(theta) + r * np.cos(phi) / np.cos(theta)

        # State derivatives
        state_dot = np.array([
            vx, vy, vz,
            acc[0], acc[1], acc[2],
            phi_dot, theta_dot, psi_dot,
            p_dot, q_dot, r_dot
        ])

        return state_dot


class PIDController:
    """
    Cascaded PID controller for quadrotor attitude and altitude.
    """

    def __init__(self, quad: QuadrotorDynamics,
                 Kp_att: np.ndarray, Kd_att: np.ndarray,
                 Kp_z: float, Kd_z: float, Ki_z: float = 0.0):
        """
        Initialize PID controller.

        Args:
            quad: QuadrotorDynamics instance
            Kp_att: Proportional gains for [roll, pitch, yaw]
            Kd_att: Derivative gains for [roll, pitch, yaw]
            Kp_z: Proportional gain for altitude
            Kd_z: Derivative gain for altitude
            Ki_z: Integral gain for altitude
        """
        self.quad = quad
        self.Kp_att = Kp_att
        self.Kd_att = Kd_att
        self.Kp_z = Kp_z
        self.Kd_z = Kd_z
        self.Ki_z = Ki_z

        # For integral term
        self.z_error_int = 0.0
        self.last_t = 0.0

    def control(self, state: np.ndarray, t: float,
                ref: dict) -> np.ndarray:
        """
        Compute control inputs (rotor speeds).

        Args:
            state: Current state vector
            t: Current time
            ref: Reference dictionary with keys: 'z', 'phi', 'theta', 'psi'

        Returns:
            Array of 4 rotor angular velocities [rad/s]
        """
        # Extract state
        z, vz = state[2], state[5]
        phi, theta, psi = state[6:9]
        p, q, r = state[9:12]

        # Extract references
        z_ref = ref.get('z', 1.0)
        phi_ref = ref.get('phi', 0.0)
        theta_ref = ref.get('theta', 0.0)
        psi_ref = ref.get('psi', 0.0)

        # Altitude control
        z_err = z_ref - z
        dt = t - self.last_t if t > self.last_t else 0.01
        self.z_error_int += z_err * dt
        self.last_t = t

        T_des = self.quad.m * self.quad.g + self.Kp_z * z_err - self.Kd_z * vz + self.Ki_z * self.z_error_int

        # Attitude control
        phi_err = phi_ref - phi
        theta_err = theta_ref - theta
        psi_err = psi_ref - psi

        tau_phi_des = self.Kp_att[0] * phi_err - self.Kd_att[0] * p
        tau_theta_des = self.Kp_att[1] * theta_err - self.Kd_att[1] * q
        tau_psi_des = self.Kp_att[2] * psi_err - self.Kd_att[2] * r

        # Convert desired forces/torques to rotor speeds
        # [T, tau_phi, tau_theta, tau_psi] = M * [omega1², omega2², omega3², omega4²]
        k = self.quad.k
        c = self.quad.c
        L = self.quad.L

        # Mixing matrix
        M = np.array([
            [k, k, k, k],
            [0, k*L, 0, -k*L],
            [-k*L, 0, k*L, 0],
            [-c, c, -c, c]
        ])

        # Desired forces/torques vector
        u_des = np.array([T_des, tau_phi_des, tau_theta_des, tau_psi_des])

        # Solve for omega²
        try:
            omega_squared = np.linalg.solve(M, u_des)
            # Ensure positive values
            omega_squared = np.maximum(omega_squared, 0.1)
            omega = np.sqrt(omega_squared)
        except:
            # Fallback to hover
            omega = np.ones(4) * np.sqrt(self.quad.m * self.quad.g / (4 * k))

        return omega


def simulate_hover_with_ground_effect(quad: QuadrotorDynamics,
                                      controller: PIDController,
                                      z_ref: float,
                                      duration: float = 10.0,
                                      dt: float = 0.01) -> dict:
    """
    Simulate quadrotor hovering at a specified height with ground effect.

    Args:
        quad: QuadrotorDynamics instance
        controller: Controller instance
        z_ref: Reference altitude [m]
        duration: Simulation duration [s]
        dt: Time step [s]

    Returns:
        Dictionary containing time history of states
    """
    # Initial state: [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]
    state0 = np.array([0, 0, z_ref, 0, 0, 0, 0, 0, 0, 0, 0, 0])

    # Time vector
    t = np.arange(0, duration, dt)

    # Control function
    ref = {'z': z_ref, 'phi': 0.0, 'theta': 0.0, 'psi': 0.0}

    def control_fn(state, t):
        return controller.control(state, t, ref)

    # Integrate
    states = odeint(quad.dynamics, state0, t, args=(control_fn,))

    # Pack results
    results = {
        't': t,
        'x': states[:, 0],
        'y': states[:, 1],
        'z': states[:, 2],
        'vx': states[:, 3],
        'vy': states[:, 4],
        'vz': states[:, 5],
        'phi': states[:, 6],
        'theta': states[:, 7],
        'psi': states[:, 8],
        'p': states[:, 9],
        'q': states[:, 10],
        'r': states[:, 11]
    }

    return results


def plot_simulation_results(results: dict, z_ref: float):
    """
    Plot simulation results.

    Args:
        results: Dictionary from simulate_hover_with_ground_effect
        z_ref: Reference altitude
    """
    t = results['t']

    fig, axes = plt.subplots(3, 2, figsize=(14, 10))

    # Position
    axes[0, 0].plot(t, results['x'], label='x')
    axes[0, 0].plot(t, results['y'], label='y')
    axes[0, 0].plot(t, results['z'], label='z')
    axes[0, 0].axhline(y=z_ref, color='r', linestyle='--', label='z_ref')
    axes[0, 0].set_ylabel('Position [m]')
    axes[0, 0].set_xlabel('Time [s]')
    axes[0, 0].legend()
    axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].set_title('Position')

    # Velocity
    axes[0, 1].plot(t, results['vx'], label='vx')
    axes[0, 1].plot(t, results['vy'], label='vy')
    axes[0, 1].plot(t, results['vz'], label='vz')
    axes[0, 1].set_ylabel('Velocity [m/s]')
    axes[0, 1].set_xlabel('Time [s]')
    axes[0, 1].legend()
    axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].set_title('Velocity')

    # Euler angles
    axes[1, 0].plot(t, np.rad2deg(results['phi']), label='φ (roll)')
    axes[1, 0].plot(t, np.rad2deg(results['theta']), label='θ (pitch)')
    axes[1, 0].plot(t, np.rad2deg(results['psi']), label='ψ (yaw)')
    axes[1, 0].set_ylabel('Angle [deg]')
    axes[1, 0].set_xlabel('Time [s]')
    axes[1, 0].legend()
    axes[1, 0].grid(True, alpha=0.3)
    axes[1, 0].set_title('Euler Angles')

    # Angular rates
    axes[1, 1].plot(t, np.rad2deg(results['p']), label='p')
    axes[1, 1].plot(t, np.rad2deg(results['q']), label='q')
    axes[1, 1].plot(t, np.rad2deg(results['r']), label='r')
    axes[1, 1].set_ylabel('Angular Rate [deg/s]')
    axes[1, 1].set_xlabel('Time [s]')
    axes[1, 1].legend()
    axes[1, 1].grid(True, alpha=0.3)
    axes[1, 1].set_title('Angular Rates')

    # 3D trajectory
    axes[2, 0].plot(results['x'], results['y'])
    axes[2, 0].set_xlabel('x [m]')
    axes[2, 0].set_ylabel('y [m]')
    axes[2, 0].grid(True, alpha=0.3)
    axes[2, 0].set_title('XY Trajectory')
    axes[2, 0].axis('equal')

    # Altitude detail
    axes[2, 1].plot(t, results['z'], 'b-', linewidth=2)
    axes[2, 1].axhline(y=z_ref, color='r', linestyle='--', linewidth=2, label='Reference')
    axes[2, 1].set_ylabel('Altitude [m]')
    axes[2, 1].set_xlabel('Time [s]')
    axes[2, 1].legend()
    axes[2, 1].grid(True, alpha=0.3)
    axes[2, 1].set_title('Altitude Tracking')

    plt.tight_layout()
    return fig


if __name__ == "__main__":
    print("Quadrotor Dynamics with Ground Effect - Demo")
    print("=" * 60)

    # PQUAD parameters (from paper)
    mass = 1.4  # kg
    rotor_radius = 0.12  # m
    rotor_separation = 0.25  # m
    arm_length = rotor_separation / np.sqrt(2)  # m (for X configuration)

    # Inertia matrix (estimated for small quadrotor)
    Ixx = 0.01  # kg·m²
    Iyy = 0.01
    Izz = 0.02
    inertia = np.diag([Ixx, Iyy, Izz])

    # Thrust and drag coefficients (estimated)
    thrust_coeff = 1e-5  # N·s²/rad²
    drag_coeff = 1e-7  # N·m·s²/rad²

    print(f"\nQuadrotor Parameters:")
    print(f"  Mass: {mass} kg")
    print(f"  Rotor radius: {rotor_radius*100} cm")
    print(f"  Arm length: {arm_length*100:.1f} cm")

    # Create quadrotor
    quad = QuadrotorDynamics(
        mass=mass,
        inertia=inertia,
        rotor_radius=rotor_radius,
        rotor_separation=rotor_separation,
        arm_length=arm_length,
        thrust_coeff=thrust_coeff,
        drag_coeff=drag_coeff,
        body_lift_coeff=2.0
    )

    # Create controller
    Kp_att = np.array([8.0, 8.0, 3.0])  # Roll, pitch, yaw
    Kd_att = np.array([4.0, 4.0, 1.5])
    Kp_z = 15.0
    Kd_z = 8.0
    Ki_z = 2.0

    controller = PIDController(quad, Kp_att, Kd_att, Kp_z, Kd_z, Ki_z)

    # Test at different altitudes to see ground effect
    test_altitudes = [0.3, 0.5, 1.0]  # meters

    print(f"\nSimulating hover at different altitudes...")

    for z_ref in test_altitudes:
        z_over_R = z_ref / rotor_radius
        ge_ratio = quad.ground_effect_factor(z_ref)

        print(f"\n  Altitude: {z_ref} m (z/R = {z_over_R:.2f})")
        print(f"  Ground effect thrust ratio: {ge_ratio:.4f}")
        print(f"  Thrust increase: {(ge_ratio-1)*100:.2f}%")

    # Run simulation at low altitude
    print(f"\nRunning simulation at z = 0.3m (strong ground effect)...")
    results = simulate_hover_with_ground_effect(
        quad=quad,
        controller=controller,
        z_ref=0.3,
        duration=5.0,
        dt=0.01
    )

    print("Simulation complete!")
    print(f"Final altitude: {results['z'][-1]:.4f} m")
    print(f"Altitude error: {abs(results['z'][-1] - 0.3)*100:.2f} cm")

    # Plot results
    print("\nGenerating plots...")
    plot_simulation_results(results, z_ref=0.3)
    plt.savefig('quadrotor_simulation.png', dpi=150)
    print("Plot saved as 'quadrotor_simulation.png'")
    print("\n✅ Simulation complete! Check 'quadrotor_simulation.png' for results.")
