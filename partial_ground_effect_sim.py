"""
Partial Ground Effect Simulation
Demonstrates a quadrotor flying with one rotor passing near a surface.
"""

import numpy as np
from scipy.integrate import odeint
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
from matplotlib.animation import FuncAnimation
from ground_effect_models import SingleRotorPFI
from quadrotor_dynamics import QuadrotorDynamics, PIDController


class PartialGroundEffectSimulation:
    """
    Simulates a quadrotor with partial ground effect.
    One rotor passes close to an obstacle while others remain out of ground effect.
    """

    def __init__(self, quad: QuadrotorDynamics, obstacle_config: dict):
        """
        Initialize partial ground effect simulation.

        Args:
            quad: QuadrotorDynamics instance
            obstacle_config: Dict with keys 'x_start', 'x_end', 'height'
        """
        self.quad = quad
        self.obstacle = obstacle_config
        self.single_rotor_model = SingleRotorPFI(quad.R)

    def get_rotor_positions_global(self, state: np.ndarray) -> np.ndarray:
        """
        Get global positions of all 4 rotors.

        Args:
            state: State vector [x, y, z, vx, vy, vz, phi, theta, psi, p, q, r]

        Returns:
            4x3 array of rotor positions in global frame
        """
        x, y, z = state[0:3]
        phi, theta, psi = state[6:9]

        # Rotation matrix
        R = self.quad.rotation_matrix(phi, theta, psi)

        # Rotor positions in global frame
        rotor_pos_global = np.zeros((4, 3))
        for i in range(4):
            rotor_pos_body = self.quad.rotor_positions[i]
            rotor_pos_global[i] = np.array([x, y, z]) + R @ rotor_pos_body

        return rotor_pos_global

    def get_rotor_ground_heights(self, state: np.ndarray) -> np.ndarray:
        """
        Calculate height above ground for each rotor considering obstacle.

        Args:
            state: State vector

        Returns:
            Array of 4 heights (one per rotor)
        """
        rotor_positions = self.get_rotor_positions_global(state)
        heights = np.zeros(4)

        for i in range(4):
            x_rotor = rotor_positions[i, 0]
            z_rotor = rotor_positions[i, 2]

            # Check if rotor is over obstacle
            if self.obstacle['x_start'] <= x_rotor <= self.obstacle['x_end']:
                # Rotor is over obstacle
                ground_level = self.obstacle['height']
            else:
                # Rotor is over regular ground
                ground_level = 0.0

            heights[i] = z_rotor - ground_level

        return heights

    def compute_forces_torques_partial_ge(self, omega: np.ndarray, state: np.ndarray) -> tuple:
        """
        Compute forces and torques with PARTIAL ground effect.
        Each rotor has different ground effect based on its height.

        Args:
            omega: Rotor angular velocities [rad/s]
            state: Current state vector

        Returns:
            Tuple of (total_thrust, torques_xyz, rotor_thrusts, ge_factors)
        """
        rotor_heights = self.get_rotor_ground_heights(state)

        # Calculate individual rotor thrusts with DIFFERENT ground effects
        T = np.zeros(4)
        ge_factors = np.zeros(4)

        for i in range(4):
            # Base thrust out of ground effect
            T_OGE = self.quad.k * omega[i]**2

            # Ground effect factor for this specific rotor
            h = rotor_heights[i]
            if h > 0 and h < 5 * self.quad.R:
                try:
                    ge_factors[i] = self.single_rotor_model.thrust_ratio(h)
                except:
                    ge_factors[i] = 1.0
            else:
                ge_factors[i] = 1.0

            # Apply ground effect to this rotor
            T[i] = T_OGE * ge_factors[i]

        # Total thrust
        T_total = np.sum(T)

        # Torques with ASYMMETRIC thrusts
        L = self.quad.L
        tau_phi = L * (T[1] - T[3])    # Roll moment
        tau_theta = L * (T[0] - T[2])  # Pitch moment

        # Yaw from reaction torques
        Q = self.quad.c * omega**2
        tau_psi = -Q[0] + Q[1] - Q[2] + Q[3]

        torques = np.array([tau_phi, tau_theta, tau_psi])

        return T_total, torques, T, ge_factors

    def dynamics_with_partial_ge(self, state: np.ndarray, t: float,
                                  controller) -> np.ndarray:
        """
        State derivatives with partial ground effect.

        Args:
            state: Current state
            t: Time
            controller: Control function

        Returns:
            State derivatives
        """
        # Get control
        omega = controller(state, t)

        # Compute forces with partial ground effect
        T, tau, _, _ = self.compute_forces_torques_partial_ge(omega, state)

        # Extract state
        x, y, z = state[0:3]
        vx, vy, vz = state[3:6]
        phi, theta, psi = state[6:9]
        p, q, r = state[9:12]

        # Rotation matrix
        R = self.quad.rotation_matrix(phi, theta, psi)

        # Translational dynamics
        F_body = np.array([0, 0, T])
        F_inertial = R @ F_body - np.array([0, 0, self.quad.m * self.quad.g])
        acc = F_inertial / self.quad.m

        # Rotational dynamics
        Jxx, Jyy, Jzz = self.quad.J[0, 0], self.quad.J[1, 1], self.quad.J[2, 2]

        p_dot = (tau[0] + (Jyy - Jzz) * q * r) / Jxx
        q_dot = (tau[1] + (Jzz - Jxx) * p * r) / Jyy
        r_dot = (tau[2] + (Jxx - Jyy) * p * q) / Jzz

        # Euler angle rates
        phi_dot = p + q * np.sin(phi) * np.tan(theta) + r * np.cos(phi) * np.tan(theta)
        theta_dot = q * np.cos(phi) - r * np.sin(phi)
        psi_dot = q * np.sin(phi) / np.cos(theta) + r * np.cos(phi) / np.cos(theta)

        state_dot = np.array([
            vx, vy, vz,
            acc[0], acc[1], acc[2],
            phi_dot, theta_dot, psi_dot,
            p_dot, q_dot, r_dot
        ])

        return state_dot


def simulate_partial_ground_effect(quad: QuadrotorDynamics,
                                   controller: PIDController,
                                   obstacle_config: dict,
                                   trajectory: dict,
                                   duration: float = 15.0,
                                   dt: float = 0.01) -> dict:
    """
    Simulate quadrotor flying over an obstacle with partial ground effect.

    Args:
        quad: QuadrotorDynamics instance
        controller: Controller instance
        obstacle_config: Obstacle parameters
        trajectory: Trajectory parameters (x_vel, z_ref)
        duration: Simulation duration
        dt: Time step

    Returns:
        Dictionary with results
    """
    # Create partial GE simulator
    sim = PartialGroundEffectSimulation(quad, obstacle_config)

    # Initial state
    z_ref = trajectory['z_ref']
    state0 = np.array([
        trajectory['x_start'], 0, z_ref,  # position
        trajectory['x_vel'], 0, 0,        # velocity
        0, 0, 0,                           # angles
        0, 0, 0                            # angular rates
    ])

    # Time vector
    t = np.arange(0, duration, dt)
    n_steps = len(t)

    # Storage
    states = np.zeros((n_steps, 12))
    rotor_heights = np.zeros((n_steps, 4))
    ge_factors = np.zeros((n_steps, 4))
    rotor_thrusts = np.zeros((n_steps, 4))

    states[0] = state0

    # Simulate
    print("🚁 Simulating partial ground effect...")
    ref = {'z': z_ref, 'phi': 0, 'theta': 0, 'psi': 0}

    for i in range(1, n_steps):
        # Control
        omega = controller.control(states[i-1], t[i-1], ref)

        # Compute dynamics
        state_dot = sim.dynamics_with_partial_ge(states[i-1], t[i-1], lambda s, t: omega)

        # Integrate (Euler method for simplicity)
        states[i] = states[i-1] + state_dot * dt

        # Record ground effect data
        rotor_heights[i] = sim.get_rotor_ground_heights(states[i])
        _, _, T, ge = sim.compute_forces_torques_partial_ge(omega, states[i])
        rotor_thrusts[i] = T
        ge_factors[i] = ge

        if i % 1000 == 0:
            print(f"  Progress: {i/n_steps*100:.1f}%")

    print("✅ Simulation complete!")

    # Pack results
    results = {
        't': t,
        'states': states,
        'rotor_heights': rotor_heights,
        'ge_factors': ge_factors,
        'rotor_thrusts': rotor_thrusts,
        'obstacle': obstacle_config
    }

    return results


def plot_partial_ground_effect_results(results: dict, quad: QuadrotorDynamics):
    """
    Create comprehensive visualization of partial ground effect.

    Args:
        results: Simulation results
        quad: QuadrotorDynamics instance
    """
    t = results['t']
    states = results['states']
    rotor_heights = results['rotor_heights']
    ge_factors = results['ge_factors']
    obstacle = results['obstacle']
    R = quad.R

    fig = plt.figure(figsize=(16, 12))

    # Create grid
    gs = fig.add_gridspec(4, 3, hspace=0.3, wspace=0.3)

    # 1. Trajectory view (top)
    ax1 = fig.add_subplot(gs[0, :])
    ax1.plot(states[:, 0], states[:, 2], 'b-', linewidth=2, label='Quadrotor trajectory')

    # Draw obstacle
    obs_width = obstacle['x_end'] - obstacle['x_start']
    rect = Rectangle((obstacle['x_start'], 0), obs_width, obstacle['height'],
                     facecolor='gray', edgecolor='black', linewidth=2, alpha=0.7,
                     label='Obstacle')
    ax1.add_patch(rect)

    # Mark ground effect zones
    x_min, x_max = states[:, 0].min(), states[:, 0].max()
    ax1.axhline(y=obstacle['height'] + 5*R, color='r', linestyle='--',
                alpha=0.3, linewidth=1, label=f'GE limit (h=5R)')
    ax1.axhline(y=obstacle['height'] + R, color='orange', linestyle='--',
                alpha=0.5, linewidth=1, label=f'Strong GE (h=R)')

    ax1.set_xlabel('X Position [m]', fontsize=11)
    ax1.set_ylabel('Z Position [m]', fontsize=11)
    ax1.set_title('Quadrotor Trajectory - Side View', fontsize=13, fontweight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=9, loc='upper right')
    ax1.set_xlim(x_min - 0.5, x_max + 0.5)

    # 2. Rotor heights over time
    ax2 = fig.add_subplot(gs[1, 0])
    for i in range(4):
        ax2.plot(t, rotor_heights[:, i]*100, linewidth=2, label=f'Rotor {i+1}')
    ax2.axhline(y=R*100, color='r', linestyle='--', alpha=0.5, label='R')
    ax2.set_xlabel('Time [s]', fontsize=10)
    ax2.set_ylabel('Height [cm]', fontsize=10)
    ax2.set_title('Rotor Heights Above Surface', fontsize=11, fontweight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=9)

    # 3. Ground effect factors
    ax3 = fig.add_subplot(gs[1, 1])
    for i in range(4):
        ax3.plot(t, ge_factors[:, i], linewidth=2, label=f'Rotor {i+1}')
    ax3.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
    ax3.set_xlabel('Time [s]', fontsize=10)
    ax3.set_ylabel('Ground Effect Factor', fontsize=10)
    ax3.set_title('GE Thrust Multiplier per Rotor', fontsize=11, fontweight='bold')
    ax3.grid(True, alpha=0.3)
    ax3.legend(fontsize=9)

    # 4. Euler angles
    ax4 = fig.add_subplot(gs[1, 2])
    ax4.plot(t, np.rad2deg(states[:, 6]), 'r-', linewidth=2, label='Roll (φ)')
    ax4.plot(t, np.rad2deg(states[:, 7]), 'g-', linewidth=2, label='Pitch (θ)')
    ax4.plot(t, np.rad2deg(states[:, 8]), 'b-', linewidth=2, label='Yaw (ψ)')
    ax4.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    ax4.set_xlabel('Time [s]', fontsize=10)
    ax4.set_ylabel('Angle [deg]', fontsize=10)
    ax4.set_title('Attitude Disturbance', fontsize=11, fontweight='bold')
    ax4.grid(True, alpha=0.3)
    ax4.legend(fontsize=9)

    # 5. X position vs time
    ax5 = fig.add_subplot(gs[2, 0])
    ax5.plot(t, states[:, 0], 'b-', linewidth=2)
    ax5.axhline(y=obstacle['x_start'], color='gray', linestyle='--', alpha=0.5, label='Obstacle start')
    ax5.axhline(y=obstacle['x_end'], color='gray', linestyle='--', alpha=0.5, label='Obstacle end')
    ax5.fill_between([t[0], t[-1]], obstacle['x_start'], obstacle['x_end'],
                     alpha=0.2, color='red', label='Over obstacle')
    ax5.set_xlabel('Time [s]', fontsize=10)
    ax5.set_ylabel('X Position [m]', fontsize=10)
    ax5.set_title('Forward Position', fontsize=11, fontweight='bold')
    ax5.grid(True, alpha=0.3)
    ax5.legend(fontsize=9)

    # 6. Altitude tracking
    ax6 = fig.add_subplot(gs[2, 1])
    ax6.plot(t, states[:, 2]*100, 'b-', linewidth=2, label='Actual')
    z_ref = np.mean(states[:10, 2])  # Initial reference
    ax6.axhline(y=z_ref*100, color='r', linestyle='--', linewidth=2, label='Reference')
    ax6.set_xlabel('Time [s]', fontsize=10)
    ax6.set_ylabel('Altitude [cm]', fontsize=10)
    ax6.set_title('Altitude Control', fontsize=11, fontweight='bold')
    ax6.grid(True, alpha=0.3)
    ax6.legend(fontsize=9)

    # 7. Angular rates
    ax7 = fig.add_subplot(gs[2, 2])
    ax7.plot(t, np.rad2deg(states[:, 9]), 'r-', linewidth=2, label='p (roll rate)')
    ax7.plot(t, np.rad2deg(states[:, 10]), 'g-', linewidth=2, label='q (pitch rate)')
    ax7.plot(t, np.rad2deg(states[:, 11]), 'b-', linewidth=2, label='r (yaw rate)')
    ax7.set_xlabel('Time [s]', fontsize=10)
    ax7.set_ylabel('Angular Rate [deg/s]', fontsize=10)
    ax7.set_title('Angular Rates', fontsize=11, fontweight='bold')
    ax7.grid(True, alpha=0.3)
    ax7.legend(fontsize=9)

    # 8. Ground effect intensity map
    ax8 = fig.add_subplot(gs[3, :2])

    # Create 2D map showing which rotor is in ground effect when
    x_pos = states[:, 0]
    over_obstacle = (x_pos >= obstacle['x_start']) & (x_pos <= obstacle['x_end'])

    for i in range(4):
        # Highlight when rotor i is in strong ground effect
        strong_ge = (ge_factors[:, i] > 1.1) & over_obstacle
        if np.any(strong_ge):
            t_ge = t[strong_ge]
            ax8.fill_between(t_ge, i-0.4, i+0.4, alpha=0.5,
                           color=plt.cm.hot(np.mean(ge_factors[strong_ge, i])-1),
                           label=f'Rotor {i+1}' if i == 0 else '')

    ax8.set_xlabel('Time [s]', fontsize=10)
    ax8.set_ylabel('Rotor', fontsize=10)
    ax8.set_yticks([0, 1, 2, 3])
    ax8.set_yticklabels(['Rotor 1\n(Front)', 'Rotor 2\n(Right)',
                         'Rotor 3\n(Back)', 'Rotor 4\n(Left)'])
    ax8.set_title('Ground Effect Activity Map (Red = Strong GE)',
                 fontsize=11, fontweight='bold')
    ax8.grid(True, alpha=0.3, axis='x')

    # 9. Statistics panel
    ax9 = fig.add_subplot(gs[3, 2])
    ax9.axis('off')

    # Calculate statistics
    max_roll = np.max(np.abs(states[:, 6]))
    max_pitch = np.max(np.abs(states[:, 7]))
    max_ge = np.max(ge_factors)
    mean_altitude = np.mean(states[:, 2])
    altitude_std = np.std(states[:, 2])

    stats_text = f"""
    SIMULATION STATISTICS
    {'='*25}

    Max Roll:     {np.rad2deg(max_roll):.2f}°
    Max Pitch:    {np.rad2deg(max_pitch):.2f}°

    Max GE Factor: {max_ge:.3f}
    Max Thrust ↑:  {(max_ge-1)*100:.1f}%

    Mean Altitude: {mean_altitude*100:.2f} cm
    Altitude σ:    {altitude_std*100:.2f} cm

    Obstacle:
      Position: {obstacle['x_start']:.2f} - {obstacle['x_end']:.2f} m
      Height:   {obstacle['height']*100:.1f} cm

    Rotor Radius: {R*100:.1f} cm
    """

    ax9.text(0.1, 0.95, stats_text, transform=ax9.transAxes,
            fontsize=10, verticalalignment='top', fontfamily='monospace',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))

    plt.suptitle('Partial Ground Effect Simulation\nOne Rotor Passing Near Surface',
                fontsize=15, fontweight='bold', y=0.995)

    return fig


def create_trajectory_animation(results: dict, quad: QuadrotorDynamics,
                                filename: str = 'partial_ge_animation.png'):
    """
    Create snapshot frames showing quadrotor position over obstacle.

    Args:
        results: Simulation results
        quad: QuadrotorDynamics instance
        filename: Output filename
    """
    states = results['states']
    obstacle = results['obstacle']
    t = results['t']
    R = quad.R
    L = quad.L

    # Select key frames
    n_frames = 6
    indices = np.linspace(0, len(t)-1, n_frames, dtype=int)

    fig, axes = plt.subplots(2, 3, figsize=(15, 8))
    axes = axes.flatten()

    for idx, ax_idx in enumerate(indices):
        ax = axes[idx]

        state = states[ax_idx]
        x, y, z = state[0:3]
        phi, theta, psi = state[6:9]

        # Draw obstacle
        obs_width = obstacle['x_end'] - obstacle['x_start']
        rect = Rectangle((obstacle['x_start'], 0), obs_width, obstacle['height'],
                        facecolor='gray', edgecolor='black', linewidth=2, alpha=0.7)
        ax.add_patch(rect)

        # Draw ground
        x_range = [obstacle['x_start'] - 1, obstacle['x_end'] + 1]
        ax.plot(x_range, [0, 0], 'k-', linewidth=3)

        # Draw quadrotor (simplified top view projection)
        # Rotor positions (X configuration)
        rotor_angles = [45, 135, 225, 315]  # degrees
        for i, angle_deg in enumerate(rotor_angles):
            angle = np.deg2rad(angle_deg) + theta  # Add pitch
            rx = x + L * np.cos(angle)
            rz = z + L * np.sin(angle)

            # Draw rotor
            color = 'red' if i == 2 else 'blue'  # Highlight rotor 3 (back)
            circle = Circle((rx, rz), R, facecolor=color, edgecolor='black',
                          alpha=0.6, linewidth=2)
            ax.add_patch(circle)
            ax.text(rx, rz, f'{i+1}', ha='center', va='center',
                   fontsize=10, fontweight='bold', color='white')

        # Draw center body
        circle = Circle((x, z), R*0.5, facecolor='yellow', edgecolor='black',
                       linewidth=2)
        ax.add_patch(circle)

        # Draw arms
        for angle_deg in rotor_angles:
            angle = np.deg2rad(angle_deg) + theta
            rx = x + L * np.cos(angle)
            rz = z + L * np.sin(angle)
            ax.plot([x, rx], [z, rz], 'k-', linewidth=3)

        # Set limits and labels
        ax.set_xlim(obstacle['x_start'] - 1, obstacle['x_end'] + 1)
        ax.set_ylim(-0.2, max(1.0, z + 0.3))
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel('X [m]', fontsize=10)
        ax.set_ylabel('Z [m]', fontsize=10)
        ax.set_title(f't = {t[ax_idx]:.2f}s, θ = {np.rad2deg(theta):.1f}°',
                    fontsize=11, fontweight='bold')

    plt.suptitle('Partial Ground Effect: Quadrotor Passing Over Obstacle\n(Red = Rotor 3 experiencing ground effect)',
                fontsize=14, fontweight='bold')
    plt.tight_layout()

    return fig


if __name__ == "__main__":
    print("\n" + "="*70)
    print("PARTIAL GROUND EFFECT SIMULATION")
    print("One rotor passing near a surface at distance < R")
    print("="*70)

    # PQUAD parameters
    mass = 1.4
    rotor_radius = 0.12  # 12 cm
    rotor_separation = 0.25
    arm_length = rotor_separation / np.sqrt(2)

    inertia = np.diag([0.01, 0.01, 0.02])
    thrust_coeff = 1e-5
    drag_coeff = 1e-7

    print(f"\n📋 Quadrotor Parameters:")
    print(f"   Rotor radius (R): {rotor_radius*100:.1f} cm")
    print(f"   Arm length (L): {arm_length*100:.1f} cm")
    print(f"   Mass: {mass} kg")

    # Create quadrotor
    quad = QuadrotorDynamics(
        mass=mass,
        inertia=inertia,
        rotor_radius=rotor_radius,
        rotor_separation=rotor_separation,
        arm_length=arm_length,
        thrust_coeff=thrust_coeff,
        drag_coeff=drag_coeff,
        body_lift_coeff=0.0  # Disable for partial GE
    )

    # Create controller
    controller = PIDController(
        quad,
        Kp_att=np.array([8.0, 8.0, 3.0]),
        Kd_att=np.array([4.0, 4.0, 1.5]),
        Kp_z=15.0, Kd_z=8.0, Ki_z=2.0
    )

    # Define obstacle (flat surface at height)
    obstacle_height = 0.15  # 15 cm - so rotor at 30cm is at 15cm above obstacle
    obstacle = {
        'x_start': 2.0,
        'x_end': 4.0,
        'height': obstacle_height
    }

    print(f"\n📦 Obstacle Configuration:")
    print(f"   Position: {obstacle['x_start']} m to {obstacle['x_end']} m")
    print(f"   Height: {obstacle['height']*100:.1f} cm")
    print(f"   Width: {obstacle['x_end']-obstacle['x_start']:.1f} m")

    # Define trajectory
    flight_altitude = 0.30  # 30 cm above ground
    clearance_over_obstacle = flight_altitude - obstacle_height

    print(f"\n✈️  Flight Parameters:")
    print(f"   Altitude: {flight_altitude*100:.1f} cm (above ground)")
    print(f"   Clearance over obstacle: {clearance_over_obstacle*100:.1f} cm")
    print(f"   Clearance in rotor radii: {clearance_over_obstacle/rotor_radius:.2f}R")

    if clearance_over_obstacle < rotor_radius:
        print(f"   ⚠️  STRONG GROUND EFFECT EXPECTED (< R)!")

    trajectory = {
        'x_start': 0.0,
        'x_vel': 0.3,  # 30 cm/s forward
        'z_ref': flight_altitude
    }

    # Run simulation
    print(f"\n🚀 Starting simulation...")
    results = simulate_partial_ground_effect(
        quad=quad,
        controller=controller,
        obstacle_config=obstacle,
        trajectory=trajectory,
        duration=15.0,
        dt=0.01
    )

    # Analyze results
    print(f"\n📊 Analysis:")
    states = results['states']
    ge_factors = results['ge_factors']

    max_roll = np.max(np.abs(states[:, 6]))
    max_pitch = np.max(np.abs(states[:, 7]))
    max_ge = np.max(ge_factors)

    print(f"   Max attitude disturbance:")
    print(f"     Roll:  {np.rad2deg(max_roll):.2f}°")
    print(f"     Pitch: {np.rad2deg(max_pitch):.2f}°")
    print(f"   Max ground effect factor: {max_ge:.3f}")
    print(f"   Max thrust increase: {(max_ge-1)*100:.1f}%")

    # Generate plots
    print(f"\n📈 Generating visualizations...")

    fig1 = plot_partial_ground_effect_results(results, quad)
    fig1.savefig('partial_ge_detailed.png', dpi=150, bbox_inches='tight')
    print(f"   ✅ Saved: partial_ge_detailed.png")

    fig2 = create_trajectory_animation(results, quad)
    fig2.savefig('partial_ge_snapshots.png', dpi=150, bbox_inches='tight')
    print(f"   ✅ Saved: partial_ge_snapshots.png")

    print(f"\n" + "="*70)
    print("✅ SIMULATION COMPLETE!")
    print("="*70)
    print(f"\nGenerated files:")
    print(f"  • partial_ge_detailed.png - Comprehensive analysis")
    print(f"  • partial_ge_snapshots.png - Key trajectory frames")
    print(f"\n🎉 Check the plots to see the partial ground effect in action!")
