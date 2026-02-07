"""
Simplified Partial Ground Effect Demonstration
Shows the key concept without full dynamics simulation.
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyArrowPatch
from matplotlib.animation import FuncAnimation
from ground_effect_models import SingleRotorPFI


def demonstrate_partial_ground_effect():
    """
    Create visualization showing partial ground effect concept.
    """
    # Parameters
    R = 0.12  # rotor radius (m)
    L = 0.18  # arm length (m)
    obstacle_height = 0.15  # 15 cm
    flight_altitude = 0.30  # 30 cm

    # Create single rotor model
    ge_model = SingleRotorPFI(R)

    # Define trajectory points
    x_positions = np.linspace(0, 5, 8)
    obstacle_start = 2.0
    obstacle_end = 4.0

    # Calculate ground effect for each position
    fig = plt.figure(figsize=(16, 10))

    # Create snapshot frames
    n_frames = 8
    for idx in range(n_frames):
        ax = plt.subplot(2, 4, idx+1)

        x = x_positions[idx]
        z = flight_altitude

        # Determine if over obstacle
        over_obstacle = (obstacle_start <= x <= obstacle_end)

        # Draw ground
        ax.plot([0, 5], [0, 0], 'k-', linewidth=3)

        # Draw obstacle if present
        if obstacle_start < x + 0.5 and obstacle_end > x - 0.5:
            rect = Rectangle((obstacle_start, 0),
                           obstacle_end - obstacle_start, obstacle_height,
                           facecolor='gray', edgecolor='black',
                           linewidth=2, alpha=0.7)
            ax.add_patch(rect)

        # Rotor positions (X configuration)
        # Rotor 1: front, Rotor 2: right, Rotor 3: back, Rotor 4: left
        rotor_positions = [
            (x + L, z),      # Front
            (x, z + L),      # Right
            (x - L, z),      # Back
            (x, z - L)       # Left
        ]

        rotor_labels = ['1\nFront', '2\nRight', '3\nBack', '4\nLeft']

        # Calculate ground height for each rotor
        rotor_heights = []
        ge_factors = []

        for i, (rx, rz) in enumerate(rotor_positions):
            # Determine ground level under this rotor
            if obstacle_start <= rx <= obstacle_end:
                ground_level = obstacle_height
            else:
                ground_level = 0.0

            h = rz - ground_level
            rotor_heights.append(h)

            # Calculate ground effect
            if h > 0 and h < 5 * R:
                try:
                    ge = ge_model.thrust_ratio(h)
                except:
                    ge = 1.0
            else:
                ge = 1.0

            ge_factors.append(ge)

            # Draw rotor
            if ge > 1.05:  # Strong ground effect
                color = 'red'
                alpha = 0.8
                linewidth = 3
            else:
                color = 'blue'
                alpha = 0.5
                linewidth = 2

            circle = Circle((rx, rz), R, facecolor=color,
                          edgecolor='black', alpha=alpha, linewidth=linewidth)
            ax.add_patch(circle)

            # Draw thrust arrow (scaled by ground effect)
            arrow_length = 0.1 * ge
            arrow = FancyArrowPatch((rx, rz), (rx, rz + arrow_length),
                                  arrowstyle='->', mutation_scale=20,
                                  linewidth=2, color=color)
            ax.add_patch(arrow)

            # Label
            ax.text(rx, rz, f'{i+1}', ha='center', va='center',
                   fontsize=9, fontweight='bold', color='white')

        # Draw body
        circle = Circle((x, z), R*0.5, facecolor='yellow',
                       edgecolor='black', linewidth=2)
        ax.add_patch(circle)

        # Draw arms
        for rx, rz in rotor_positions:
            ax.plot([x, rx], [z, rz], 'k-', linewidth=2)

        # Add height annotations for rotor in ground effect
        for i, (rx, rz) in enumerate(rotor_positions):
            if ge_factors[i] > 1.05:
                h = rotor_heights[i]
                ground_level = obstacle_height if (obstacle_start <= rx <= obstacle_end) else 0.0

                # Draw height line
                ax.plot([rx + 0.15, rx + 0.15], [ground_level, rz],
                       'r--', linewidth=1.5, alpha=0.7)
                ax.text(rx + 0.2, (ground_level + rz)/2,
                       f'h={h*100:.1f}cm\n{h/R:.2f}R\nGE={ge_factors[i]:.3f}',
                       fontsize=8, color='red', fontweight='bold',
                       bbox=dict(boxstyle='round', facecolor='white', alpha=0.8))

        # Set limits
        ax.set_xlim(x - 0.8, x + 0.8)
        ax.set_ylim(-0.1, 0.6)
        ax.set_aspect('equal')
        ax.grid(True, alpha=0.3)
        ax.set_xlabel('X [m]', fontsize=9)
        ax.set_ylabel('Z [m]', fontsize=9)

        # Title with status
        status = "OVER OBSTACLE" if over_obstacle else "Clear flight"
        max_ge = max(ge_factors)
        title = f'Position: x={x:.2f}m\n{status}\nMax GE: {max_ge:.3f}'
        ax.set_title(title, fontsize=10, fontweight='bold',
                    color='red' if max_ge > 1.05 else 'blue')

    plt.suptitle('Partial Ground Effect: Quadrotor Passing Over Obstacle\n' +
                'Red = Strong Ground Effect (GE > 1.05), Blue = Normal Flight\n' +
                f'Obstacle: {obstacle_start:.1f}-{obstacle_end:.1f}m, Height={obstacle_height*100:.0f}cm',
                fontsize=13, fontweight='bold')
    plt.tight_layout()

    return fig


def plot_ground_effect_vs_position():
    """
    Plot ground effect factors as function of quadrotor position.
    """
    R = 0.12
    L = 0.18
    obstacle_height = 0.15
    flight_altitude = 0.30
    obstacle_start = 2.0
    obstacle_end = 4.0

    ge_model = SingleRotorPFI(R)

    # X positions
    x_positions = np.linspace(0, 5, 100)

    # Calculate GE for each rotor at each position
    ge_front = []
    ge_back = []
    ge_left = []
    ge_right = []

    for x in x_positions:
        # Rotor positions
        rotors = {
            'front': x + L,
            'back': x - L,
            'right': x,
            'left': x
        }

        for name, rx in rotors.items():
            # Ground level under rotor
            if obstacle_start <= rx <= obstacle_end:
                ground_level = obstacle_height
            else:
                ground_level = 0.0

            h = flight_altitude - ground_level

            # Calculate GE
            if h > 0 and h < 5 * R:
                try:
                    ge = ge_model.thrust_ratio(h)
                except:
                    ge = 1.0
            else:
                ge = 1.0

            if name == 'front':
                ge_front.append(ge)
            elif name == 'back':
                ge_back.append(ge)
            elif name == 'left':
                ge_left.append(ge)
            elif name == 'right':
                ge_right.append(ge)

    # Plot
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 10))

    # Ground effect factors
    ax1.plot(x_positions, ge_front, 'r-', linewidth=2.5, label='Rotor 1 (Front)')
    ax1.plot(x_positions, ge_right, 'g-', linewidth=2.5, label='Rotor 2 (Right)')
    ax1.plot(x_positions, ge_back, 'b-', linewidth=2.5, label='Rotor 3 (Back)')
    ax1.plot(x_positions, ge_left, 'm-', linewidth=2.5, label='Rotor 4 (Left)')

    # Highlight obstacle region
    ax1.axvspan(obstacle_start, obstacle_end, alpha=0.2, color='gray', label='Obstacle region')
    ax1.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)

    ax1.set_xlabel('Quadrotor X Position [m]', fontsize=12)
    ax1.set_ylabel('Ground Effect Factor', fontsize=12)
    ax1.set_title('Ground Effect per Rotor vs Position', fontsize=14, fontweight='bold')
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=11, loc='upper left')
    ax1.set_ylim(0.95, 1.35)

    # Moment calculation (simplified)
    moment_pitch = np.array(ge_front) - np.array(ge_back)
    moment_roll = np.array(ge_right) - np.array(ge_left)

    ax2.plot(x_positions, moment_pitch, 'r-', linewidth=2.5, label='Pitch Moment (Front - Back)')
    ax2.plot(x_positions, moment_roll, 'b-', linewidth=2.5, label='Roll Moment (Right - Left)')
    ax2.axvspan(obstacle_start, obstacle_end, alpha=0.2, color='gray', label='Obstacle region')
    ax2.axhline(y=0, color='k', linestyle='--', alpha=0.5)

    ax2.set_xlabel('Quadrotor X Position [m]', fontsize=12)
    ax2.set_ylabel('Normalized Disturbing Moment', fontsize=12)
    ax2.set_title('Asymmetric Moments Due to Partial Ground Effect', fontsize=14, fontweight='bold')
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=11)

    # Add annotations
    ax2.text(2.5, 0.15, '⚠️ Nose-down moment\n(back rotor over obstacle)',
            fontsize=10, ha='center', bbox=dict(boxstyle='round', facecolor='yellow', alpha=0.7))

    plt.tight_layout()
    return fig


def create_summary_diagram():
    """
    Create educational diagram explaining partial ground effect.
    """
    fig = plt.figure(figsize=(16, 10))

    # Diagram 1: Normal flight (no GE)
    ax1 = plt.subplot(2, 2, 1)
    ax1.set_title('A) Normal Flight - No Ground Effect', fontsize=12, fontweight='bold')

    z = 1.0
    x = 2.5
    L = 0.18
    R = 0.12

    rotors = [(x+L, z), (x, z+L), (x-L, z), (x, z-L)]
    for i, (rx, rz) in enumerate(rotors):
        circle = Circle((rx, rz), R, facecolor='blue', edgecolor='black', alpha=0.5, linewidth=2)
        ax1.add_patch(circle)
        # Equal thrust arrows
        arrow = FancyArrowPatch((rx, rz), (rx, rz + 0.15),
                              arrowstyle='->', mutation_scale=20, linewidth=2, color='blue')
        ax1.add_patch(arrow)
        ax1.text(rx, rz, f'{i+1}', ha='center', va='center', fontsize=10, fontweight='bold', color='white')

    ax1.plot([0, 5], [0, 0], 'k-', linewidth=3)
    ax1.set_xlim(1.5, 3.5)
    ax1.set_ylim(-0.1, 1.5)
    ax1.set_aspect('equal')
    ax1.grid(True, alpha=0.3)
    ax1.text(2.5, 0.3, 'All rotors: Equal thrust\n✅ Balanced', ha='center',
            fontsize=11, bbox=dict(boxstyle='round', facecolor='lightgreen', alpha=0.7))

    # Diagram 2: Partial GE
    ax2 = plt.subplot(2, 2, 2)
    ax2.set_title('B) Partial Ground Effect - One Rotor Near Surface', fontsize=12, fontweight='bold')

    z = 0.30
    obstacle_height = 0.15
    rect = Rectangle((1.5, 0), 2, obstacle_height, facecolor='gray', edgecolor='black', linewidth=2, alpha=0.7)
    ax2.add_patch(rect)

    rotors = [(x+L, z), (x, z+L), (x-L, z), (x, z-L)]
    ge_factors = [1.0, 1.0, 1.21, 1.0]  # Back rotor has GE

    for i, ((rx, rz), ge) in enumerate(zip(rotors, ge_factors)):
        color = 'red' if ge > 1.05 else 'blue'
        circle = Circle((rx, rz), R, facecolor=color, edgecolor='black',
                       alpha=0.8 if ge > 1.05 else 0.5, linewidth=3 if ge > 1.05 else 2)
        ax2.add_patch(circle)

        arrow_length = 0.15 * ge
        arrow = FancyArrowPatch((rx, rz), (rx, rz + arrow_length),
                              arrowstyle='->', mutation_scale=20, linewidth=3 if ge > 1.05 else 2,
                              color=color)
        ax2.add_patch(arrow)
        ax2.text(rx, rz, f'{i+1}', ha='center', va='center', fontsize=10, fontweight='bold', color='white')

        if ge > 1.05:
            ax2.text(rx+0.25, rz, f'+{(ge-1)*100:.0f}%', fontsize=10, color='red', fontweight='bold')

    ax2.plot([0, 5], [0, 0], 'k-', linewidth=3)
    ax2.set_xlim(1.5, 3.5)
    ax2.set_ylim(-0.1, 0.7)
    ax2.set_aspect('equal')
    ax2.grid(True, alpha=0.3)
    ax2.text(2.5, 0.05, 'Back rotor: +21% thrust\n⚠️ Nose-down moment!', ha='center',
            fontsize=11, bbox=dict(boxstyle='round', facecolor='orange', alpha=0.7))

    # Diagram 3: Moment illustration
    ax3 = plt.subplot(2, 2, 3)
    ax3.set_title('C) Disturbing Moment Created', fontsize=12, fontweight='bold')

    # Simple side view
    ax3.plot([2, 3], [0.3, 0.3], 'k-', linewidth=4)  # Body
    ax3.plot([2, 2], [0.3, 0.4], 'b-', linewidth=3)  # Front rotor
    ax3.plot([3, 3], [0.3, 0.5], 'r-', linewidth=3)  # Back rotor (longer = more thrust)

    # Arrows
    ax3.arrow(2, 0.4, 0, 0.1, head_width=0.05, head_length=0.05, fc='blue', ec='blue')
    ax3.arrow(3, 0.5, 0, 0.15, head_width=0.05, head_length=0.05, fc='red', ec='red')

    # Curved moment arrow
    ax3.annotate('', xy=(2.7, 0.25), xytext=(2.3, 0.25),
                arrowprops=dict(arrowstyle='->', lw=3, color='orange',
                              connectionstyle="arc3,rad=.5"))

    ax3.text(2, 0.55, 'T₁', fontsize=12, ha='center', color='blue', fontweight='bold')
    ax3.text(3, 0.72, 'T₃ (+21%)', fontsize=12, ha='center', color='red', fontweight='bold')
    ax3.text(2.5, 0.15, 'Nose-down\nmoment', fontsize=11, ha='center',
            color='orange', fontweight='bold')

    ax3.set_xlim(1.5, 3.5)
    ax3.set_ylim(0, 0.8)
    ax3.axis('off')

    # Diagram 4: Key facts
    ax4 = plt.subplot(2, 2, 4)
    ax4.axis('off')

    facts = """
    KEY OBSERVATIONS:
    ═══════════════════════════════════

    1. ASYMMETRIC THRUST
       • Back rotor: +21% thrust increase
       • Other rotors: Normal thrust
       • Creates force imbalance

    2. DISTURBING MOMENT
       • Nose-down pitching moment
       • Magnitude ∝ thrust difference × arm length
       • Can cause ~5-10° attitude error

    3. CONTROL CHALLENGES
       • PID controller must compensate
       • May cause oscillations
       • Requires GE-aware control

    4. WHEN IT OCCURS
       • Rotor height < R (rotor radius)
       • Flying near walls/obstacles
       • Aerial manipulation tasks
       • Landing/takeoff maneuvers

    5. SOLUTIONS
       • Disturbance observer
       • Feedforward compensation
       • Environment mapping
       • Height sensing per rotor
    """

    ax4.text(0.1, 0.95, facts, transform=ax4.transAxes,
            fontsize=10, verticalalignment='top', fontfamily='monospace',
            bbox=dict(boxstyle='round', facecolor='lightyellow', alpha=0.8))

    plt.suptitle('Partial Ground Effect in Multirotors\nNovel Phenomenon Unique to Multi-Rotor Aircraft',
                fontsize=15, fontweight='bold')
    plt.tight_layout()

    return fig


if __name__ == "__main__":
    print("\n" + "="*70)
    print("PARTIAL GROUND EFFECT - SIMPLIFIED DEMONSTRATION")
    print("="*70)

    print("\n📊 Generating visualizations...")

    # Generate figures
    print("   1. Creating position snapshots...")
    fig1 = demonstrate_partial_ground_effect()
    fig1.savefig('partial_ge_snapshots.png', dpi=150, bbox_inches='tight')
    print("      ✅ Saved: partial_ge_snapshots.png")

    print("   2. Creating ground effect vs position plot...")
    fig2 = plot_ground_effect_vs_position()
    fig2.savefig('partial_ge_analysis.png', dpi=150, bbox_inches='tight')
    print("      ✅ Saved: partial_ge_analysis.png")

    print("   3. Creating educational diagram...")
    fig3 = create_summary_diagram()
    fig3.savefig('partial_ge_explained.png', dpi=150, bbox_inches='tight')
    print("      ✅ Saved: partial_ge_explained.png")

    print("\n" + "="*70)
    print("✅ ALL VISUALIZATIONS COMPLETE!")
    print("="*70)
    print("\n📁 Generated files:")
    print("   • partial_ge_snapshots.png - 8 frames showing quadrotor passing obstacle")
    print("   • partial_ge_analysis.png - Ground effect factors and moments vs position")
    print("   • partial_ge_explained.png - Educational diagram explaining the phenomenon")
    print("\n🎓 Key insight: When one rotor passes near a surface (h < R),")
    print("   it generates more thrust than others, creating asymmetric moments!")
    print("\n" + "="*70)
