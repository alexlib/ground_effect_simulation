"""
Comprehensive demonstration of ground effect models for multirotors.
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')  # Non-interactive backend
import matplotlib.pyplot as plt
from ground_effect_models import (
    SingleRotorPFI,
    QuadrotorPFI,
    QuadrotorEnhanced,
    compare_all_models
)
from quadrotor_dynamics import (
    QuadrotorDynamics,
    PIDController,
    simulate_hover_with_ground_effect,
    plot_simulation_results
)


def demo_ground_effect_models():
    """Demonstrate the ground effect models."""
    print("\n" + "="*70)
    print("DEMO 1: Ground Effect Models")
    print("="*70)

    # Parameters for PQUAD quadrotor (from paper)
    R = 0.12  # rotor radius [m]
    d = 0.25  # rotor separation [m]

    print(f"\nQuadrotor: PQUAD")
    print(f"  Rotor radius: {R*1000:.0f} mm")
    print(f"  Rotor separation: {d*1000:.0f} mm")

    # Create models
    single = SingleRotorPFI(R)
    quad_basic = QuadrotorPFI(R, d)
    quad_enhanced = QuadrotorEnhanced(R, d, K_b=2.0)

    # Calculate thrust ratios at various heights
    heights = [0.5, 1.0, 2.0, 3.0, 4.0, 5.0]  # multiples of R

    print(f"\n{'Height':<12} {'z/R':<8} {'Single':<12} {'Quad':<12} {'Enhanced':<12}")
    print("-" * 70)

    for z_R in heights:
        z = z_R * R
        ratio_single = single.thrust_ratio(z)
        ratio_quad = quad_basic.thrust_ratio(z)
        ratio_enhanced = quad_enhanced.thrust_ratio(z)

        print(f"{z*100:>6.1f} cm    {z_R:<8.1f} {ratio_single:<12.4f} "
              f"{ratio_quad:<12.4f} {ratio_enhanced:<12.4f}")

    print(f"\nKey observations:")
    print(f"  • Ground effect significant up to z/R ≈ 5 for multirotors")
    print(f"  • At z/R = 2.0: Enhanced model shows {(quad_enhanced.thrust_ratio(2*R)-1)*100:.1f}% thrust increase")
    print(f"  • Single rotor model underestimates multirotor ground effect")

    # Generate comparison plot
    print(f"\n📊 Generating comparison plot...")
    fig = compare_all_models(R, d, z_R_range=(0.5, 6.0))
    plt.savefig('demo_model_comparison.png', dpi=150, bbox_inches='tight')
    print(f"   Saved: demo_model_comparison.png")

    # Plot individual model curves
    print(f"\n📊 Generating individual model plots...")
    fig1 = single.plot_ground_effect()
    plt.savefig('demo_single_rotor.png', dpi=150, bbox_inches='tight')
    print(f"   Saved: demo_single_rotor.png")

    fig2 = quad_enhanced.plot_ground_effect()
    plt.savefig('demo_enhanced_model.png', dpi=150, bbox_inches='tight')
    print(f"   Saved: demo_enhanced_model.png")

    # Compare different body lift coefficients
    print(f"\n📊 Comparing body lift coefficients (K_b)...")
    fig3 = quad_enhanced.compare_body_lift_coefficients([0.0, 1.0, 2.0, 3.0])
    plt.savefig('demo_body_lift_comparison.png', dpi=150, bbox_inches='tight')
    print(f"   Saved: demo_body_lift_comparison.png")


def demo_altitude_comparison():
    """Compare ground effect at different altitudes."""
    print("\n" + "="*70)
    print("DEMO 2: Altitude Comparison")
    print("="*70)

    R = 0.12
    d = 0.25
    model = QuadrotorEnhanced(R, d, K_b=2.0)

    altitudes_cm = [10, 20, 30, 50, 100]

    print(f"\n{'Altitude':<12} {'z/R':<10} {'Thrust Ratio':<15} {'% Increase':<12}")
    print("-" * 70)

    for alt_cm in altitudes_cm:
        z = alt_cm / 100.0  # convert to meters
        z_R = z / R
        ratio = model.thrust_ratio(z)
        increase = (ratio - 1.0) * 100

        print(f"{alt_cm:>6} cm     {z_R:<10.2f} {ratio:<15.4f} {increase:>6.2f}%")

    print(f"\n⚠️  Ground effect becomes negligible beyond ~60 cm (z/R ≈ 5)")


def demo_quadrotor_simulation():
    """Demonstrate quadrotor dynamics with ground effect."""
    print("\n" + "="*70)
    print("DEMO 3: Quadrotor Dynamics Simulation")
    print("="*70)

    # PQUAD parameters
    mass = 1.4  # kg
    rotor_radius = 0.12  # m
    rotor_separation = 0.25  # m
    arm_length = rotor_separation / np.sqrt(2)

    # Inertia matrix
    Ixx = 0.01
    Iyy = 0.01
    Izz = 0.02
    inertia = np.diag([Ixx, Iyy, Izz])

    # Thrust and drag coefficients
    thrust_coeff = 1e-5
    drag_coeff = 1e-7

    print(f"\nQuadrotor Specifications:")
    print(f"  Mass: {mass} kg")
    print(f"  Rotor radius: {rotor_radius*100} cm")
    print(f"  Arm length: {arm_length*100:.1f} cm")
    print(f"  Inertia (Ixx, Iyy, Izz): {Ixx}, {Iyy}, {Izz} kg·m²")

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
    print(f"\nPID Controller Gains:")
    Kp_att = np.array([8.0, 8.0, 3.0])
    Kd_att = np.array([4.0, 4.0, 1.5])
    Kp_z = 15.0
    Kd_z = 8.0
    Ki_z = 2.0

    print(f"  Attitude: Kp = {Kp_att}, Kd = {Kd_att}")
    print(f"  Altitude: Kp = {Kp_z}, Kd = {Kd_z}, Ki = {Ki_z}")

    controller = PIDController(quad, Kp_att, Kd_att, Kp_z, Kd_z, Ki_z)

    # Simulate at different altitudes
    test_altitudes = [0.24, 0.36, 0.6]  # meters (2R, 3R, 5R)

    print(f"\n🚁 Running simulations at different altitudes...")

    for i, z_ref in enumerate(test_altitudes, 1):
        z_over_R = z_ref / rotor_radius
        ge_ratio = quad.ground_effect_factor(z_ref)

        print(f"\n  Simulation {i}: z = {z_ref*100:.0f} cm (z/R = {z_over_R:.1f})")
        print(f"    Ground effect thrust ratio: {ge_ratio:.4f}")
        print(f"    Thrust increase: {(ge_ratio-1)*100:.2f}%")

        results = simulate_hover_with_ground_effect(
            quad=quad,
            controller=controller,
            z_ref=z_ref,
            duration=5.0,
            dt=0.01
        )

        # Calculate statistics
        z_final = results['z'][-1]
        z_error = abs(z_final - z_ref)
        z_std = np.std(results['z'][int(len(results['z'])*0.8):])  # Last 20%

        print(f"    Final altitude: {z_final*100:.2f} cm")
        print(f"    Tracking error: {z_error*100:.2f} cm")
        print(f"    Steady-state std: {z_std*100:.3f} cm")

        # Plot and save
        fig = plot_simulation_results(results, z_ref)
        filename = f'demo_simulation_z{int(z_ref*100)}cm.png'
        plt.savefig(filename, dpi=150, bbox_inches='tight')
        print(f"    📊 Saved: {filename}")
        plt.close()

    print(f"\n✅ All simulations completed successfully!")


def demo_partial_ground_effect():
    """Illustrate the partial ground effect concept."""
    print("\n" + "="*70)
    print("DEMO 4: Partial Ground Effect (Conceptual)")
    print("="*70)

    print(f"\nPartial Ground Effect occurs when only SOME rotors are near surfaces.")
    print(f"This creates asymmetric thrust distribution and disturbing moments.")

    R = 0.12
    single = SingleRotorPFI(R)

    print(f"\nExample: Quadrotor with one rotor at different heights")
    print(f"\nScenario: 3 rotors at z=1.0m (OGE), 1 rotor at varying heights")
    print(f"\n{'Rotor 1 Height':<18} {'Thrust Ratio':<15} {'Moment Arm':<12}")
    print("-" * 70)

    arm_length = 0.18  # m
    rotor_heights = [0.15, 0.24, 0.36, 0.48, 1.0]

    for z in rotor_heights:
        z_R = z / R
        ratio = single.thrust_ratio(z)
        # Simplified moment calculation
        delta_T_normalized = (ratio - 1.0)
        moment = delta_T_normalized * arm_length

        print(f"{z*100:>6.0f} cm (z/R={z_R:.1f})   {ratio:<15.4f} {moment:<12.4f} m")

    print(f"\n⚠️  This asymmetric moment can cause:")
    print(f"   • Unwanted tilting of the multirotor")
    print(f"   • Difficulty maintaining position near obstacles")
    print(f"   • Need for advanced control strategies")


def demo_practical_applications():
    """Show practical implications."""
    print("\n" + "="*70)
    print("DEMO 5: Practical Applications")
    print("="*70)

    R = 0.12
    model = QuadrotorEnhanced(R, 0.25, K_b=2.0)

    print(f"\n🔧 Practical Guidelines for Multirotor Operations:")

    print(f"\n1. TAKEOFF/LANDING:")
    print(f"   • Strong ground effect below {5*R*100:.0f} cm")
    print(f"   • At {2*R*100:.0f} cm: {(model.thrust_ratio(2*R)-1)*100:.1f}% extra thrust")
    print(f"   • Controller must compensate or reduce throttle")

    print(f"\n2. AERIAL MANIPULATION:")
    print(f"   • Hovering near surfaces requires GE-aware control")
    print(f"   • Partial GE can cause >10° attitude errors")
    print(f"   • Feedforward compensation recommended")

    print(f"\n3. INSPECTION TASKS:")
    print(f"   • Flying close to walls/structures")
    print(f"   • Need real-time height sensing for each rotor")
    print(f"   • Map-based or sensor-based GE estimation")

    print(f"\n4. ENERGY EFFICIENCY:")
    print(f"   • Ground effect reduces power consumption")
    print(f"   • At {2*R*100:.0f} cm: ~{(model.thrust_ratio(2*R)-1)*100:.0f}% less power needed")
    print(f"   • Can extend flight time near ground")


def main():
    """Run all demonstrations."""
    print("\n" + "="*70)
    print("GROUND EFFECT MODELS FOR MULTIROTORS - COMPREHENSIVE DEMO")
    print("Based on: Sanchez-Cuevas et al., 2017")
    print("="*70)

    # Run all demos
    demo_ground_effect_models()
    demo_altitude_comparison()
    demo_partial_ground_effect()
    demo_practical_applications()
    demo_quadrotor_simulation()

    print("\n" + "="*70)
    print("✅ ALL DEMOS COMPLETED")
    print("="*70)
    print(f"\n📁 Generated files:")
    print(f"   • demo_model_comparison.png")
    print(f"   • demo_single_rotor.png")
    print(f"   • demo_enhanced_model.png")
    print(f"   • demo_body_lift_comparison.png")
    print(f"   • demo_simulation_z24cm.png")
    print(f"   • demo_simulation_z36cm.png")
    print(f"   • demo_simulation_z60cm.png")
    print(f"\n📚 Usage:")
    print(f"   from ground_effect_models import QuadrotorEnhanced")
    print(f"   from quadrotor_dynamics import QuadrotorDynamics, PIDController")
    print(f"\n   # Create model")
    print(f"   model = QuadrotorEnhanced(rotor_radius=0.12, rotor_separation=0.25)")
    print(f"\n   # Get thrust ratio at 30cm height")
    print(f"   ratio = model.thrust_ratio(0.30)")
    print(f"\n   # Simulate quadrotor dynamics")
    print(f"   quad = QuadrotorDynamics(...)")
    print(f"   controller = PIDController(...)")
    print(f"   results = simulate_hover_with_ground_effect(...)")

    print(f"\n" + "="*70 + "\n")


if __name__ == "__main__":
    main()
