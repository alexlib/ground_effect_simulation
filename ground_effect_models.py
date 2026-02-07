"""
Ground Effect Models for Multirotors
Based on: "Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control"
by Sanchez-Cuevas et al., 2017

This module implements various ground effect models for single rotors and multirotors.
"""

import numpy as np
import matplotlib
matplotlib.use('Agg')  # Non-interactive backend
import matplotlib.pyplot as plt
from typing import Tuple, Optional


class SingleRotorPFI:
    """
    Potential Flow with Images (PFI) model for a single rotor.
    Classical helicopter ground effect model adapted for multirotors.

    Reference: Cheeseman & Bennett (1955), equation (2) in the paper.
    """

    def __init__(self, rotor_radius: float):
        """
        Initialize the single rotor PFI model.

        Args:
            rotor_radius: Radius of the rotor [m]
        """
        self.R = rotor_radius

    def thrust_ratio(self, z: float) -> float:
        """
        Calculate the thrust ratio T_IGE/T_OGE.

        Args:
            z: Vertical distance from rotor to ground [m]

        Returns:
            Thrust ratio (T_IGE/T_OGE): thrust in ground effect / thrust out of ground effect
        """
        if z <= 0:
            raise ValueError("Distance to ground must be positive")

        # Equation (2): T_IGE/T_OGE = 1 / (1 - (R/4z)²)
        ratio = 1.0 / (1.0 - (self.R / (4.0 * z))**2)
        return ratio

    def thrust_increment_vs_height(self, z_over_R: np.ndarray) -> np.ndarray:
        """
        Calculate thrust increment for various normalized heights.

        Args:
            z_over_R: Array of normalized heights (z/R)

        Returns:
            Array of thrust ratios
        """
        z_values = z_over_R * self.R
        return np.array([self.thrust_ratio(z) for z in z_values])

    def plot_ground_effect(self, z_R_range: Tuple[float, float] = (0.5, 4.0)):
        """
        Plot the ground effect curve for a single rotor.

        Args:
            z_R_range: Range of z/R values to plot (min, max)
        """
        z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)
        thrust_ratios = self.thrust_increment_vs_height(z_over_R)

        plt.figure(figsize=(10, 6))
        plt.plot(z_over_R, thrust_ratios, 'b-', linewidth=2, label='Single Rotor PFI')
        plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
        plt.xlabel('z/R (normalized height)', fontsize=12)
        plt.ylabel('$T_{IGE}/T_{OGE}$ (thrust ratio)', fontsize=12)
        plt.title('Single Rotor Ground Effect', fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=11)
        plt.tight_layout()
        return plt.gcf()


class QuadrotorPFI:
    """
    PFI model extended to a full quadrotor with 4 coplanar rotors.
    Accounts for aerodynamic interference between rotors.

    Reference: Equation (3) in the paper.
    """

    def __init__(self, rotor_radius: float, rotor_separation: float):
        """
        Initialize the quadrotor PFI model.

        Args:
            rotor_radius: Radius of each rotor [m]
            rotor_separation: Distance between adjacent rotor axes [m]
        """
        self.R = rotor_radius
        self.d = rotor_separation  # Distance between adjacent rotors
        self.b = np.sqrt(2) * rotor_separation  # Diagonal distance

    def thrust_ratio(self, z: float) -> float:
        """
        Calculate the thrust ratio for the full quadrotor.

        Args:
            z: Vertical distance from rotor plane to ground [m]

        Returns:
            Thrust ratio (T_IGE/T_OGE)
        """
        if z <= 0:
            raise ValueError("Distance to ground must be positive")

        # Equation (3): Full quadrotor with rotor interference
        R = self.R
        d = self.d

        # Term 1: Single rotor effect
        term1 = (R / (4.0 * z))**2

        # Term 2: Adjacent rotor interference (4 pairs)
        term2 = R**2 * (z / np.sqrt(d**2 + 4*z**2)**3)

        # Term 3: Diagonal rotor interference (2 pairs)
        term3 = (R**2 / 2.0) * (z / np.sqrt(2*d**2 + 4*z**2)**3)

        denominator = 1.0 - term1 - term2 - term3
        ratio = 1.0 / denominator

        return ratio

    def thrust_increment_vs_height(self, z_over_R: np.ndarray) -> np.ndarray:
        """
        Calculate thrust increment for various normalized heights.

        Args:
            z_over_R: Array of normalized heights (z/R)

        Returns:
            Array of thrust ratios
        """
        z_values = z_over_R * self.R
        return np.array([self.thrust_ratio(z) for z in z_values])

    def plot_ground_effect(self, z_R_range: Tuple[float, float] = (0.5, 6.0)):
        """
        Plot the ground effect curve for the quadrotor.

        Args:
            z_R_range: Range of z/R values to plot (min, max)
        """
        z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)
        thrust_ratios = self.thrust_increment_vs_height(z_over_R)

        # Also plot single rotor for comparison
        single_rotor = SingleRotorPFI(self.R)
        single_ratios = single_rotor.thrust_increment_vs_height(z_over_R)

        plt.figure(figsize=(10, 6))
        plt.plot(z_over_R, single_ratios, 'k--', linewidth=2, label='Single Rotor')
        plt.plot(z_over_R, thrust_ratios, 'b-', linewidth=2, label='Quadrotor (no body lift)')
        plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
        plt.xlabel('z/R (normalized height)', fontsize=12)
        plt.ylabel('$T_{IGE}/T_{OGE}$ (thrust ratio)', fontsize=12)
        plt.title('Quadrotor Ground Effect (PFI Model)', fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=11)
        plt.tight_layout()
        return plt.gcf()


class QuadrotorEnhanced:
    """
    Enhanced quadrotor model including the "fountain effect" body lift term.
    This is the most accurate model matching experimental data.

    Reference: Equation (4) in the paper.
    """

    def __init__(self, rotor_radius: float, rotor_separation: float,
                 body_lift_coeff: float = 2.0):
        """
        Initialize the enhanced quadrotor model.

        Args:
            rotor_radius: Radius of each rotor [m]
            rotor_separation: Distance between adjacent rotor axes [m]
            body_lift_coeff: Empirical body lift coefficient K_b (default: 2.0)
        """
        self.R = rotor_radius
        self.d = rotor_separation
        self.b = np.sqrt(2) * rotor_separation  # Diagonal distance
        self.K_b = body_lift_coeff

    def thrust_ratio(self, z: float) -> float:
        """
        Calculate the thrust ratio including fountain effect body lift.

        Args:
            z: Vertical distance from rotor plane to ground [m]

        Returns:
            Thrust ratio (T_IGE/T_OGE)
        """
        if z <= 0:
            raise ValueError("Distance to ground must be positive")

        # Equation (4): Enhanced model with body lift
        R = self.R
        d = self.d
        b = self.b
        K_b = self.K_b

        # Term 1: Single rotor effect
        term1 = (R / (4.0 * z))**2

        # Term 2: Adjacent rotor interference
        term2 = R**2 * (z / np.sqrt(d**2 + 4*z**2)**3)

        # Term 3: Diagonal rotor interference
        term3 = (R**2 / 2.0) * (z / np.sqrt(2*d**2 + 4*z**2)**3)

        # Term 4: Body lift due to fountain effect (central recirculation)
        term4 = 2 * R**2 * (z / np.sqrt(b**2 + 4*z**2)**3) * K_b

        denominator = 1.0 - term1 - term2 - term3 - term4
        ratio = 1.0 / denominator

        return ratio

    def thrust_increment_vs_height(self, z_over_R: np.ndarray) -> np.ndarray:
        """
        Calculate thrust increment for various normalized heights.

        Args:
            z_over_R: Array of normalized heights (z/R)

        Returns:
            Array of thrust ratios
        """
        z_values = z_over_R * self.R
        return np.array([self.thrust_ratio(z) for z in z_values])

    def plot_ground_effect(self, z_R_range: Tuple[float, float] = (0.5, 6.0)):
        """
        Plot the enhanced ground effect curve with comparison.

        Args:
            z_R_range: Range of z/R values to plot (min, max)
        """
        z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)
        thrust_ratios = self.thrust_increment_vs_height(z_over_R)

        # Plot comparisons
        single_rotor = SingleRotorPFI(self.R)
        single_ratios = single_rotor.thrust_increment_vs_height(z_over_R)

        quad_basic = QuadrotorPFI(self.R, self.d)
        quad_ratios = quad_basic.thrust_increment_vs_height(z_over_R)

        plt.figure(figsize=(10, 6))
        plt.plot(z_over_R, single_ratios, 'k--', linewidth=2, label='Single Rotor')
        plt.plot(z_over_R, quad_ratios, 'b--', linewidth=2,
                label='Quadrotor PFI (no body lift)')
        plt.plot(z_over_R, thrust_ratios, 'r-', linewidth=2.5,
                label=f'Enhanced Model (K_b={self.K_b})')
        plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
        plt.xlabel('z/R (normalized height)', fontsize=12)
        plt.ylabel('$T_{IGE}/T_{OGE}$ (thrust ratio)', fontsize=12)
        plt.title('Quadrotor Ground Effect - Enhanced Model with Fountain Effect',
                 fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=11)
        plt.tight_layout()
        return plt.gcf()

    def compare_body_lift_coefficients(self, K_b_values: list,
                                       z_R_range: Tuple[float, float] = (0.5, 6.0)):
        """
        Compare the effect of different body lift coefficients.

        Args:
            K_b_values: List of body lift coefficients to compare
            z_R_range: Range of z/R values to plot
        """
        z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)

        plt.figure(figsize=(10, 6))

        for K_b in K_b_values:
            model = QuadrotorEnhanced(self.R, self.d, K_b)
            thrust_ratios = model.thrust_increment_vs_height(z_over_R)
            plt.plot(z_over_R, thrust_ratios, linewidth=2, label=f'K_b = {K_b}')

        plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
        plt.xlabel('z/R (normalized height)', fontsize=12)
        plt.ylabel('$T_{IGE}/T_{OGE}$ (thrust ratio)', fontsize=12)
        plt.title('Effect of Body Lift Coefficient on Ground Effect', fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=11)
        plt.tight_layout()
        return plt.gcf()


def compare_all_models(rotor_radius: float = 0.12,
                       rotor_separation: float = 0.25,
                       z_R_range: Tuple[float, float] = (0.5, 6.0)):
    """
    Generate a comparison plot of all ground effect models.

    Args:
        rotor_radius: Radius of rotors [m]
        rotor_separation: Distance between adjacent rotor axes [m]
        z_R_range: Range of z/R values to plot
    """
    z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)

    # Create models
    single = SingleRotorPFI(rotor_radius)
    quad_basic = QuadrotorPFI(rotor_radius, rotor_separation)
    quad_enhanced = QuadrotorEnhanced(rotor_radius, rotor_separation, body_lift_coeff=2.0)

    # Calculate ratios
    single_ratios = single.thrust_increment_vs_height(z_over_R)
    quad_ratios = quad_basic.thrust_increment_vs_height(z_over_R)
    enhanced_ratios = quad_enhanced.thrust_increment_vs_height(z_over_R)

    # Plot
    plt.figure(figsize=(12, 7))
    plt.plot(z_over_R, single_ratios, 'k--', linewidth=2, label='Single Rotor PFI')
    plt.plot(z_over_R, quad_ratios, 'b-', linewidth=2,
            label='Quadrotor PFI (4 rotors)')
    plt.plot(z_over_R, enhanced_ratios, 'r-', linewidth=2.5,
            label='Enhanced Model (with fountain effect)')

    plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3, linewidth=1)
    plt.xlabel('z/R (normalized height)', fontsize=13)
    plt.ylabel('$T_{IGE}/T_{OGE}$ (thrust ratio)', fontsize=13)
    plt.title('Ground Effect Models Comparison', fontsize=15, fontweight='bold')
    plt.grid(True, alpha=0.3)
    plt.legend(fontsize=12, loc='upper right')

    # Add annotation
    plt.text(0.6, 1.35,
            f'R = {rotor_radius*100:.1f} cm\nd = {rotor_separation*100:.1f} cm',
            bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5),
            fontsize=10)

    plt.tight_layout()
    return plt.gcf()


# ============================================================================
# He & Leang Quasi-Steady IGE Model
# ============================================================================

class SingleRotorQuasiSteady:
    """
    Quasi-steady in-ground-effect model for single rotors.
    Based on blade element theory with method of images.

    Reference: He & Leang, AIAA Journal
    "Quasi-Steady In-Ground-Effect Model for Single and Multirotor Aerial Vehicles"

    Model: K_G = C_a * exp(-C_b * z/R) + 1
    where C_a and C_b depend on blade geometry (pitch angle, solidity, radius)
    """

    def __init__(self, rotor_radius: float, num_blades: int = 2,
                 chord_length: float = 0.015, collective_pitch_deg: float = 10.0,
                 lift_coefficient: float = 5.73):
        """
        Initialize the single rotor quasi-steady model.

        Args:
            rotor_radius: Radius of the rotor [m]
            num_blades: Number of blades
            chord_length: Chord length of blade [m]
            collective_pitch_deg: Collective pitch angle [degrees]
            lift_coefficient: Lift coefficient C_L (typically 5.7-6.0 for flat plate)
        """
        self.R = rotor_radius
        self.N_b = num_blades
        self.c = chord_length
        self.theta_0_deg = collective_pitch_deg
        self.theta_0 = np.deg2rad(collective_pitch_deg)  # Convert to radians
        self.C_L = lift_coefficient

        # Calculate rotor solidity: σ = N_b * c / (π * R)
        self.sigma = (num_blades * chord_length) / (np.pi * rotor_radius)

        # Calculate IGE coefficients
        self.C_a = self._calculate_Ca()
        self.C_b = self._calculate_Cb()
        self.K_G_max = self._calculate_max_IGE()

    def _calculate_Ca(self) -> float:
        """
        Calculate coefficient C_a from blade geometry.

        From Eq. (10) in paper:
        C_a = sqrt(192*C_L*σ*θ_0 + 9*C_L*σ² - 3*C_L*σ) /
              (32*θ_0 + 3*C_L*σ - sqrt(192*C_L*σ*θ_0 + 9*C_L*σ²))

        Simplified approximation from curve fitting: C_a ≈ 0.93 * σ
        """
        # Full analytical formula
        numerator = np.sqrt(192 * self.C_L * self.sigma * self.theta_0 +
                           9 * self.C_L * self.sigma**2 -
                           3 * self.C_L * self.sigma)
        denominator = (32 * self.theta_0 +
                      3 * self.C_L * self.sigma -
                      np.sqrt(192 * self.C_L * self.sigma * self.theta_0 +
                             9 * self.C_L * self.sigma**2))

        C_a = numerator / denominator

        # Alternative simplified approximation (uncomment to use)
        # C_a = 0.93 * self.sigma

        return C_a

    def _calculate_Cb(self) -> float:
        """
        Calculate coefficient C_b from blade geometry.

        C_b is related to the induced velocity decay with height.
        From experimental data, C_b can be approximated as a function of solidity.

        Typical range: C_b ∈ [1.2, 2.7]
        Linear approximation: C_b ≈ 1.6 (for σ ≈ 0.1)
        """
        # Simplified linear model based on experimental data
        # More accurate would require curve fitting to specific propeller data
        C_b = 1.25 + 10.0 * self.sigma  # Empirical fit
        return C_b

    def _calculate_max_IGE(self) -> float:
        """
        Calculate maximum IGE thrust ratio K̂_G.

        From Eq. (9): K̂_G = 32*θ_0 / (32*θ_0 + 3*ζ - sqrt(192*ζ*θ_0 + 9*ζ²))
        where ζ is related to solidity
        """
        zeta = self.C_L * self.sigma
        numerator = 32 * self.theta_0
        denominator = (32 * self.theta_0 + 3 * zeta -
                      np.sqrt(192 * zeta * self.theta_0 + 9 * zeta**2))
        K_G_max = numerator / denominator
        return K_G_max

    def thrust_ratio(self, z: float) -> float:
        """
        Calculate the thrust ratio T_IGE/T_OGE at given height.

        Model: K_G = C_a * exp(-C_b * z/R) + 1

        Args:
            z: Vertical distance from rotor to ground [m]

        Returns:
            Thrust ratio (T_IGE/T_OGE)
        """
        if z <= 0:
            # At ground (z=0), return finite maximum
            return self.K_G_max

        z_normalized = z / self.R
        K_G = self.C_a * np.exp(-self.C_b * z_normalized) + 1.0

        # Cap at maximum IGE
        return min(K_G, self.K_G_max)

    def thrust_increment_vs_height(self, z_over_R: np.ndarray) -> np.ndarray:
        """Calculate thrust ratio for array of normalized heights."""
        z_values = z_over_R * self.R
        return np.array([self.thrust_ratio(z) for z in z_values])

    def plot_ground_effect(self, z_R_range: Tuple[float, float] = (0.5, 5.0)):
        """Plot the ground effect curve."""
        z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)
        thrust_ratios = self.thrust_increment_vs_height(z_over_R)

        plt.figure(figsize=(10, 6))
        plt.plot(z_over_R, thrust_ratios, 'g-', linewidth=2,
                label=f'Quasi-Steady (θ₀={self.theta_0_deg}°, σ={self.sigma:.3f})')
        plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
        plt.axhline(y=self.K_G_max, color='r', linestyle=':', alpha=0.5,
                   label=f'Max IGE = {self.K_G_max:.3f}')
        plt.xlabel('z/R (normalized height)', fontsize=12)
        plt.ylabel('$K_G = T_{IGE}/T_{OGE}$', fontsize=12)
        plt.title('Single Rotor Quasi-Steady Ground Effect', fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=10)
        plt.tight_layout()
        return plt.gcf()

    def get_coefficients(self) -> dict:
        """Return all model coefficients."""
        return {
            'R': self.R,
            'N_b': self.N_b,
            'c': self.c,
            'theta_0_deg': self.theta_0_deg,
            'sigma': self.sigma,
            'C_L': self.C_L,
            'C_a': self.C_a,
            'C_b': self.C_b,
            'K_G_max': self.K_G_max
        }


class MultirotorQuasiSteady:
    """
    Quasi-steady IGE model for multirotor configurations.
    Includes fountain vortex effects from rotor interactions.

    Reference: He & Leang, AIAA Journal, Section IV

    Model: K_G = C_a * exp(-C_b * z/R) + 1 - δ
    where δ captures the thrust-loss phenomenon from fountain vortex
    """

    # Rotor configuration types
    DUAL_ROTOR = 'dual'
    TRIROTOR = 'trirotor'
    QUADROTOR = 'quadrotor'

    # Rotor direction: D=1 if same direction, D=0 if opposite
    SAME_DIRECTION = 1
    OPPOSITE_DIRECTION = 0

    def __init__(self, rotor_radius: float, num_blades: int = 2,
                 chord_length: float = 0.015, collective_pitch_deg: float = 10.0,
                 lift_coefficient: float = 5.73,
                 configuration: str = QUADROTOR,
                 rotor_separation: float = 0.25,
                 rotor_direction: int = OPPOSITE_DIRECTION,
                 fountain_vortex: bool = True):
        """
        Initialize multirotor quasi-steady model.

        Args:
            rotor_radius: Radius of each rotor [m]
            num_blades: Number of blades per rotor
            chord_length: Chord length [m]
            collective_pitch_deg: Collective pitch angle [degrees]
            lift_coefficient: Lift coefficient C_L
            configuration: 'dual', 'trirotor', or 'quadrotor'
            rotor_separation: Distance between adjacent rotor axes [m]
            rotor_direction: 1 if all rotate same direction, 0 if alternating
            fountain_vortex: Whether to include fountain vortex thrust loss
        """
        # Initialize single rotor model
        self.single_rotor = SingleRotorQuasiSteady(
            rotor_radius, num_blades, chord_length,
            collective_pitch_deg, lift_coefficient
        )

        self.R = rotor_radius
        self.configuration = configuration
        self.rotor_separation = rotor_separation
        self.rotor_direction = rotor_direction
        self.fountain_vortex = fountain_vortex

        # Normalized minimum tip-to-tip distance
        self.d_normalized = self._calculate_normalized_distance()

        # Fountain vortex coefficients (from experimental data)
        self.C_F, self.C_z, self.C_c = self._get_fountain_coefficients()

        # Configuration-specific coefficient adjustments
        self.config_C_a = self._adjust_Ca_for_configuration()
        self.config_C_b = self._adjust_Cb_for_configuration()

    def _calculate_normalized_distance(self) -> float:
        """
        Calculate normalized minimum tip-to-tip distance d/R.

        For quadrotor: minimum distance is between adjacent rotors
        d/R = (rotor_separation - 2*R) / R = separation/R - 2
        """
        d = self.rotor_separation - 2 * self.R  # Tip-to-tip distance
        return max(d / self.R, 0.01)  # Avoid division by zero

    def _get_fountain_coefficients(self) -> Tuple[float, float, float]:
        """
        Get fountain vortex coefficients based on rotor size.

        From experimental data (page 12):
        - 5 in. propeller: C_F ≈ 0.08, C_z ≈ 0.62, C_c ≈ 0.04
        - 8 in. propeller: C_F ≈ 0.04, C_z ≈ 0.024, C_c (not significant)

        Linear interpolation based on rotor diameter
        """
        diameter_inches = (2 * self.R) * 39.3701  # Convert m to inches

        if diameter_inches <= 5.0:
            C_F = 0.08
            C_z = 0.62
            C_c = 0.04
        elif diameter_inches >= 8.0:
            C_F = 0.04
            C_z = 0.024
            C_c = 0.01
        else:
            # Linear interpolation
            alpha = (diameter_inches - 5.0) / 3.0
            C_F = 0.08 - alpha * 0.04
            C_z = 0.62 - alpha * 0.596
            C_c = 0.04 - alpha * 0.03

        return C_F, C_z, C_c

    def _adjust_Ca_for_configuration(self) -> float:
        """
        Adjust C_a coefficient for multirotor configuration.

        From experimental results:
        - Dual-rotor: C_a same as single rotor
        - Trirotor: ³C_a varies with spacing (can be lower)
        - Quadrotor: ⁴C_a same as single rotor (but larger variation at low heights)
        """
        base_C_a = self.single_rotor.C_a

        if self.configuration == self.TRIROTOR:
            # Trirotor starts lower, increases with spacing
            # For conservative estimate, use 0.7 * base
            return 0.7 * base_C_a if self.d_normalized < 0.5 else base_C_a

        # Dual and quad use same C_a as single rotor
        return base_C_a

    def _adjust_Cb_for_configuration(self) -> float:
        """
        Adjust C_b coefficient for multirotor configuration.

        C_b varies with rotor direction and spacing in dual-rotor.
        For trirotor and quadrotor, remains similar to single rotor.
        """
        base_C_b = self.single_rotor.C_b

        if self.configuration == self.DUAL_ROTOR:
            # Dual rotor C_b changes with direction
            if self.rotor_direction == self.OPPOSITE_DIRECTION:
                # Opposite rotation tends to increase C_b slightly
                return base_C_b * 1.1
            else:
                # Same rotation
                return base_C_b

        # Trirotor and quadrotor use base C_b
        return base_C_b

    def _calculate_fountain_vortex_loss(self, z: float) -> float:
        """
        Calculate thrust loss from fountain vortex effect.

        From Eq. (18):
        δ = C_F * exp[-(C_z / (2(1-C_z))) * ((z̄ - √3)² + (d̄ - √3)²)
                      - 2*C_c*(z̄ - √3)*(d̄ - √3)]

        where z̄ = z/R (normalized height), d̄ = d/R (normalized spacing)
        """
        if not self.fountain_vortex:
            return 0.0

        z_bar = z / self.R
        d_bar = self.d_normalized
        sqrt3 = np.sqrt(3)

        # Bivariate Gaussian-like model
        term1 = (z_bar - sqrt3)**2 + (d_bar - sqrt3)**2
        term2 = 2 * self.C_c * (z_bar - sqrt3) * (d_bar - sqrt3)

        exponent = -(self.C_z / (2 * (1 - self.C_z))) * term1 - term2

        delta = self.C_F * np.exp(exponent)

        return delta

    def thrust_ratio(self, z: float) -> float:
        """
        Calculate thrust ratio for multirotor configuration.

        Model: K_G = C_a * exp(-C_b * z/R) + 1 - δ

        Args:
            z: Vertical distance from rotors to ground [m]

        Returns:
            Thrust ratio (T_IGE/T_OGE)
        """
        if z <= 0:
            return self.single_rotor.K_G_max

        z_normalized = z / self.R

        # Base quasi-steady model
        K_G = self.config_C_a * np.exp(-self.config_C_b * z_normalized) + 1.0

        # Subtract fountain vortex thrust loss
        delta = self._calculate_fountain_vortex_loss(z)
        K_G -= delta

        # Ensure physically reasonable (K_G >= 1.0)
        return max(K_G, 1.0)

    def thrust_increment_vs_height(self, z_over_R: np.ndarray) -> np.ndarray:
        """Calculate thrust ratio for array of normalized heights."""
        z_values = z_over_R * self.R
        return np.array([self.thrust_ratio(z) for z in z_values])

    def plot_ground_effect(self, z_R_range: Tuple[float, float] = (0.5, 5.0),
                          compare_single: bool = True):
        """
        Plot ground effect curve for multirotor configuration.

        Args:
            z_R_range: Range of z/R values
            compare_single: Whether to show single rotor comparison
        """
        z_over_R = np.linspace(z_R_range[0], z_R_range[1], 100)
        thrust_ratios = self.thrust_increment_vs_height(z_over_R)

        plt.figure(figsize=(10, 6))

        label = f'{self.configuration.capitalize()} Quasi-Steady'
        if self.fountain_vortex:
            label += ' (with fountain vortex)'

        plt.plot(z_over_R, thrust_ratios, 'b-', linewidth=2, label=label)

        if compare_single:
            single_ratios = self.single_rotor.thrust_increment_vs_height(z_over_R)
            plt.plot(z_over_R, single_ratios, 'g--', linewidth=1.5,
                    label='Single Rotor', alpha=0.7)

        plt.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
        plt.xlabel('z/R (normalized height)', fontsize=12)
        plt.ylabel('$K_G = T_{IGE}/T_{OGE}$', fontsize=12)
        plt.title(f'{self.configuration.capitalize()} Ground Effect Model', fontsize=14)
        plt.grid(True, alpha=0.3)
        plt.legend(fontsize=10)

        # Add configuration info
        info_text = (f'Config: {self.configuration}\n'
                    f'd/R = {self.d_normalized:.2f}\n'
                    f'σ = {self.single_rotor.sigma:.3f}\n'
                    f'θ₀ = {self.single_rotor.theta_0_deg}°')
        plt.text(0.98, 0.02, info_text, transform=plt.gca().transAxes,
                verticalalignment='bottom', horizontalalignment='right',
                bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5),
                fontsize=9)

        plt.tight_layout()
        return plt.gcf()

    def get_coefficients(self) -> dict:
        """Return all model coefficients."""
        coeffs = self.single_rotor.get_coefficients()
        coeffs.update({
            'configuration': self.configuration,
            'rotor_separation': self.rotor_separation,
            'd_normalized': self.d_normalized,
            'rotor_direction': self.rotor_direction,
            'fountain_vortex': self.fountain_vortex,
            'C_F': self.C_F,
            'C_z': self.C_z,
            'C_c': self.C_c,
            'config_C_a': self.config_C_a,
            'config_C_b': self.config_C_b
        })
        return coeffs


def compare_all_quasi_steady_models(rotor_radius: float = 0.12,
                                    rotor_separation: float = 0.25,
                                    num_blades: int = 2,
                                    chord_length: float = 0.015,
                                    collective_pitch_deg: float = 12.0):
    """
    Compare single rotor and multirotor quasi-steady models.

    Args:
        rotor_radius: Radius of rotor [m]
        rotor_separation: Separation between rotors [m]
        num_blades: Number of blades
        chord_length: Chord length [m]
        collective_pitch_deg: Collective pitch angle [degrees]
    """
    # Create models
    single = SingleRotorQuasiSteady(rotor_radius, num_blades, chord_length,
                                   collective_pitch_deg)

    dual = MultirotorQuasiSteady(rotor_radius, num_blades, chord_length,
                                collective_pitch_deg,
                                configuration=MultirotorQuasiSteady.DUAL_ROTOR,
                                rotor_separation=rotor_separation)

    trirotor = MultirotorQuasiSteady(rotor_radius, num_blades, chord_length,
                                    collective_pitch_deg,
                                    configuration=MultirotorQuasiSteady.TRIROTOR,
                                    rotor_separation=rotor_separation)

    quadrotor = MultirotorQuasiSteady(rotor_radius, num_blades, chord_length,
                                     collective_pitch_deg,
                                     configuration=MultirotorQuasiSteady.QUADROTOR,
                                     rotor_separation=rotor_separation)

    # Plot comparison
    z_over_R = np.linspace(0.5, 5.0, 100)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6))

    # Left plot: All configurations
    ax1.plot(z_over_R, single.thrust_increment_vs_height(z_over_R),
            'k-', linewidth=2, label='Single Rotor')
    ax1.plot(z_over_R, dual.thrust_increment_vs_height(z_over_R),
            'b-', linewidth=2, label='Dual Rotor')
    ax1.plot(z_over_R, trirotor.thrust_increment_vs_height(z_over_R),
            'g-', linewidth=2, label='Trirotor')
    ax1.plot(z_over_R, quadrotor.thrust_increment_vs_height(z_over_R),
            'r-', linewidth=2, label='Quadrotor')

    ax1.axhline(y=1.0, color='k', linestyle='--', alpha=0.3)
    ax1.set_xlabel('z/R (normalized height)', fontsize=12)
    ax1.set_ylabel('$K_G = T_{IGE}/T_{OGE}$', fontsize=12)
    ax1.set_title('Quasi-Steady IGE Models Comparison', fontsize=14)
    ax1.grid(True, alpha=0.3)
    ax1.legend(fontsize=11)

    # Right plot: Percent increase
    single_ratios = single.thrust_increment_vs_height(z_over_R)
    ax2.plot(z_over_R, (dual.thrust_increment_vs_height(z_over_R) - 1) * 100,
            'b-', linewidth=2, label='Dual Rotor')
    ax2.plot(z_over_R, (trirotor.thrust_increment_vs_height(z_over_R) - 1) * 100,
            'g-', linewidth=2, label='Trirotor')
    ax2.plot(z_over_R, (quadrotor.thrust_increment_vs_height(z_over_R) - 1) * 100,
            'r-', linewidth=2, label='Quadrotor')
    ax2.plot(z_over_R, (single_ratios - 1) * 100,
            'k--', linewidth=1.5, label='Single Rotor', alpha=0.7)

    ax2.axhline(y=0, color='k', linestyle='--', alpha=0.3)
    ax2.set_xlabel('z/R (normalized height)', fontsize=12)
    ax2.set_ylabel('Thrust Increase (%)', fontsize=12)
    ax2.set_title('Ground Effect Thrust Increase', fontsize=14)
    ax2.grid(True, alpha=0.3)
    ax2.legend(fontsize=11)

    plt.tight_layout()
    return fig


if __name__ == "__main__":
    # Example usage
    print("Ground Effect Models Demo")
    print("=" * 80)

    # PQUAD quadrotor parameters (from paper)
    R = 0.12  # 12 cm rotor radius
    d = 0.25  # 25 cm rotor separation
    N_b = 2  # Number of blades
    c = 0.015  # Chord length (15 mm)
    theta_0 = 12.0  # Collective pitch (degrees)

    print(f"\nQuadrotor Parameters:")
    print(f"  Rotor radius (R): {R*100} cm")
    print(f"  Rotor separation (d): {d*100} cm")
    print(f"  Number of blades: {N_b}")
    print(f"  Chord length: {c*1000} mm")
    print(f"  Collective pitch: {theta_0}°")

    # Test at various heights
    test_heights = [0.5, 1.0, 2.0, 3.0]

    print("\n" + "=" * 80)
    print("PFI MODELS (Sanchez-Cuevas et al.)")
    print("=" * 80)
    print(f"\n{'z/R':<8} {'Single PFI':<15} {'Quad PFI':<15} {'Enhanced':<15}")
    print("-" * 80)

    single_pfi = SingleRotorPFI(R)
    quad_pfi = QuadrotorPFI(R, d)
    quad_enhanced = QuadrotorEnhanced(R, d, body_lift_coeff=2.0)

    for z_R in test_heights:
        z = z_R * R
        ratio_single = single_pfi.thrust_ratio(z)
        ratio_quad = quad_pfi.thrust_ratio(z)
        ratio_enhanced = quad_enhanced.thrust_ratio(z)

        print(f"{z_R:<8.1f} {ratio_single:<15.4f} {ratio_quad:<15.4f} {ratio_enhanced:<15.4f}")

    print("\n" + "=" * 80)
    print("QUASI-STEADY MODELS (He & Leang)")
    print("=" * 80)

    # Create quasi-steady models
    single_qs = SingleRotorQuasiSteady(R, N_b, c, theta_0)
    dual_qs = MultirotorQuasiSteady(R, N_b, c, theta_0,
                                   configuration=MultirotorQuasiSteady.DUAL_ROTOR,
                                   rotor_separation=d)
    tri_qs = MultirotorQuasiSteady(R, N_b, c, theta_0,
                                  configuration=MultirotorQuasiSteady.TRIROTOR,
                                  rotor_separation=d)
    quad_qs = MultirotorQuasiSteady(R, N_b, c, theta_0,
                                   configuration=MultirotorQuasiSteady.QUADROTOR,
                                   rotor_separation=d)

    print(f"\nModel Coefficients:")
    coeffs = single_qs.get_coefficients()
    print(f"  Solidity (σ): {coeffs['sigma']:.4f}")
    print(f"  C_a: {coeffs['C_a']:.4f}")
    print(f"  C_b: {coeffs['C_b']:.4f}")
    print(f"  Max IGE (K̂_G): {coeffs['K_G_max']:.4f}")

    print(f"\n{'z/R':<8} {'Single QS':<15} {'Dual':<15} {'Trirotor':<15} {'Quadrotor':<15}")
    print("-" * 80)

    for z_R in test_heights:
        z = z_R * R
        ratio_single_qs = single_qs.thrust_ratio(z)
        ratio_dual = dual_qs.thrust_ratio(z)
        ratio_tri = tri_qs.thrust_ratio(z)
        ratio_quad_qs = quad_qs.thrust_ratio(z)

        print(f"{z_R:<8.1f} {ratio_single_qs:<15.4f} {ratio_dual:<15.4f} "
              f"{ratio_tri:<15.4f} {ratio_quad_qs:<15.4f}")

    # Generate comparison plots
    print("\n" + "=" * 80)
    print("GENERATING PLOTS...")
    print("=" * 80)

    print("\n1. PFI Models Comparison...")
    compare_all_models(R, d)
    plt.savefig('ground_effect_comparison.png', dpi=150)
    print("   ✓ Saved as 'ground_effect_comparison.png'")

    print("\n2. Quasi-Steady Models Comparison...")
    compare_all_quasi_steady_models(R, d, N_b, c, theta_0)
    plt.savefig('quasi_steady_comparison.png', dpi=150)
    print("   ✓ Saved as 'quasi_steady_comparison.png'")

    print("\n3. Single Rotor Quasi-Steady Model...")
    single_qs.plot_ground_effect()
    plt.savefig('single_rotor_quasi_steady.png', dpi=150)
    print("   ✓ Saved as 'single_rotor_quasi_steady.png'")

    print("\n4. Quadrotor Quasi-Steady Model...")
    quad_qs.plot_ground_effect(compare_single=True)
    plt.savefig('quadrotor_quasi_steady.png', dpi=150)
    print("   ✓ Saved as 'quadrotor_quasi_steady.png'")

    # Comprehensive comparison
    print("\n5. All Models Comparison (PFI + Quasi-Steady)...")
    fig, ax = plt.subplots(figsize=(12, 8))
    z_over_R = np.linspace(0.5, 5.0, 100)

    # PFI models
    ax.plot(z_over_R, single_pfi.thrust_increment_vs_height(z_over_R),
           'b--', linewidth=2, label='Single PFI', alpha=0.7)
    ax.plot(z_over_R, quad_enhanced.thrust_increment_vs_height(z_over_R),
           'r--', linewidth=2, label='Quadrotor Enhanced (PFI)', alpha=0.7)

    # Quasi-steady models
    ax.plot(z_over_R, single_qs.thrust_increment_vs_height(z_over_R),
           'g-', linewidth=2, label='Single Quasi-Steady')
    ax.plot(z_over_R, quad_qs.thrust_increment_vs_height(z_over_R),
           'm-', linewidth=2, label='Quadrotor Quasi-Steady')

    ax.axhline(y=1.0, color='k', linestyle=':', alpha=0.3)
    ax.set_xlabel('z/R (normalized height)', fontsize=12)
    ax.set_ylabel('$K_G = T_{IGE}/T_{OGE}$', fontsize=12)
    ax.set_title('Comprehensive Ground Effect Models Comparison', fontsize=14)
    ax.grid(True, alpha=0.3)
    ax.legend(fontsize=10, loc='upper right')

    # Add info box
    info_text = (f'R = {R*100:.1f} cm\n'
                f'd = {d*100:.1f} cm\n'
                f'σ = {coeffs["sigma"]:.3f}\n'
                f'θ₀ = {theta_0}°\n'
                f'N_b = {N_b}')
    ax.text(0.02, 0.98, info_text, transform=ax.transAxes,
           verticalalignment='top', horizontalalignment='left',
           bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5),
           fontsize=10)

    plt.tight_layout()
    plt.savefig('all_models_comparison.png', dpi=150)
    print("   ✓ Saved as 'all_models_comparison.png'")

    print("\n" + "=" * 80)
    print("✅ DEMO COMPLETE!")
    print("=" * 80)
    print("\nGenerated files:")
    print("  • ground_effect_comparison.png - PFI models")
    print("  • quasi_steady_comparison.png - Quasi-steady models")
    print("  • single_rotor_quasi_steady.png - Single rotor QS details")
    print("  • quadrotor_quasi_steady.png - Quadrotor QS details")
    print("  • all_models_comparison.png - Complete comparison")
    print()
