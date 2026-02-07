# He & Leang Quasi-Steady IGE Model - Complete Documentation

## Overview

This document describes the implementation of the quasi-steady in-ground-effect (IGE) model from the AIAA Journal paper:

**"Quasi-Steady In-Ground-Effect Model for Single and Multirotor Aerial Vehicles"**
by Xiang He and Kam K. Leang

## Key Features

### 1. **Finite Maximum IGE** (No Singularity)
Unlike classical PFI models that predict infinite thrust at z=0, the quasi-steady model predicts a finite maximum thrust ratio K̂_G based on blade geometry.

### 2. **Blade Geometry Integration**
The model directly incorporates:
- Collective pitch angle (θ₀)
- Rotor solidity (σ = N_b × c / π × R)
- Number of blades (N_b)
- Chord length (c)
- Rotor radius (R)

### 3. **Multirotor Configurations**
Supports:
- Single rotor
- Dual-rotor (with rotation direction effects)
- Trirotor
- Quadrotor

### 4. **Fountain Vortex Effects**
Captures thrust-loss phenomenon in multirotor configurations using a bivariate Gaussian model.

## Mathematical Model

### Single Rotor Model

```
K_G(z) = C_a × exp(-C_b × z/R) + 1
```

where:
- **K_G**: Thrust ratio (T_IGE / T_OGE)
- **z**: Height above ground [m]
- **R**: Rotor radius [m]
- **C_a**: Coefficient dependent on blade geometry
- **C_b**: Coefficient related to induced velocity decay

#### Coefficient Calculations

**Maximum IGE Thrust Ratio:**
```
K̂_G = 32θ₀ / (32θ₀ + 3ζ - √(192ζθ₀ + 9ζ²))

where ζ = C_L × σ
```

**Coefficient C_a:**
```
C_a = √(192C_L σθ₀ + 9C_L σ² - 3C_L σ) /
      (32θ₀ + 3C_L σ - √(192C_L σθ₀ + 9C_L σ²))
```

**Simplified approximation:**
```
C_a ≈ 0.93 × σ
```

**Coefficient C_b:**
```
C_b ≈ 1.25 + 10.0 × σ  (empirical fit)
```

### Multirotor Model

```
K_G(z) = C_a × exp(-C_b × z/R) + 1 - δ(z, d)
```

where **δ** is the fountain vortex thrust loss:

```
δ = C_F × exp[-(C_z / (2(1-C_z))) × ((z̄ - √3)² + (d̄ - √3)²)
                - 2C_c(z̄ - √3)(d̄ - √3)]

where:
  z̄ = z/R (normalized height)
  d̄ = d/R (normalized tip-to-tip distance)
```

**Fountain Vortex Coefficients:**
- 5 in. propeller: C_F ≈ 0.08, C_z ≈ 0.62, C_c ≈ 0.04
- 8 in. propeller: C_F ≈ 0.04, C_z ≈ 0.024, C_c ≈ 0.01

## Implementation

### Single Rotor Usage

```python
from ground_effect_models import SingleRotorQuasiSteady

# Create model with blade parameters
model = SingleRotorQuasiSteady(
    rotor_radius=0.12,        # 12 cm radius
    num_blades=2,             # 2-blade propeller
    chord_length=0.015,       # 15 mm chord
    collective_pitch_deg=12.0,  # 12 degrees pitch
    lift_coefficient=5.73     # C_L (typical for flat plate)
)

# Get thrust ratio at specific height
z = 0.30  # 30 cm height
K_G = model.thrust_ratio(z)
print(f"Thrust ratio at {z*100} cm: {K_G:.4f}")

# Get model coefficients
coeffs = model.get_coefficients()
print(f"Solidity σ: {coeffs['sigma']:.4f}")
print(f"Coefficient C_a: {coeffs['C_a']:.4f}")
print(f"Coefficient C_b: {coeffs['C_b']:.4f}")
print(f"Max IGE K̂_G: {coeffs['K_G_max']:.4f}")

# Plot ground effect curve
model.plot_ground_effect()
```

### Multirotor Usage

```python
from ground_effect_models import MultirotorQuasiSteady

# Quadrotor with fountain vortex
quadrotor = MultirotorQuasiSteady(
    rotor_radius=0.12,
    num_blades=2,
    chord_length=0.015,
    collective_pitch_deg=12.0,
    configuration=MultirotorQuasiSteady.QUADROTOR,
    rotor_separation=0.25,    # 25 cm between rotors
    fountain_vortex=True      # Include thrust loss
)

# Calculate thrust ratio
K_G_quad = quadrotor.thrust_ratio(0.30)

# Plot with single rotor comparison
quadrotor.plot_ground_effect(compare_single=True)

# Get all coefficients including fountain vortex
coeffs = quadrotor.get_coefficients()
print(f"Fountain vortex C_F: {coeffs['C_F']:.4f}")
print(f"Fountain vortex C_z: {coeffs['C_z']:.4f}")
print(f"Normalized spacing d/R: {coeffs['d_normalized']:.2f}")
```

### Configuration Types

```python
# Dual-rotor (same direction)
dual_same = MultirotorQuasiSteady(
    ...,
    configuration=MultirotorQuasiSteady.DUAL_ROTOR,
    rotor_direction=MultirotorQuasiSteady.SAME_DIRECTION
)

# Dual-rotor (opposite direction)
dual_opp = MultirotorQuasiSteady(
    ...,
    configuration=MultirotorQuasiSteady.DUAL_ROTOR,
    rotor_direction=MultirotorQuasiSteady.OPPOSITE_DIRECTION
)

# Trirotor
trirotor = MultirotorQuasiSteady(
    ...,
    configuration=MultirotorQuasiSteady.TRIROTOR
)

# Quadrotor
quadrotor = MultirotorQuasiSteady(
    ...,
    configuration=MultirotorQuasiSteady.QUADROTOR
)
```

## Parameter Effects

### Effect of Collective Pitch Angle

- **Higher pitch** → Lower ground effect
- **Lower pitch** → Higher ground effect
- Reason: Higher pitch increases baseline thrust, reducing relative IGE contribution

### Effect of Rotor Solidity

- **Higher solidity** → Higher ground effect
- **Lower solidity** → Lower ground effect
- Reason: More blade area amplifies induced velocity changes near ground

### Effect of Rotor Spacing (Multirotor)

- **Closer rotors** → More fountain vortex effect → More thrust loss
- **Further rotors** → Less interaction → Approaches single rotor behavior

### Effect of Rotor Direction (Dual-Rotor)

- **Opposite rotation (D=0)** → Slightly higher C_b
- **Same rotation (D=1)** → Standard C_b
- Effect is moderate compared to other parameters

## Comparison with PFI Models

| Aspect | PFI Models | Quasi-Steady Models |
|--------|------------|-------------------|
| **Input Requirements** | R, d | R, d, N_b, c, θ₀ |
| **Blade Geometry** | Not considered | Fully integrated |
| **Behavior at z=0** | Infinite (singularity) | Finite K̂_G |
| **Accuracy** | Good for similar props | Better for varied designs |
| **Computational Cost** | Very low | Low |
| **Physical Basis** | Potential flow theory | Blade element theory |
| **Fountain Vortex** | Empirical body lift | Physics-based model |

### When Predictions Differ

The models typically agree well at **z/R > 2.0**, but differ significantly at lower heights:

- **z/R < 1.0**: Quasi-steady predicts lower thrust due to finite K̂_G
- **z/R = 0.5**: Differences can be 10-20% depending on blade geometry
- **z = 0**: PFI → ∞, Quasi-steady → K̂_G (finite)

## Experimental Validation

The model has been validated with various propellers:

### Example: P5030 Propeller
- **Radius**: 64 mm
- **Blades**: 3
- **Chord**: 14.9 mm
- **Pitch**: 19.6°
- **Solidity**: 0.51
- **Fitted C_a**: 0.53
- **Fitted C_b**: 1.80

### Example: C8045 Carbon Fiber
- **Radius**: 102 mm
- **Blades**: 2
- **Chord**: 10.9 mm
- **Pitch**: 29.1°
- **Solidity**: 0.35
- **Fitted C_a**: 0.38
- **Fitted C_b**: 2.02

RMS errors typically < 5% for thrust ratio prediction.

## Running Demonstrations

```bash
# Run comprehensive He & Leang demonstration
uv run he_leang_demo.py

# This generates:
# - he_leang_blade_geometry.png (pitch, solidity effects)
# - he_leang_multirotor_configs.png (configurations)
# - he_leang_pfi_comparison.png (vs PFI models)
# - he_leang_experimental_validation.png (validation data)
```

## Advanced Features

### Custom Lift Coefficient

```python
model = SingleRotorQuasiSteady(
    ...,
    lift_coefficient=6.0  # Higher for cambered airfoils
)
```

### Disable Fountain Vortex

```python
quadrotor = MultirotorQuasiSteady(
    ...,
    fountain_vortex=False  # Ignore thrust loss
)
```

### Get Detailed Coefficients

```python
coeffs = model.get_coefficients()
# Returns dict with:
# - R, N_b, c, theta_0_deg, sigma, C_L
# - C_a, C_b, K_G_max
# For multirotor, also:
# - configuration, d_normalized
# - C_F, C_z, C_c (fountain vortex)
# - config_C_a, config_C_b
```

## Key Scientific Insights

1. **Maximum IGE is finite and predictable** from blade geometry
2. **Solidity has strong influence** on ground effect magnitude
3. **Pitch angle trades off** thrust vs ground effect sensitivity
4. **Fountain vortex creates thrust loss** in multirotor configurations
5. **Configuration matters less** than blade geometry for single parameters

## Limitations

1. **Quasi-steady assumption**: Assumes constant angular velocity
2. **Flat ground**: Does not model uneven terrain
3. **Hover/low speed**: Not validated for high forward speeds
4. **Blade geometry simplification**: Assumes constant pitch and chord
5. **Propeller material**: Material stiffness effects not fully captured

## References

**Primary Paper:**
- He, X., & Leang, K. K. "Quasi-Steady In-Ground-Effect Model for Single and Multirotor Aerial Vehicles." AIAA Journal.

**Related Work:**
- Cheeseman, I. C., & Bennett, W. E. (1955). Classical ground effect theory
- Sanchez-Cuevas et al. (2017). Multirotor characterization

## Contributing

To extend the model:
1. Add new configurations in `MultirotorQuasiSteady`
2. Improve coefficient fitting with more experimental data
3. Integrate with flight controller for real-time compensation
4. Add forward flight corrections

## Support

For questions about the implementation:
- Check `he_leang_demo.py` for comprehensive examples
- Review `ground_effect_models.py` source code
- Refer to original AIAA Journal paper for theoretical details
