# Ground Effect Models for Multirotors

Python implementation of aerodynamic ground effect models for multirotors based on the research paper:

**"Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control"**
by Pedro Sanchez-Cuevas, Guillermo Heredia, and Anibal Ollero (2017)

## Overview

This project implements mathematical models that describe how multirotor thrust increases when flying close to the ground. The models include:

1. **Single Rotor PFI Model** - Classical helicopter ground effect
2. **Multirotor PFI Model** - Extended for multiple coplanar rotors
3. **Enhanced Model** - Includes "fountain effect" body lift (most accurate)
4. **Dynamic Control Model** - Full quadrotor simulation with ground effect

## Key Findings from the Paper

- Ground effect in multirotors is **significantly larger** than single rotors
- Effect is significant up to **~5 rotor radii** (vs 2R for helicopters)
- "Fountain effect" from rotor interaction creates additional central body lift
- **Partial ground effect** (only some rotors near surfaces) creates control challenges

## Installation

```bash
# Create virtual environment
uv venv
source .venv/bin/activate  # On Windows: .venv\Scripts\activate

# Install dependencies
uv pip install -r requirements.txt
```

## Quick Start

### Example 1: Calculate Ground Effect at Different Heights

```python
from ground_effect_models import QuadrotorEnhanced

# Create model for PQUAD quadrotor (from paper)
model = QuadrotorEnhanced(
    rotor_radius=0.12,      # 12 cm
    rotor_separation=0.25,  # 25 cm
    body_lift_coeff=2.0     # Empirical coefficient
)

# Calculate thrust ratio at 30 cm height
z = 0.30  # meters
thrust_ratio = model.thrust_ratio(z)
print(f"Thrust ratio: {thrust_ratio:.4f}")
print(f"Thrust increase: {(thrust_ratio-1)*100:.2f}%")

# Plot ground effect curve
model.plot_ground_effect()
```

### Example 2: Compare All Models

```python
from ground_effect_models import compare_all_models

# Generate comparison plot
compare_all_models(rotor_radius=0.12, rotor_separation=0.25)
```

### Example 3: Simulate Quadrotor Dynamics

```python
import numpy as np
from quadrotor_dynamics import (
    QuadrotorDynamics,
    PIDController,
    simulate_hover_with_ground_effect
)

# Define quadrotor parameters
quad = QuadrotorDynamics(
    mass=1.4,
    inertia=np.diag([0.01, 0.01, 0.02]),
    rotor_radius=0.12,
    rotor_separation=0.25,
    arm_length=0.18,
    thrust_coeff=1e-5,
    drag_coeff=1e-7,
    body_lift_coeff=2.0
)

# Create PID controller
controller = PIDController(
    quad,
    Kp_att=np.array([8.0, 8.0, 3.0]),
    Kd_att=np.array([4.0, 4.0, 1.5]),
    Kp_z=15.0,
    Kd_z=8.0,
    Ki_z=2.0
)

# Simulate hover at 30 cm (strong ground effect)
results = simulate_hover_with_ground_effect(
    quad=quad,
    controller=controller,
    z_ref=0.30,
    duration=5.0
)

# Plot results
from quadrotor_dynamics import plot_simulation_results
plot_simulation_results(results, z_ref=0.30)
```

### Example 4: Run Full Demo

```bash
uv run demo.py
```

This generates comprehensive demonstrations and plots showing:
- Model comparisons
- Altitude effects
- Quadrotor simulations at different heights
- Practical implications

## Project Structure

```
ground_effect/
├── ground_effect_models.py    # Core ground effect models
├── quadrotor_dynamics.py      # Quadrotor simulation with GE
├── demo.py                    # Comprehensive demonstrations
├── main.py                    # Simple "Hello" entry point
├── requirements.txt           # Python dependencies
├── pyproject.toml            # Project configuration
└── README.md                 # This file
```

## Models Explained

### 1. Single Rotor PFI Model

Classic Potential Flow with Images (Cheeseman & Bennett, 1955):

```
T_IGE / T_OGE = 1 / (1 - (R/4z)²)
```

Where:
- `T_IGE` = thrust in ground effect
- `T_OGE` = thrust out of ground effect
- `R` = rotor radius
- `z` = height above ground

### 2. Quadrotor PFI Model

Extends single rotor model to account for interference between 4 rotors. Adds terms for:
- Adjacent rotor pairs (4 pairs)
- Diagonal rotor pairs (2 pairs)

### 3. Enhanced Model (Most Accurate)

Adds empirical "fountain effect" term to account for airflow recirculation between rotors:

```
T_IGE / T_OGE = 1 / (1 - term1 - term2 - term3 - term4_body_lift)
```

The body lift coefficient `K_b ≈ 2.0` captures the central upwash phenomenon observed in experiments.

### 4. Partial Ground Effect

When only some rotors are near surfaces:
- Creates asymmetric thrust distribution
- Generates disturbing moments
- Critical challenge for aerial manipulation

## Results

Typical thrust increases for a quadrotor (R=12cm) at different heights:

| Height (cm) | z/R  | Thrust Ratio | % Increase |
|-------------|------|--------------|------------|
| 24          | 2.0  | 1.32         | 32%        |
| 36          | 3.0  | 1.17         | 17%        |
| 48          | 4.0  | 1.10         | 10%        |
| 60          | 5.0  | 1.06         | 6%         |

## Applications

1. **Takeoff/Landing Control** - Compensate for sudden thrust changes
2. **Aerial Manipulation** - Stable control near surfaces/objects
3. **Inspection Tasks** - Close proximity flight to structures
4. **Energy Efficiency** - Reduced power consumption near ground

## Control Strategies

Three control approaches are simulated:

1. **Standard PID** - Baseline (struggles with ground effect)
2. **Disturbance Observer** - Estimates external moments
3. **Feedforward Control** - Uses environment map to predict GE

## Testing

Run individual modules:

```bash
# Test ground effect models
uv run ground_effect_models.py

# Test quadrotor dynamics
uv run quadrotor_dynamics.py

# Run full demo
uv run demo.py
```

## References

**Main Paper:**
- Sanchez-Cuevas, P., Heredia, G., & Ollero, A. (2017). "Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control." International Journal of Aerospace Engineering, 2017.

**Classical Ground Effect:**
- Cheeseman, I. C., & Bennett, W. E. (1955). "The effect of the ground on a helicopter rotor in forward flight." ARC R&M 3021.

## License

This implementation is for educational and research purposes. Please cite the original paper when using these models.

## Contributing

This code is based on published research. Improvements and extensions are welcome:
- Better CFD validation
- Additional rotor configurations (hexacopters, octocopters)
- Advanced control algorithms
- Experimental validation

## Authors

Implementation by Claude Code based on the research by:
- Pedro Sanchez-Cuevas
- Guillermo Heredia
- Anibal Ollero

Robotics, Vision and Control Group, University of Seville
