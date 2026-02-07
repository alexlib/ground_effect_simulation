# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

This is a Python project implementing **aerodynamic ground effect models for multirotors** based on the research paper "Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control" by Sanchez-Cuevas et al. (2017).

The project includes mathematical models, dynamic simulations, and control strategies for multirotors operating close to ground surfaces.

**Key Modules:**
- `ground_effect_models.py` - All ground effect models (PFI models + He & Leang quasi-steady models)
  - Single rotor PFI, Quadrotor PFI, Enhanced model (Sanchez-Cuevas)
  - Single rotor quasi-steady, Multirotor quasi-steady (He & Leang)
- `quadrotor_dynamics.py` - Full quadrotor dynamics simulation with ground effect integration
- `partial_ground_effect_sim.py` - Full dynamics simulation with partial ground effect (one rotor near obstacle)
- `simple_partial_ge_demo.py` - Simplified visualization of partial ground effect concept
- `he_leang_demo.py` - Comprehensive demonstration of quasi-steady models with blade geometry effects
- `demo.py` - Comprehensive demonstrations and example usage
- `main.py` - Simple entry point

**Project Management:** This is managed with `uv`, a fast Python package installer and project manager. Requires Python 3.14 or higher.

## Development Commands

### Environment Setup
```bash
# Sync dependencies and create/update virtual environment
uv sync

# Install the project in editable mode
uv pip install -e .
```

### Running Code
```bash
# Run the main script
uv run main.py

# Run Python in the project environment
uv run python

# Run arbitrary Python commands
uv run python -c "from main import main; main()"
```

### Dependency Management
```bash
# Add a new dependency
uv add <package-name>

# Add a development dependency
uv add --dev <package-name>

# Remove a dependency
uv remove <package-name>

# Update dependencies
uv sync --upgrade
```

### Testing
```bash
# Add pytest as a dev dependency first
uv add --dev pytest

# Run tests
uv run pytest

# Run tests with coverage
uv add --dev pytest-cov
uv run pytest --cov=. --cov-report=html
```

### Code Quality
```bash
# Add linting/formatting tools
uv add --dev ruff

# Format code
uv run ruff format .

# Lint code
uv run ruff check .

# Lint and auto-fix
uv run ruff check --fix .
```

## Project Structure

**Core Implementation:**
- `ground_effect_models.py` - All ground effect models (PFI + quasi-steady)
  - `SingleRotorPFI`, `QuadrotorPFI`, `QuadrotorEnhanced` (Sanchez-Cuevas)
  - `SingleRotorQuasiSteady`, `MultirotorQuasiSteady` (He & Leang)
- `quadrotor_dynamics.py` - Quadrotor dynamics simulation with PID controller

**Demonstrations:**
- `demo.py` - Comprehensive demonstration of all models
- `he_leang_demo.py` - Detailed He & Leang quasi-steady model demonstrations
- `partial_ground_effect_sim.py` - Partial ground effect simulation (rotor near obstacle)
- `simple_partial_ge_demo.py` - Simplified partial ground effect visualization
- `main.py` - Simple entry point

**Documentation:**
- `README.md` - Main project documentation
- `CLAUDE.md` - This file (Claude Code guidance)
- `HE_LEANG_MODEL.md` - Complete He & Leang model documentation
- `HE_LEANG_IMPLEMENTATION_SUMMARY.md` - Implementation summary and verification
- `IMPLEMENTATION_SUMMARY.md` - Overall project implementation notes

**Research Papers:**
- `Characterization_of_the_Aerodynamic_Ground_Effect_.pdf` - Sanchez-Cuevas et al. (2017)
- `1.J059223.pdf` - He & Leang AIAA Journal paper

**Configuration:**
- `requirements.txt` - Python dependencies (numpy, scipy, matplotlib)
- `pyproject.toml` - Project metadata and dependencies (managed by uv)
- `.python-version` - Python version specification (3.14)
- `.gitignore` - Git ignore rules

## Running Ground Effect Simulations

```bash
# Run comprehensive demo (generates all plots and examples)
uv run demo.py

# Run individual model demonstrations (both PFI and quasi-steady)
uv run ground_effect_models.py

# Run He & Leang quasi-steady model comprehensive demo
uv run he_leang_demo.py

# Run quadrotor dynamics simulation
uv run quadrotor_dynamics.py

# Run partial ground effect simulation (full dynamics)
uv run partial_ground_effect_sim.py

# Run simplified partial ground effect visualization
uv run simple_partial_ge_demo.py
```

## Ground Effect Models Architecture

### 1. Single Rotor PFI Model (Equation 2)
Classical helicopter ground effect using Potential Flow with Images:
- `T_IGE/T_OGE = 1 / (1 - (R/4z)²)`
- Valid for isolated single rotors
- Validated experimentally for multirotor-scale rotors

### 2. Quadrotor PFI Model (Equation 3)
Extended model accounting for 4 coplanar rotors:
- Adds interference terms for adjacent and diagonal rotor pairs
- Uses potential flow sources for each rotor + image sources
- Shows larger ground effect than single rotor

### 3. Enhanced Model with Fountain Effect (Equation 4)
Most accurate model including empirical body lift term:
- Captures "fountain effect" from rotor flow recirculation
- Body lift coefficient K_b ≈ 2.0 (empirical)
- Matches experimental data from PQUAD and AMUSE quadrotors
- Ground effect significant up to 5R (vs 2R for single rotors)

### 4. Partial Ground Effect
Novel phenomenon unique to multirotors:
- Only some rotors (not all) under ground effect
- Creates asymmetric thrust → disturbing moments
- Critical for aerial manipulation tasks
- Requires advanced control strategies

### 5. Dynamic Control Model
Full quadrotor dynamics (Euler-Lagrange formulation):
- 12-state model: position, velocity, attitude, angular rates
- Integrates ground effect factor f_GE(z) into rotor thrust
- Implements cascaded PID controller
- Supports simulation of hover and low-speed flight

### 6. Quasi-Steady IGE Model (He & Leang) ✅ IMPLEMENTED
Advanced blade-element-theory-based model from AIAA Journal paper:
- **Single rotor:** `K_G = C_a * e^(-C_b*z/R) + 1` where C_a and C_b depend on blade geometry
- **Multirotor:** `K_G = C_a * e^(-C_b*z/R) + 1 - δ` where δ is fountain vortex thrust loss
- Incorporates blade collective pitch θ₀, solidity σ, radius R, and chord length c
- Predicts **finite** maximum IGE thrust ratio (no singularity at z=0)
- Uses method of images with adapted bivariate Gaussian for thrust-loss modeling
- Key advantages:
  - Relates IGE strength directly to blade geometry parameters
  - Predicts that K_G increases with rotor solidity
  - Predicts that K_G decreases with collective pitch angle
  - More accurate for blade geometry variations than empirical PFI models
  - Captures fountain vortex effects in multirotor configurations
- Validated experimentally for both single and multirotor configurations
- **Implementation classes:**
  - `SingleRotorQuasiSteady` - Single rotor model with blade geometry
  - `MultirotorQuasiSteady` - Dual, trirotor, and quadrotor configurations with fountain vortex

## Key Scientific Findings

1. **Multirotor ground effect ≠ Single rotor ground effect**
   - At z/R=2.0: Single rotor shows ~15% increase, quadrotor shows ~32%
   - Fountain effect creates additional central body lift

2. **Height ranges:**
   - Strong effect: 0.5R - 3R
   - Moderate effect: 3R - 5R
   - Negligible: >5R

3. **Control implications:**
   - Standard PID controllers struggle with partial ground effect
   - Disturbance observers can help
   - Feedforward control with environment maps works best (but needs accurate positioning)

## Typical Usage Patterns

```python
# Pattern 1: Calculate ground effect with PFI Enhanced model
from ground_effect_models import QuadrotorEnhanced
model = QuadrotorEnhanced(rotor_radius=0.12, rotor_separation=0.25)
thrust_ratio = model.thrust_ratio(z=0.30)  # 30 cm height

# Pattern 2: Calculate ground effect with quasi-steady model
from ground_effect_models import SingleRotorQuasiSteady
model_qs = SingleRotorQuasiSteady(
    rotor_radius=0.12,
    num_blades=2,
    chord_length=0.015,
    collective_pitch_deg=12.0
)
thrust_ratio_qs = model_qs.thrust_ratio(z=0.30)
print(f"Coefficients: C_a={model_qs.C_a:.3f}, C_b={model_qs.C_b:.3f}")

# Pattern 3: Multirotor quasi-steady model with fountain vortex
from ground_effect_models import MultirotorQuasiSteady
quad_qs = MultirotorQuasiSteady(
    rotor_radius=0.12,
    num_blades=2,
    chord_length=0.015,
    collective_pitch_deg=12.0,
    configuration=MultirotorQuasiSteady.QUADROTOR,
    rotor_separation=0.25,
    fountain_vortex=True  # Include thrust loss from fountain vortex
)
thrust_ratio_quad = quad_qs.thrust_ratio(z=0.30)

# Pattern 4: Plot ground effect curves
model.plot_ground_effect()
quad_qs.plot_ground_effect(compare_single=True)

# Pattern 5: Compare all models
from ground_effect_models import compare_all_quasi_steady_models
compare_all_quasi_steady_models(
    rotor_radius=0.12,
    rotor_separation=0.25,
    collective_pitch_deg=12.0
)

# Pattern 6: Simulate quadrotor with ground effect
from quadrotor_dynamics import QuadrotorDynamics, PIDController, simulate_hover_with_ground_effect
quad = QuadrotorDynamics(mass=1.4, ...)
controller = PIDController(quad, ...)
results = simulate_hover_with_ground_effect(quad, controller, z_ref=0.30)
```

## Key Notes

- This project uses `uv` for dependency management instead of pip/poetry/pipenv
- Dependencies are currently in `requirements.txt` (numpy, scipy, matplotlib)
- The virtual environment is automatically managed by uv in `.venv/`
- Always use `uv run` to execute Python commands to ensure the correct environment is used
- **Two families of models are implemented:**
  1. **PFI models** (Sanchez-Cuevas) - Empirical, simpler, good for quick estimates
  2. **Quasi-steady models** (He & Leang) - Blade-geometry-based, more accurate for different propeller designs
- Models are validated against experimental data from both papers
- All units are SI: meters [m], kilograms [kg], seconds [s], radians [rad]
- For new propeller designs, use quasi-steady model with actual blade parameters (pitch, solidity, chord)

## Research Papers

This project is based on two key papers:

1. **Sanchez-Cuevas et al. (2017)** - "Characterization of the Aerodynamic Ground Effect and Its Influence in Multirotor Control"
   - Source of PFI models and Enhanced model with fountain effect
   - Empirical models based on potential flow theory
   - Implemented classes: `SingleRotorPFI`, `QuadrotorPFI`, `QuadrotorEnhanced`
   - File: `Characterization_of_the_Aerodynamic_Ground_Effect_.pdf`
   - **Status:** ✅ Fully implemented

2. **He & Leang (AIAA Journal)** - "Quasi-Steady In-Ground-Effect Model for Single and Multirotor Aerial Vehicles"
   - Blade-element-theory-based model with blade geometry parameters
   - More accurate for blade geometry variations
   - Predicts finite maximum IGE (no singularity at z=0)
   - Includes fountain vortex thrust-loss model for multirotors
   - Implemented classes: `SingleRotorQuasiSteady`, `MultirotorQuasiSteady`
   - File: `1.J059223.pdf`
   - **Status:** ✅ Fully implemented with all features

## Model Selection Guide

**Use PFI Models when:**
- You need quick estimates without detailed blade data
- You're comparing with Sanchez-Cuevas experimental results
- You only know rotor radius and separation distance
- You want to understand the fountain effect conceptually

**Use Quasi-Steady Models when:**
- You have detailed blade geometry (pitch angle, solidity, chord)
- You need to predict IGE for different propeller designs
- You want to understand how blade parameters affect ground effect
- You need physically accurate behavior near ground (z→0)
- You're working with multirotor configurations and need fountain vortex accuracy

**Key Differences:**
| Feature | PFI Models | Quasi-Steady Models |
|---------|------------|-------------------|
| Input requirements | R, d | R, d, N_b, c, θ₀ |
| Blade geometry | No | Yes |
| Max IGE at z=0 | Infinite (singularity) | Finite (K̂_G) |
| Fountain vortex | Empirical body lift | Physics-based δ |
| Accuracy | Good for similar props | Better for varied props |
