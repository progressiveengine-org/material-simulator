// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include "materials/material_spec.h"

namespace ms {

/// Rectangular beam / slab / balcony / hydraulic-press bend specimen geometry (SI).
struct RectangularBeamSpec {
  double span_m;       // Unsupported length L [m]
  double width_m;      // Section width b [m]
  double thickness_m;  // Section depth / thickness h [m]
  double shear_factor; // Timoshenko shear correction k_s (5/6 for rectangle)
};

/// Result of analytical bending, buckling, and crack-initiation forecast.
struct BendingCrackForecast {
  double max_deflection_m;          // Maximum vertical deflection (Euler + Timoshenko shear) [m]
  double max_bending_stress_pa;     // Peak outer-fiber tensile/compressive stress [Pa]
  double max_shear_stress_pa;       // Peak transverse shear stress [Pa]
  double safety_factor_yield;       // yield_strength / max_bending_stress
  double safety_factor_crack;       // ultimate_tensile / max_bending_stress (brittle/tension crack)
  double crack_risk_index;          // >= 1.0 predicts immediate crack initiation
  double euler_buckling_load_n;     // Pinned-pinned critical axial buckling load [N]
  double griffith_critical_stress_pa; // Mode-I fracture stress for initial surface flaw `flaw_m` [Pa]
  bool crack_predicted;
};

/// Evaluates 3-point bending (e.g., hydraulic press V-die / UTM bend test / bridge beam)
/// with center point load `force_n` [N] and initial micro-flaw depth `initial_flaw_m` [m].
[[nodiscard]] BendingCrackForecast forecastThreePointBending(
    const MaterialSpec& mat,
    const RectangularBeamSpec& beam,
    double force_n,
    double initial_flaw_m = 50e-6) noexcept;

/// Evaluates cantilever slab / balcony under uniform area load `pressure_pa` [Pa]
/// (including self-weight if `include_self_weight` is true).
[[nodiscard]] BendingCrackForecast forecastCantileverSlab(
    const MaterialSpec& mat,
    const RectangularBeamSpec& slab,
    double surface_pressure_pa,
    bool include_self_weight = true,
    double initial_flaw_m = 200e-6) noexcept;

/// Evaluates atmospheric vacuum-table clamping shear resistance [N] given sealed
/// contact area `area_m2`, vacuum pressure drop `delta_p_pa` (<= 101,325 Pa),
/// and gasket/workpiece static friction coefficient `mu_static`.
[[nodiscard]] double vacuumTableMaxHoldingShearN(
    double area_m2,
    double delta_p_pa,
    double mu_static) noexcept;

}  // namespace ms
