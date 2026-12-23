// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

#include "materials/constitutive_models.h"
#include "materials/material_spec.h"

namespace ms {

enum class ProjectileType : std::uint8_t {
  SmallArmsFMJ = 0,
  ArmorPiercingCore = 1,
  APFSDSLongRod = 2,
  HEATShapedCharge = 3,
  HighExplosiveFrag = 4,
};

struct ProjectileSpec {
  std::string_view id;
  std::string_view display_name;
  ProjectileType type;
  double caliber_m;          // Core / penetrator diameter d [m]
  double length_m;           // Penetrator or projectile length L [m]
  double mass_kg;            // Total projectile / penetrator mass [kg]
  double core_density_kg_m3; // Penetrator density rho_p [kg/m^3]
  double muzzle_velocity_m_s;// Initial velocity v_0 [m/s]
  double drag_coeff_subsonic;// Base drag coefficient C_d0 [-]
  double he_filler_mass_kg;  // Explosive filler mass (0 if kinetic only) [kg]
  double he_gurney_v_m_s;    // Gurney velocity constant sqrt(2E) [m/s]
  std::string_view provenance_ref;
};

struct ArmorLayerSpec {
  std::string_view name;
  double thickness_m;        // Normal plate thickness t_n [m]
  double density_kg_m3;      // Layer density rho_t [kg/m^3]
  double strength_pa;        // Dynamic flow / armor resistance R_t [Pa]
  bool is_ceramic;           // Ceramic dwell/erosion multiplier (SiC/B4C/Al2O3)
  bool is_air_gap;           // Spaced gap (yaw/jet dispersion, zero solid mass)
  bool is_era;               // Explosive Reactive Armor flyer disruption layer
  double era_efficiency;     // Fraction of shaped-charge / rod effectiveness defeated
};

struct ExteriorBallisticsPoint {
  double range_m = 0.0;
  double flight_time_s = 0.0;
  double velocity_m_s = 0.0;
  double drop_m = 0.0;
  double kinetic_energy_j = 0.0;
};

struct TerminalBallisticsResult {
  double impact_velocity_m_s = 0.0;
  double impact_energy_j = 0.0;
  double obliquity_deg = 0.0;
  double line_of_sight_thickness_m = 0.0;
  double estimated_penetration_rha_m = 0.0;
  double ballistic_limit_v50_m_s = 0.0;
  double residual_velocity_m_s = 0.0;
  double spall_cone_half_angle_deg = 0.0;
  double expected_fragment_count = 0.0;
  double mott_mean_frag_mass_kg = 0.0;
  bool ricocheted = false;
  bool perforated = false;
  bool ceramic_dwell_active = false;
};

/// Integrates exterior trajectory (Mach-dependent aerodynamic drag + gravity)
/// to target range `target_range_m` [m] at sea-level ISA air density (1.225 kg/m^3).
[[nodiscard]] ExteriorBallisticsPoint simulateExteriorBallistics(
    const ProjectileSpec& proj,
    double target_range_m,
    double dt_s = 0.002) noexcept;

/// Evaluates terminal penetration, Lanz-Odermatt / Tate-Alekseevskii long-rod depth,
/// Recht-Ipson V50 & residual velocity, critical ricochet obliquity, ceramic dwell,
/// ERA disruption, and Mott HE fragmentation across an arbitrary multi-layer armor stack.
[[nodiscard]] TerminalBallisticsResult evaluateTerminalImpact(
    const ProjectileSpec& proj,
    const std::vector<ArmorLayerSpec>& armor_stack,
    double range_m,
    double obliquity_deg) noexcept;

/// Seed calibrated projectile library (9mm, 7.62 AP, .50 BMG AP, 30mm APDS, 120mm APFSDS, 120mm HEAT, 155mm HE).
[[nodiscard]] const ProjectileSpec* seedProjectileCatalog(std::size_t& out_count) noexcept;
[[nodiscard]] const ProjectileSpec* findSeedProjectile(std::string_view id) noexcept;

}  // namespace ms
