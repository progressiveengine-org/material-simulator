// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstddef>
#include <vector>

#include "core/invariants.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"

namespace ms {

/// Individual brick / masonry block element in the discrete progressive-collapse solver.
struct MasonryBrickState {
  int col = 0;
  int row = 0;
  double x_m = 0.0;
  double y_m = 0.0;
  double vx_m_s = 0.0;
  double vy_m_s = 0.0;
  double mass_kg = 0.0;

  // Live engineering telemetry per brick
  double compressive_stress_pa = 0.0;
  double shear_stress_pa = 0.0;
  double safety_factor = 100.0;
  double damage = 0.0;  // 0 = intact, 1 = crushed/failed
  bool grounded = false;
  bool crushed = false;
};

/// Cohesive mortar joint linking two adjacent bricks (bed joint or head joint).
struct MortarBond {
  std::size_t brick_a = 0;
  std::size_t brick_b = 0;
  bool is_bed_joint = true;  // true = horizontal bed joint, false = vertical head joint
  double contact_area_m2 = 0.0;
  double tensile_strength_pa = 0.3e6;
  double shear_cohesion_pa = 0.45e6;
  double friction_coeff = 0.65;
  double damage = 0.0;
  bool broken = false;
};

struct MasonryWallConfig {
  int cols = 8;
  int rows = 10;
  double brick_length_m = 0.25;
  double brick_height_m = 0.065;
  double brick_depth_m = 0.12;
  double mortar_tensile_pa = 0.30e6;
  double mortar_cohesion_pa = 0.45e6;
  double mortar_friction = 0.65;
  double top_surcharge_pa = 0.0;    // External roof/upper-floor pressure [Pa]
  double lateral_accel_m_s2 = 0.0;  // Seismic or wind lateral acceleration [m/s^2]
  SimulationMode mode = SimulationMode::RealTime;
};

struct MasonryStepSummary {
  std::size_t total_bricks = 0;
  std::size_t crushed_bricks = 0;
  std::size_t intact_bonds = 0;
  std::size_t broken_bonds = 0;
  double min_safety_factor = 0.0;
  double max_compressive_stress_pa = 0.0;
  double mean_y_displacement_m = 0.0;
  bool collapse_initiated = false;
};

/// Dual-mode discrete brick-and-mortar progressive collapse engine.
/// Computes per-brick gravity/surcharge load paths, mortar Mohr-Coulomb rupture,
/// brick compressive crushing, and dynamic rigid-body debris collapse.
class MasonryWallSimulator {
 public:
  MasonryWallSimulator(const MaterialSpec& brick_mat, const MasonryWallConfig& cfg);

  /// Removes a bottom/interior support brick (e.g., blasting or foundation washout)
  /// to test load redistribution and sequential progressive collapse.
  void removeSupportBrick(int col, int row);

  /// Updates external top surcharge pressure [Pa] live during simulation.
  void setTopSurchargePa(double pressure_pa) noexcept { cfg_.top_surcharge_pa = pressure_pa; }

  /// Updates lateral seismic/wind acceleration [m/s^2] live during simulation.
  void setLateralAccelMS2(double accel_m_s2) noexcept { cfg_.lateral_accel_m_s2 = accel_m_s2; }

  /// Advances mechanics and progressive fracture by `dt_s` seconds.
  MasonryStepSummary step(double dt_s);

  [[nodiscard]] const MasonryWallConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<MasonryBrickState>& bricks() const noexcept { return bricks_; }
  [[nodiscard]] const std::vector<MortarBond>& bonds() const noexcept { return bonds_; }

 private:
  MaterialSpec mat_;
  MasonryWallConfig cfg_;
  std::vector<MasonryBrickState> bricks_;
  std::vector<MortarBond> bonds_;
  std::vector<double> initial_y_;
};

/// Configuration for a displacement/tonnage-controlled hydraulic press crushing
/// a solid cylindrical specimen (ductile Johnson-Cook metal or brittle ceramic/brick/glass).
struct HydraulicPressConfig {
  double max_force_n = 5.0e6;       // 500 metric tons (~4.9-5.0 MN)
  double platen_speed_m_s = 0.01;   // Crosshead velocity [m/s]
  double specimen_height_m = 0.10;  // Initial specimen height H0 [m]
  double specimen_radius_m = 0.03;  // Initial cylinder radius R0 [m]
  double ambient_temp_k = PhysicalInvariants::kDefaultAmbientK;
  double taylor_quinney_beta = 0.90;  // Fraction of plastic work converted to heat
  SimulationMode mode = SimulationMode::RealTime;
};

struct HydraulicPressState {
  double time_s = 0.0;
  double platen_displacement_m = 0.0;
  double engineering_strain = 0.0;
  double true_plastic_strain = 0.0;
  double current_radius_m = 0.0;
  double barreling_ratio = 1.0;     // R_mid / R0
  double platen_force_n = 0.0;
  double true_stress_pa = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double damage = 0.0;              // Continuum damage D in [0, 1]
  bool yielded = false;
  bool fractured_or_shattered = false;
  bool platen_stalled_at_tonnage_limit = false;
};

/// Dual-mode hydraulic press uniaxial compression, ductile barreling, adiabatic
/// heating, and brittle shatter simulator.
class HydraulicPressSpecimenSolver {
 public:
  /// If `jc_opt` is non-null, simulates rate/temperature-dependent ductile Johnson-Cook
  /// plasticity + Taylor-Quinney adiabatic heating + cumulative shear/ductile fracture.
  /// Otherwise simulates brittle elastic-damage compression & catastrophic shatter.
  HydraulicPressSpecimenSolver(
      const MaterialSpec& mat,
      const JohnsonCookParams* jc_opt,
      const HydraulicPressConfig& cfg);

  HydraulicPressState step(double dt_s);
  [[nodiscard]] const HydraulicPressState& state() const noexcept { return state_; }

 private:
  MaterialSpec mat_;
  const JohnsonCookParams* jc_ = nullptr;
  HydraulicPressConfig cfg_;
  HydraulicPressState state_;
};

}  // namespace ms
