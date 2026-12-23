// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "core/invariants.h"
#include "materials/constitutive_models.h"
#include "materials/material_spec.h"

namespace ms {

/// Continuum material particle inside the 2D MLS-MPM orthogonal metal cutting simulation.
struct MpmCuttingParticle {
  double x = 0.0, y = 0.0;
  double vx = 0.0, vy = 0.0;
  double mass = 0.0;
  double vol0 = 0.0;
  std::array<double, 4> F{1.0, 0.0, 0.0, 1.0};  // Elastic deformation gradient (2x2 row-major)
  std::array<double, 4> C{0.0, 0.0, 0.0, 0.0};  // APIC affine velocity matrix
  double equiv_plastic_strain = 0.0;
  double temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double damage = 0.0;
  bool detached_chip = false;
  bool is_spark = false;
};

struct MpmMetalCuttingConfig {
  double domain_size_m = 0.024;       // 24 mm x 24 mm cutting zone
  int grid_n = 48;                    // Background Eulerian grid resolution (48 RT / 64 HP)
  double depth_of_cut_m = 0.0018;     // Uncut chip thickness a_p [m] (1.8 mm)
  double rake_angle_deg = 12.0;       // Phantom cutting wedge positive rake angle [deg]
  double clearance_angle_deg = 8.0;   // Tool flank clearance angle [deg]
  double tool_friction_mu = 0.32;     // Coulomb rake-face friction coefficient [-]
  double physical_cutting_speed_m_s = 2.5; // True cutting speed for JC rate & thermal model [m/s]
  double out_of_plane_width_m = 0.003;// Axial cutting width b [m] (3 mm) for force scaling
  double taylor_quinney_beta = 0.90;  // Plastic work -> adiabatic heat fraction
  SimulationMode mode = SimulationMode::RealTime;
};

struct MpmMetalCuttingSummary {
  double tool_tip_x_m = 0.0;
  double tool_tip_y_m = 0.0;
  double cut_distance_mm = 0.0;
  double measured_cutting_force_n = 0.0;  // Tangential cutting force from grid contact impulse [N]
  double measured_thrust_force_n = 0.0;   // Vertical thrust force from grid contact impulse [N]
  double peak_temperature_k = PhysicalInvariants::kDefaultAmbientK;
  double max_plastic_strain = 0.0;
  double chip_max_height_mm = 0.0;        // Highest lifted chip particle above original billet top [mm]
  std::size_t chip_particles = 0;         // Particles lifted/sheared into the curled chip
  std::size_t shear_band_particles = 0;   // Particles undergoing adiabatic shear localization
  std::size_t particle_count = 0;
  int substeps_executed = 0;
};

/// 2D Continuum MLS-MPM (APIC + Hencky SVD J2 Johnson-Cook Thermal Softening + Frictional
/// Phantom Wedge Contact) Metal Cutting & Serrated Chip Formation Solver.
/// Physically shears, lifts, heats, curls, and segments continuum metal particles into
/// continuous (`Al 6061-T6`) or adiabatically shear-banded serrated (`Ti-6Al-4V`) chips.
class MlsMpmMetalCuttingSolver {
 public:
  MlsMpmMetalCuttingSolver(
      const MaterialSpec& mat,
      const JohnsonCookParams& jc,
      const MpmMetalCuttingConfig& cfg = {});

  /// Resets the workpiece billet and phantom cutting wedge back to start-of-cut position.
  void reset();

  /// Advances the cutting wedge across the metal billet by `distance_m` [m], returning
  /// live impulse-measured cutting forces, chip curl height, peak shear-band temperature,
  /// and sheared particle counts.
  MpmMetalCuttingSummary advanceCut(double distance_m);

  /// Packs up to `max_particles` particles into a flat float buffer
  /// `[x_m, y_m, temp_norm, eps_p, damage]` (5 floats per particle) for WASM / 3D rendering.
  [[nodiscard]] std::size_t packParticlesForRender(float* out_buf, std::size_t max_particles) const noexcept;

  [[nodiscard]] const MpmMetalCuttingConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const MaterialSpec& material() const noexcept { return mat_; }
  [[nodiscard]] const std::vector<MpmCuttingParticle>& particles() const noexcept { return particles_; }
  [[nodiscard]] double billetTopY() const noexcept { return billet_top_y_; }
  [[nodiscard]] double billetBottomY() const noexcept { return billet_bottom_y_; }
  [[nodiscard]] double toolTipX() const noexcept { return tool_tip_x_; }
  [[nodiscard]] double toolTipY() const noexcept { return tool_tip_y_; }

 private:
  void stepSingle(double dt, double tool_vx, double& out_imp_x, double& out_imp_y);
  [[nodiscard]] double computeStableDt() const noexcept;
  [[nodiscard]] MpmMetalCuttingSummary summarize(int substeps, double fc_n, double ft_n) const noexcept;

  MaterialSpec mat_;
  JohnsonCookParams jc_;
  MpmMetalCuttingConfig cfg_;

  double dx_m_ = 0.0005;
  double inv_dx_ = 2000.0;
  double mu_pa_ = 0.0;
  double lambda_pa_ = 0.0;
  double bulk_k_pa_ = 0.0;
  double mass_scale_ = 1600.0;
  double sim_tool_speed_ = 16.0;

  double billet_x0_ = 0.0035;
  double billet_x1_ = 0.0175;
  double billet_bottom_y_ = 0.0020;
  double billet_top_y_ = 0.0085;
  double tool_start_x_ = 0.0182;
  double tool_tip_x_ = 0.0182;
  double tool_tip_y_ = 0.0067;

  double last_fc_n_ = 0.0;
  double last_ft_n_ = 0.0;

  std::vector<MpmCuttingParticle> particles_;
  std::vector<double> grid_mass_;
  std::vector<double> grid_vx_;
  std::vector<double> grid_vy_;
  std::vector<double> grid_temp_;
};

}  // namespace ms
