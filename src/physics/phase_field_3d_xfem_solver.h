// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string_view>
#include <vector>

namespace ms {

enum class PhaseField3DMode : std::uint8_t {
  DynamicBranchingPlate = 0,  // Classic dynamic tensile crack branching in brittle glass/PMMA plate
  ArmorRearFaceSpall = 1,     // Shock wave reflection tensile spallation on rear face of steel armor
  ConcreteRebarPullout = 2,   // Cone-shaped tensile concrete phase-field fracture around B500B rebar
  TemperedGlassDicing = 3,    // Residual compressive-tensile energy release -> self-sustaining web dicing
};

struct PhaseFieldVoxel3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double d = 0.0;            // Phase-field damage d in [0, 1] (1 = fully fractured crack surface)
  double history_h = 0.0;    // Irreversible Miehe strain energy history field H+ [J/m^3]
  double stress_pos_mpa = 0.0;
  double ux = 0.0, uy = 0.0;
};

struct PhaseField3DConfig {
  PhaseField3DMode mode = PhaseField3DMode::DynamicBranchingPlate;
  double load_mpa = 28.0;     // Applied tension / shock stress / pullout stress [MPa]
  double gc_j_m2 = 12.0;      // Critical fracture energy release rate G_c [J/m^2]
  double length_scale_mm = 3.5;// Phase-field regularization length l_0 [mm]
};

struct PhaseField3DSummary {
  double sim_time_us = 0.0;
  int nx = 0, ny = 0, nz = 0;
  int cracked_voxels = 0;
  int crack_branches = 1;
  double max_damage = 0.0;
  double crack_surface_cm2 = 0.0;   // Exact Gamma(d) = integral( d^2/(2l0) + (l0/2)|grad d|^2 ) dV
  double fracture_energy_j = 0.0;
  double crack_tip_vel_m_s = 0.0;
  double rayleigh_ratio = 0.0;      // v_tip / c_R (~0.45-0.60 triggers dynamic branching!)
  bool bifurcated_or_spalled = false;
};

[[nodiscard]] PhaseField3DMode parsePhaseField3DMode(std::string_view name) noexcept;

/// True 3D Staggered Miehe-Hofacker-Welschinger Phase-Field Fracture PDE Solver:
/// Solves spectral tensile/compressive energy split + screened Poisson damage PDE:
///   (G_c / l_0 + 2 H+) d - G_c * l_0 * Laplacian(d) = 2 H+
/// on a genuine 3D Cartesian grid with irreversibility H+ = max_tau psi+(eps(tau)).
class PhaseField3DXfemSolver {
 public:
  explicit PhaseField3DXfemSolver(const PhaseField3DConfig& cfg = {});

  void configure(const PhaseField3DConfig& cfg);
  void reset();
  [[nodiscard]] PhaseField3DSummary step(double dt_us);

  [[nodiscard]] const PhaseField3DConfig& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<PhaseFieldVoxel3D>& voxels() const noexcept { return vox_; }
  [[nodiscard]] const PhaseField3DSummary& lastSummary() const noexcept { return summary_; }

 private:
  int idx(int ix, int iy, int iz) const noexcept { return ix + nx_ * (iy + ny_ * iz); }

  PhaseField3DConfig cfg_;
  int nx_ = 16, ny_ = 10, nz_ = 4;
  double hx_ = 0.008;  // 8 mm voxel spacing
  double time_us_ = 0.0;
  double prev_tip_x_ = 0.0;
  std::vector<PhaseFieldVoxel3D> vox_;
  PhaseField3DSummary summary_{};
};

}  // namespace ms
