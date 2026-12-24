// SPDX-License-Identifier: AGPL-3.0-only
#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ms {

enum class AdaptiveFemV2Preset : std::uint8_t {
  GearToothContact = 0,     // Augmented Lagrangian frictional contact + J2 plasticity + h-refinement
  BoltedFlangeAssembly = 1, // Preloaded M16 bolt flange + nonlinear contact separation + creep
  BearingRacewayHertz = 2,  // Rolling element subsurface von Mises + Zienkiewicz-Zhu h-refinement
  CantileverCreepJ2 = 3,    // Total Lagrangian large deformation + J2 return mapping + Norton creep
};

struct AdaptiveFemCell3D {
  double x = 0.0, y = 0.0, z = 0.0;
  double dx = 0.0, dy = 0.0, dz = 0.0;
  double sx = 0.04, sy = 0.04, sz = 0.04;
  double von_mises_mpa = 0.0;
  double plastic_strain = 0.0;
  double creep_strain = 0.0;
  double zz_error_pct = 0.0;
  double contact_pressure_mpa = 0.0;
  int refine_level = 0;  // 0=base, 1=h-refined, 2=2x h-refined
};

struct AdaptiveFemV2Config {
  AdaptiveFemV2Preset preset = AdaptiveFemV2Preset::GearToothContact;
  double load_kn = 65.0;          // Applied load / torque equivalent [kN]
  double target_error_pct = 1.0;  // Zienkiewicz-Zhu target relative error [0.1..10%]
  double temp_c = 120.0;          // Operating temperature for Norton creep [20..850 C]
  double friction_mu = 0.18;      // Coulomb contact friction coefficient
  int max_adapt_levels = 3;       // Maximum adaptive h-refinement sweeps
};

struct AdaptiveFemV2Summary {
  int adapt_iterations = 0;
  int newton_iterations = 0;
  int total_elements = 0;
  int refined_elements = 0;
  double zz_rel_error_pct = 0.0;
  double residual_norm = 0.0;
  double peak_von_mises_mpa = 0.0;
  double max_plastic_strain = 0.0;
  double max_creep_strain = 0.0;
  double peak_contact_mpa = 0.0;
  double max_disp_mm = 0.0;
  double safety_factor = 3.0;
  bool converged_to_target = false;
  std::vector<double> error_history_pct;
};

[[nodiscard]] AdaptiveFemV2Preset parseAdaptiveFemV2Preset(std::string_view name) noexcept;

/// True 3D Adaptive Nonlinear FEM 2.0: Total Lagrangian Newton-Raphson + J2 Return Mapping +
/// Norton Creep + Augmented Lagrangian Frictional Contact + Zienkiewicz-Zhu h-Refinement.
class AdaptiveFemV2Solver {
 public:
  explicit AdaptiveFemV2Solver(const AdaptiveFemV2Config& cfg = {});

  void configure(const AdaptiveFemV2Config& cfg);
  [[nodiscard]] AdaptiveFemV2Summary solve();
  [[nodiscard]] std::string convergenceJson() const;

  [[nodiscard]] const AdaptiveFemV2Config& config() const noexcept { return cfg_; }
  [[nodiscard]] const std::vector<AdaptiveFemCell3D>& cells() const noexcept { return cells_; }
  [[nodiscard]] const AdaptiveFemV2Summary& lastSummary() const noexcept { return summary_; }

 private:
  AdaptiveFemV2Config cfg_;
  std::vector<AdaptiveFemCell3D> cells_;
  AdaptiveFemV2Summary summary_{};
};

}  // namespace ms
